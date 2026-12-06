import sys
import time
from abc import ABC, abstractmethod
from typing import Optional

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.high_level_commander import HighLevelCommander
from cflib.positioning.motion_commander import MotionCommander
from cflib.positioning.position_hl_commander import PositionHlCommander
from cflib.crazyflie.mem import CompressedSegment
from cflib.crazyflie.mem import CompressedStart
from cflib.crazyflie.mem import MemoryElement
from cflib.utils import uri_helper
from flask import Flask, jsonify, request
from statemachine import StateMachine, State, exceptions
from statemachine.contrib.diagram import DotGraphMachine
from werkzeug.routing import BaseConverter, ValidationError
import threading
from cflib.utils.multiranger import Multiranger
import math

from cf_ops_util import activate_mellinger_controller, upload_trajectory, rotate_beizer_node, create_circle_trajectory, \
    build_trajectory
from cf_positioning import Point3D, PositionEstimationStrategy

try:
    import rclpy
    from rclpy.node import Node
    from crazyflie_interfaces.msg import GenericLogData
    from builtin_interfaces.msg import Duration
    from geometry_msgs.msg import Point
except Exception:
    # rclpy = None
    # Node = None
    raise RuntimeError(
        "rclpy Node error import"
    )

try:
    from crazyflie_interfaces.msg import Takeoff, Land, GoTo
except ImportError as e:
    #     Takeoff = Land = GoTo = None
    raise RuntimeError(
        "crazyflie_interfaces not found.\n"
        "Did you run:\n"
        "  source /opt/ros/humble/setup.bash\n"
        "  colcon build\n"
        "  source install/setup.bash"
    ) from e


DEFAULT_HEIGHT = 0.50
DEFAULT_VELOCITY = 0.3


def _normalize_follow_setpoints(setpoints):
    """Validate absolute (x, y, z, yaw_degrees) waypoints."""
    if not isinstance(setpoints, (list, tuple)) or not setpoints:
        raise ValueError("setpoints must be a non-empty list")
    normalized = []
    for index, point in enumerate(setpoints):
        if not isinstance(point, (list, tuple)) or len(point) != 4:
            raise ValueError(
                f"setpoints[{index}] must contain exactly [x, y, z, yaw_degrees]"
            )
        values = []
        for axis, value in zip(("x", "y", "z", "yaw_degrees"), point):
            if isinstance(value, bool):
                raise ValueError(f"setpoints[{index}].{axis} must be a finite number")
            try:
                number = float(value)
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"setpoints[{index}].{axis} must be a finite number"
                ) from exc
            if not math.isfinite(number):
                raise ValueError(f"setpoints[{index}].{axis} must be a finite number")
            values.append(number)
        normalized.append(tuple(values))
    return normalized


def _validate_follow_velocity(velocity):
    """Validate an optional waypoint-following speed override.

    ``None`` preserves the original Crazyflie Suite timing rule (2 seconds per
    metre). An explicit value overrides that rule with distance / velocity.
    """
    if velocity is None:
        return None
    if isinstance(velocity, bool):
        raise ValueError("velocity must be a finite number > 0")
    try:
        velocity = float(velocity)
    except (TypeError, ValueError) as exc:
        raise ValueError("velocity must be a finite number > 0") from exc
    if not math.isfinite(velocity) or velocity <= 0.0:
        raise ValueError("velocity must be a finite number > 0")
    return velocity


FOLLOW_SETPOINT_PERIOD_S = 0.05
FOLLOW_SETPOINT_ZERO_DISTANCE_WAIT_S = 5.0
FOLLOW_SETPOINT_LEGACY_SECONDS_PER_METER = 2.0


def _follow_setpoint_wait(distance: float, velocity: Optional[float] = None) -> float:
    """Return the wait duration used by the original Crazyflie Suite follower."""
    if distance == 0.0:
        return FOLLOW_SETPOINT_ZERO_DISTANCE_WAIT_S
    if velocity is None:
        return distance * FOLLOW_SETPOINT_LEGACY_SECONDS_PER_METER
    return distance / velocity


def _distance_xyz(start, target) -> float:
    return math.sqrt(sum((float(target[i]) - float(start[i])) ** 2 for i in range(3)))


class CFOperationStrategy(ABC):
    _IS_DEBUG = False

    def __init__(self, scf: SyncCrazyflie | None = None, debug: bool = False, console=None):
        # super().__init__()
        self._scf = scf
        self.mc = None
        self._IS_DEBUG = debug
        self.console = console
        self._multiranger_push_stop_event = None
        self._multiranger_push_thread = None
        self._multiranger_push_finished_callback = None
        self._current_yaw_rad = 0.0
        # Optional for external tracking systems (e.g. OptiTrack).
        self._external_position_provider = None

    def set_multiranger_push_finished_callback(self, callback):
        self._multiranger_push_finished_callback = callback

    def set_external_position_provider(self, provider=None):
        """Register an optional callable returning the latest external XYZ pose.

        When configured for a cflib operation, its result is sent through
        ``cf.extpos.send_extpos`` on each 50 ms follower iteration. Pass ``None``
        to disable it. The provider must return an ``(x, y, z)`` sequence or None.
        """
        if provider is not None and not callable(provider):
            raise TypeError("external position provider must be callable or None")
        self._external_position_provider = provider

    def _send_external_position_if_configured(self, cf):
        provider = self._external_position_provider
        if provider is None:
            return
        position = provider()
        if position is None:
            return
        try:
            xyz = tuple(float(value) for value in position)
        except (TypeError, ValueError) as exc:
            raise ValueError("external position provider must return three finite coordinates") from exc
        if len(xyz) != 3 or not all(math.isfinite(value) for value in xyz):
            raise ValueError("external position provider must return three finite coordinates")
        cf.extpos.send_extpos(*xyz)

    def require_scf(self):
        if self._scf is None:
            raise RuntimeError(
                f"{self.__class__.__name__} requires a SyncCrazyflie instance"
            )
        self._scf.cf.platform.send_arming_request(True)

    def requires_scf(self) -> bool:
        return False

    def isSetSCF(self):
        return self._scf is not None

    def getSCF(self):
        return self._scf

    def printDebug(self, msg: str):
        if self._IS_DEBUG:
            print(msg)

    def _print_ranges(self, multi_ranger):
        self.printDebug(
            "Multiranger: "
            f"front={multi_ranger.front}, "
            f"back={multi_ranger.back}, "
            f"left={multi_ranger.left}, "
            f"right={multi_ranger.right}, "
            f"up={multi_ranger.up}"
        )

    def _is_close(self, name: str, value, min_distance: float) -> bool:
        if value is None:
            return False

        is_close = value < min_distance
        if is_close:
            self.printDebug(f"Multiranger close: {name}={value:.3f} < {min_distance:.3f}")

        return is_close


    @abstractmethod
    def activate_idle_simple(self):
        pass

    @abstractmethod
    def shutdown(self):
        pass

    @abstractmethod
    def take_off_simple(self, height=DEFAULT_HEIGHT, velocity=DEFAULT_VELOCITY):
        pass

    @abstractmethod
    def landing_simple(self):
        pass

    @abstractmethod
    def navigate_to_simple(self, targetPoint: Point3D):
        pass

    @abstractmethod
    def run_sequence(self, sequence, origin_x, origin_y, origin_z, origin_yaw, loops: int = 1):
        pass

    @abstractmethod
    def follow_setpoints_simple(self, setpoints, velocity: Optional[float] = None):
        """Execute absolute (x, y, z, yaw_degrees) waypoints in order."""
        pass

    @abstractmethod
    def rotate_yaw_simple(self, yaw_deg: float = 90.0, duration_s: float = 1.0):
        pass

    @abstractmethod
    def spiral_simple(
            self,
            angle: float,
            r0: float,
            rF: float,
            duration_s: float,
            clockwise: bool = False
    ):
        pass

    @abstractmethod
    def multiranger_push_simple(
            self,
            min_distance: float = 0.4,
            velocity: float = 0.2,
            loop_delay: float = 0.1
    ):
        pass

    @abstractmethod
    def stop_multiranger_push(self):
        pass

    @abstractmethod
    def initialize_led_deck(self):
        pass

    @abstractmethod
    def set_led_color(self, r: int, g: int, b: int, w: int = 0):
        pass

class HlCommanderCFOperationImpl(CFOperationStrategy):

    def __init__(self, scf: SyncCrazyflie | None = None, debug: bool = False, console=None):
        super().__init__(scf, debug, console)
        self._led_deck_initialized = False
        self._led_deck_params = None
        self._led_lock = threading.Lock()
        self._led_log_config = None

    def requires_scf(self) -> bool:
        return True

    def activate_idle_simple(self):
        self.require_scf()
        self.printDebug("\tactivate_idle_simple()")
        # activate_mellinger_controller(cf=self._scf.cf)
        self.mc = PositionHlCommander(
            self._scf,
            default_height=DEFAULT_HEIGHT,
            default_velocity=DEFAULT_VELOCITY
        )
        self._scf.cf.platform.send_arming_request(True)
        self.printDebug("\tI am idling now!")

    def shutdown(self):
        self.require_scf()
        self.printDebug("Shutdown")
        try:
            self._scf.cf.platform.send_arming_request(False)
            self.getSCF().cf.high_level_commander.stop()
        except Exception as e:
            print(f"Error: {e}")
            self.printDebug(f"Error: {e}")

    def take_off_simple(self, height=None, velocity=None):
        self.require_scf()
        self.printDebug("\ttake_off_simple()")
        self._scf.cf.platform.send_arming_request(True)
        time.sleep(1)
        if height is None:
            height = DEFAULT_HEIGHT
        if velocity is None:
            velocity = DEFAULT_VELOCITY

        self.mc.take_off(height=height, velocity=velocity)
        self.printDebug("finished:take_off_simple()")


    def landing_simple(self):
        self.require_scf()
        self.printDebug("landing_simple()")
        self.mc.land()
        # self.getSCF().cf.high_level_commander.land(0.0, 2.0)
        self.printDebug("finished:landing_simple()")

    def navigate_to_simple(self, targetPoint: Point3D):
        self.require_scf()

        velocity = DEFAULT_VELOCITY

        try:
            current_x, current_y, current_z = self.mc.get_position()
            dx = targetPoint.x - current_x
            dy = targetPoint.y - current_y
            dz = targetPoint.z - current_z
            distance = math.sqrt(dx * dx + dy * dy + dz * dz)
            duration_s = max(distance / velocity, 2.0)
        except Exception:
            duration_s = 2.0

        self.printDebug(
            f"\tnavigate_to_simple(): "
            f"{targetPoint.x}, {targetPoint.y}, {targetPoint.z}, "
            f"yaw={self._current_yaw_rad}, duration_s={duration_s}"
        )

        commander = self.getSCF().cf.high_level_commander

        commander.go_to(
            x=targetPoint.x,
            y=targetPoint.y,
            z=targetPoint.z,
            yaw=self._current_yaw_rad,
            duration_s=duration_s,
            relative=False,
            linear=False
        )

        time.sleep(duration_s)

        # Keep PositionHlCommander's internal position roughly synchronized
        # if you still use self.mc elsewhere.
        if self.mc is not None:
            self.mc._x = targetPoint.x
            self.mc._y = targetPoint.y
            self.mc._z = targetPoint.z

        self.printDebug("\tfinished:navigate_to_simple()")

    def run_sequence(self, sequence, origin_x, origin_y, origin_z, origin_yaw, loops: int = 1):
        self.require_scf()
        self.printDebug(f"\trun_sequence(): {sequence}")
        cf = self.getSCF().cf

        # Prepare trajectory and upload it to Crazyflie
        trajectory = build_trajectory(sequence)
        # trajectory = self.create_trajectory(0.0, r1)

        relative = True

        duration = upload_trajectory(cf, 1, trajectory)
        self.printDebug(f"run_sequence():duration: {duration}")

        # Arm the Crazyflie
        cf.platform.send_arming_request(True)
        time.sleep(1.0)

        # Start Trajectory
        commander = cf.high_level_commander
        for i in range(loops):
            commander.start_trajectory(trajectory_id=1, time_scale=1.0, relative_position=relative, relative_yaw=False)
            time.sleep(duration)
            time.sleep(0.1)
        # commander.stop()

    def follow_setpoints_simple(self, setpoints, velocity: Optional[float] = None):
        """Follow absolute XYZ/yaw waypoints using the original Suite algorithm.

        Each waypoint is re-issued through ``cf.commander.send_position_setpoint``
        every 50 ms for its calculated duration. With no explicit velocity the
        original timing is retained: 5 s for a zero-distance point, otherwise
        2 s per metre. ``velocity`` is an optional extension; when supplied, the
        movement duration is distance / velocity. Setpoint yaw in degrees.
        """
        points = _normalize_follow_setpoints(setpoints)
        velocity = _validate_follow_velocity(velocity)
        scf = self.getSCF()
        if scf is None:
            raise RuntimeError(
                f"{self.__class__.__name__} requires a SyncCrazyflie instance"
            )
        cf = scf.cf
        commander = cf.commander

        current_position = None
        if self.mc is not None:
            try:
                current_position = tuple(float(v) for v in self.mc.get_position())
                if len(current_position) != 3 or not all(math.isfinite(v) for v in current_position):
                    current_position = None
            except Exception:
                current_position = None

        try:
            for index, point in enumerate(points):
                x, y, z, yaw_deg = point
                target_position = (x, y, z)
                if current_position is None:
                    distance = z if index == 0 else _distance_xyz(points[index - 1], target_position)
                else:
                    distance = _distance_xyz(current_position, target_position)

                wait_s = _follow_setpoint_wait(distance, velocity)
                self.printDebug(
                    f"follow_setpoints_simple[{index + 1}/{len(points)}]: "
                    f"target=({x:.3f}, {y:.3f}, {z:.3f}, yaw={yaw_deg:.1f}deg), "
                    f"distance={distance:.3f}m, wait={wait_s:.2f}s"
                )

                time_passed = 0.0
                while time_passed < wait_s:
                    self._send_external_position_if_configured(cf)
                    commander.send_position_setpoint(*point)
                    time.sleep(FOLLOW_SETPOINT_PERIOD_S)
                    time_passed += FOLLOW_SETPOINT_PERIOD_S

                current_position = target_position
                self._current_yaw_rad = math.radians(yaw_deg)
                if self.mc is not None:
                    self.mc._x, self.mc._y, self.mc._z = x, y, z

        except BaseException:
            try:
                commander.send_stop_setpoint()
                commander.send_notify_setpoint_stop()
            except Exception as stop_exc:
                self.printDebug(f"send_stop_setpoint after follower failure failed: {stop_exc}")
            raise
        else:
            commander.send_stop_setpoint()
            commander.send_notify_setpoint_stop()

        self.printDebug(f"follow_setpoints_simple completed ({len(points)} setpoints)")

    def rotate_yaw_simple(self, yaw_deg: float = 90.0, duration_s: float = 1.0):
        self.require_scf()
        self.printDebug(
            f"rotate_yaw_simple(): yaw_deg={yaw_deg}, duration_s={duration_s}"
        )

        yaw_rad = math.radians(float(yaw_deg))

        commander = self.getSCF().cf.high_level_commander

        commander.go_to(
            x=0.0,
            y=0.0,
            z=0.0,
            yaw=yaw_rad,
            duration_s=float(duration_s + 0.5),
            relative=True,
            linear=False
        )

        time.sleep(float(duration_s + 0.6))

        self._current_yaw_rad = yaw_rad

        self.printDebug("finished:rotate_yaw_simple()")

    def spiral_simple(
            self,
            angle: float,
            r0: float,
            rF: float,
            duration_s: float,
            clockwise: bool = False
    ):
        scf = self.getSCF()
        if scf is None:
            raise RuntimeError(
                f"{self.__class__.__name__} requires a SyncCrazyflie instance"
            )

        cf = scf.cf
        protocol_version = cf.platform.get_protocol_version()
        if protocol_version < 8:
            raise RuntimeError(
                "Spiral commands require Crazyflie protocol version 8 or later"
            )

        self.printDebug(
            "spiral_simple(): "
            f"angle={angle}, r0={r0}, rF={rF}, duration_s={duration_s}, "
            f"clockwise={clockwise}, ascent=0.0, sideways=False"
        )

        cf.high_level_commander.spiral(
            angle=angle,
            r0=r0,
            rF=rF,
            ascent=0.0,
            duration_s=duration_s,
            sideways=False,
            clockwise=clockwise,
        )

        time.sleep(float(duration_s) + 0.1)

    @staticmethod
    def _validate_led_channel(name: str, value: int) -> int:
        try:
            value = int(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{name} must be an integer in the range 0..255") from exc
        if not 0 <= value <= 255:
            raise ValueError(f"{name} must be in the range 0..255")
        return value

    @staticmethod
    def _pack_wrgb(w: int, r: int, g: int, b: int) -> int:
        return (w << 24) | (r << 16) | (g << 8) | b

    def initialize_led_deck(self):
        if self._scf is None:
            raise RuntimeError(
                f"{self.__class__.__name__} requires a SyncCrazyflie instance"
            )
        cf = self.getSCF().cf

        with self._led_lock:
            if self._led_deck_initialized:
                return dict(self._led_deck_params)

            if str(cf.param.get_value('deck.bcColorLedBot')) == '1':
                deck_params = {
                    'orientation': 'bottom',
                    'color': 'colorLedBot.wrgb8888',
                    'brightness': 'colorLedBot.brightCorr',
                    'throttle': 'colorLedBot.throttlePct',
                    'temp': 'colorLedBot.deckTemp',
                }
                self.printDebug("Detected bottom-facing color LED deck")
            elif str(cf.param.get_value('deck.bcColorLedTop')) == '1':
                deck_params = {
                    'orientation': 'top',
                    'color': 'colorLedTop.wrgb8888',
                    'brightness': 'colorLedTop.brightCorr',
                    'throttle': 'colorLedTop.throttlePct',
                    'temp': 'colorLedTop.deckTemp',
                }
                self.printDebug("Detected top-facing color LED deck")
            else:
                self._led_deck_initialized = False
                self._led_deck_params = None
                raise RuntimeError("No color LED deck detected")

            def thermal_status_callback(timestamp, data, logconf):
                throttle_pct = data[deck_params['throttle']]
                if throttle_pct > 0:
                    temp = data[deck_params['temp']]
                    self.printDebug(
                        f"Color LED thermal throttling active: "
                        f"temp={temp} C, throttle={throttle_pct}%"
                    )

            try:
                log_config = LogConfig(name='ColorLedThermalStatus', period_in_ms=100)
                log_config.add_variable(deck_params['temp'], 'uint8_t')
                log_config.add_variable(deck_params['throttle'], 'uint8_t')
                log_config.data_received_cb.add_callback(thermal_status_callback)
                cf.log.add_config(log_config)
                log_config.start()
                self._led_log_config = log_config
            except Exception as exc:
                self.printDebug(f"Color LED thermal monitoring unavailable: {exc}")

            cf.param.set_value(deck_params['brightness'], 1)
            time.sleep(0.1)

            self._led_deck_params = deck_params
            self._led_deck_initialized = True
            return dict(deck_params)

    def set_led_color(self, r: int, g: int, b: int, w: int = 0):
        """Set the Color LED deck color without changing drone state."""
        r = self._validate_led_channel('r', r)
        g = self._validate_led_channel('g', g)
        b = self._validate_led_channel('b', b)
        w = self._validate_led_channel('w', w)

        if not self._led_deck_initialized or self._led_deck_params is None:
            raise RuntimeError(
                "Color LED deck is not initialized. "
                "Call initialize_led_deck() during service startup."
            )

        color_uint32 = self._pack_wrgb(w=w, r=r, g=g, b=b)
        with self._led_lock:
            self.getSCF().cf.param.set_value(
                self._led_deck_params['color'],
                color_uint32,
            )

        self.printDebug(
            f"set_led_color(): R={r}, G={g}, B={b}, W={w}, "
            f"value=0x{color_uint32:08X}"
        )

        return {
            'r': r,
            'g': g,
            'b': b,
            'w': w,
            'value': color_uint32,
            'deck': self._led_deck_params['orientation'],
        }

    def multiranger_push_simple(
            self,
            min_distance: float = 0.4,
            velocity: float = 0.2,
            loop_delay: float = 0.1
    ):
        self.require_scf()
        self.printDebug("multiranger_push_simple()")

        if self._multiranger_push_stop_event is None:
            self._multiranger_push_stop_event = threading.Event()

        self._multiranger_push_stop_event.clear()

        def _worker():
            motion_commander = None
            externallyTriggeredEvent = False

            try:
                print(
                    f"Taking off to {DEFAULT_HEIGHT:.3f} m "
                    f"with {DEFAULT_VELOCITY:.3f} m/s ..."
                )

                motion_commander = MotionCommander(
                    self._scf,
                    default_height=DEFAULT_HEIGHT
                )

                motion_commander.take_off(
                    height=DEFAULT_HEIGHT,
                    velocity=DEFAULT_VELOCITY
                )

                time.sleep(1.0)

                with Multiranger(self._scf) as multi_ranger:
                    while not self._multiranger_push_stop_event.is_set():
                        velocity_x = 0.0
                        velocity_y = 0.0

                        self._print_ranges(multi_ranger)

                        if self._is_close("front", multi_ranger.front, min_distance):
                            velocity_x -= velocity

                        if self._is_close("back", multi_ranger.back, min_distance):
                            velocity_x += velocity

                        if self._is_close("left", multi_ranger.left, min_distance):
                            velocity_y -= velocity

                        if self._is_close("right", multi_ranger.right, min_distance):
                            velocity_y += velocity

                        if self._is_close("up", multi_ranger.up, min_distance):
                            print("I must now land ...")
                            externallyTriggeredEvent = True
                            self._multiranger_push_stop_event.set()
                            break

                        motion_commander.start_linear_motion(
                            velocity_x,
                            velocity_y,
                            0.0
                        )

                        time.sleep(loop_delay)

            except Exception as e:
                print(f"Error in multiranger push: {e}")
                self.printDebug(f"Error in multiranger push: {e}")

            finally:
                print("Stopping ...")
                self._multiranger_push_stop_event.set()

                if motion_commander is not None:
                    try:
                        if getattr(motion_commander, "_is_flying", False):
                            motion_commander.start_linear_motion(0.0, 0.0, 0.0)
                            time.sleep(0.1)
                    except Exception as e:
                        print(f"Stop horizontal motion skipped: {e}")

                    try:
                        print("Landing ...")
                        if getattr(motion_commander, "_is_flying", False):
                            motion_commander.land()
                    except Exception as e:
                        print(f"Landing error: {e}")

                self.printDebug("finished:multiranger_push_simple()")
                self._multiranger_push_thread = None

                if externallyTriggeredEvent:
                    self.printDebug("finished:externallyTriggeredEvent")
                    self.stop_multiranger_push()
                    if self._multiranger_push_finished_callback is not None:
                        self._multiranger_push_finished_callback()

        self._multiranger_push_thread = threading.Thread(
            target=_worker,
            name="multiranger_push_worker",
            daemon=True
        )
        self._multiranger_push_thread.start()
        # _worker()
        print("Worker was finished ...")

    def stop_multiranger_push(self):
        self.printDebug("stop_multiranger_push()")

        if hasattr(self, "_multiranger_push_stop_event"):
            self._multiranger_push_stop_event.set()

        if (
                self._multiranger_push_thread is not None
                and self._multiranger_push_thread.is_alive()
        ):
            self._multiranger_push_thread.join(timeout=2.0)

        print("stop multiranger push OK")

class DebugLoggingCFOperationImpl(CFOperationStrategy):
    timeSleep = 0.1

    def activate_idle_simple(self):
        self.printDebug("\tactivate_idle_simple")
        self.mc = PositionHlCommander(self._scf, default_height=DEFAULT_HEIGHT, default_velocity=DEFAULT_VELOCITY)
        time.sleep(self.timeSleep)
        self.printDebug("\tI am idling now!!")

    def shutdown(self):
        self.printDebug("shutdown")
        self.mc.stop()

    def take_off_simple(self, height=DEFAULT_HEIGHT, velocity=DEFAULT_VELOCITY):
        self.printDebug(f"\tTakeOff")
        time.sleep(self.timeSleep)
        self.printDebug("TakeOff: I am hovering now.")

    def landing_simple(self):
        self.printDebug("Landing")
        time.sleep(self.timeSleep)
        self.printDebug("Landing: I am on the ground.")

    def navigate_to_simple(self, targetPoint: Point3D):
        self.printDebug(f"\tNavigate to: {targetPoint.x}, {targetPoint.y}, {targetPoint.z}")
        time.sleep(self.timeSleep)
        self.printDebug("\tNavigation: Target reached.")

    def run_sequence(self, sequence, origin_x, origin_y, origin_z, origin_yaw, loops: int = 1):
        self.printDebug(f"\tRunSequence: {sequence}")
        time.sleep(self.timeSleep)
        self.printDebug("\tRunSequence: Finished.")

    def follow_setpoints_simple(self, setpoints, velocity: Optional[float] = None):
        """Simulate the original Suite follower's point timing for debug runs."""
        points = _normalize_follow_setpoints(setpoints)
        velocity = _validate_follow_velocity(velocity)
        current_position = None
        for index, point in enumerate(points):
            target_position = point[:3]
            if current_position is None:
                distance = point[2]
            else:
                distance = _distance_xyz(current_position, target_position)
            wait_s = _follow_setpoint_wait(distance, velocity)
            self.printDebug(
                f"Debug follow_setpoints_simple[{index + 1}/{len(points)}]: "
                f"target={point}, distance={distance:.3f}m, wait={wait_s:.2f}s"
            )
            time_passed = 0.0
            while time_passed < wait_s:
                time.sleep(FOLLOW_SETPOINT_PERIOD_S)
                time_passed += FOLLOW_SETPOINT_PERIOD_S
            current_position = target_position
        self.printDebug(f"Debug follow_setpoints_simple completed ({len(points)} setpoints)")

    def rotate_yaw_simple(self, yaw_deg: float = 90.0, duration_s: float = 2.0):
        self.printDebug(
            f"Debug rotate yaw: yaw_deg={yaw_deg}, duration_s={duration_s}"
        )
        time.sleep(self.timeSleep)

    def spiral_simple(
            self,
            angle: float,
            r0: float,
            rF: float,
            duration_s: float,
            clockwise: bool = False
    ):
        self.printDebug(
            "Debug spiral: "
            f"angle={angle}, r0={r0}, rF={rF}, duration_s={duration_s}, "
            f"clockwise={clockwise}, ascent=0.0, sideways=False"
        )

    def initialize_led_deck(self):
        self.printDebug("Debug LED deck initialized")
        return {"orientation": "debug"}

    def set_led_color(self, r: int, g: int, b: int, w: int = 0):
        self.printDebug(
            f"Debug set_led_color: R={r}, G={g}, B={b}, W={w}"
        )
        return {"r": r, "g": g, "b": b, "w": w, "value": None, "deck": "debug"}

    def multiranger_push_simple(
            self,
            min_distance: float = 0.4,
            velocity: float = 0.2,
            loop_delay: float = 0.1
    ):
        self.printDebug(
            f"Debug multiranger push: "
            f"min_distance={min_distance}, velocity={velocity}, loop_delay={loop_delay}"
        )
        time.sleep(self.timeSleep)

    def stop_multiranger_push(self):
        self.printDebug("Debug stop multiranger push")

# for dscf simulator
class RosTopicCFOperationImpl(CFOperationStrategy, Node):

    def __init__(self, cf_prefix='/cf0', debug=False, dronePosEst=PositionEstimationStrategy, console=None):
        if rclpy is None or Node is None:
            raise RuntimeError("ROS 2 not available")

        self.cf_prefix = cf_prefix.rstrip('/')  # normalize: '/cf0/' -> '/cf0'

        CFOperationStrategy.__init__(self, scf=None, debug=debug, console=console)
        self.cf_id = int(self.cf_prefix.replace('/cf', ''))
        Node.__init__(self, node_name=f'ds_cf_ops_{self.cf_id}')

        self.takeoff_pub = self.create_publisher(Takeoff, f'{self.cf_prefix}/takeoff', 10)
        self.land_pub = self.create_publisher(Land, f'{self.cf_prefix}/land', 10)
        self.goto_pub = self.create_publisher(GoTo, f'{self.cf_prefix}/go_to', 10)

        self.positionEstimator = dronePosEst

        self.is_flying = False
        self.state = {}
        self.subscription = self.create_subscription(
            GenericLogData,
            f'{self.cf_prefix}/state',
            self.cb,
            10
        )

    def cb(self, msg: GenericLogData):
        self.pm_vbat = msg.values[0]
        self.charge_current = msg.values[1]
        self.pm_state = int(msg.values[2])
        self.can_fly = bool(msg.values[3])
        self.is_flying = bool(msg.values[4])
        self.is_tumbled = bool(msg.values[5])

    def activate_idle_simple(self):
        self.printDebug("ROS idle (no-op)")

    def shutdown(self):
        self.printDebug("ROS shutdown (no-op)")

    def take_off_simple(self, height=None, velocity=None):
        h0 = height
        v0 = velocity
        if h0 is None:
            h0 = DEFAULT_HEIGHT
        if v0 is None:
            v0 = DEFAULT_VELOCITY

        msg = Takeoff()
        msg.group_mask = 0
        msg.height = h0
        msg.use_current_yaw = True
        msg.duration.sec = 2
        self.takeoff_pub.publish(msg)
        self.wait_takeoff_landing_complete(target_z=h0, isTakeOff=True)

    def landing_simple(self):
        msg = Land()
        msg.group_mask = 0
        msg.height = 0.0
        msg.duration.sec = 2
        self.land_pub.publish(msg)
        self.wait_takeoff_landing_complete(target_z=0.0, isTakeOff=False)

    def navigate_to_simple(self, targetPoint: Point3D):
        msg = GoTo()
        msg.group_mask = 0
        msg.relative = False
        msg.linear = False
        msg.goal.x = targetPoint.x
        msg.goal.y = targetPoint.y
        msg.goal.z = targetPoint.z
        msg.duration.sec = 2
        self.goto_pub.publish(msg)
        self.wait_navigation_complete(targetPoint)

    def follow_setpoints_simple(self, setpoints, velocity: Optional[float] = None):
        """Follow absolute waypoints with ds-crazyflie's GoTo API.

        ROS does not expose the legacy low-level commander stream, so the closest
        backend-equivalent behaviour is one GoTo per waypoint using the original
        Suite's distance-based timing (including its 5 s repeated-point dwell).
        """
        points = _normalize_follow_setpoints(setpoints)
        velocity = _validate_follow_velocity(velocity)
        current_position = None
        try:
            current_position = tuple(
                float(value) for value in self.positionEstimator.position_estimate
            )
            if len(current_position) != 3 or not all(math.isfinite(v) for v in current_position):
                current_position = None
        except Exception:
            current_position = None

        for index, (x, y, z, yaw_deg) in enumerate(points):
            target = (x, y, z)
            if current_position is None:
                distance = z if index == 0 else _distance_xyz(points[index - 1], target)
            else:
                distance = _distance_xyz(current_position, target)
            duration_s = _follow_setpoint_wait(distance, velocity)
            yaw_rad = math.radians(yaw_deg)

            msg = GoTo()
            msg.group_mask = 0
            msg.relative = False
            msg.linear = False
            msg.goal = Point(x=x, y=y, z=z)
            msg.yaw = yaw_rad
            duration = Duration()
            duration.sec = int(duration_s)
            duration.nanosec = int((duration_s - int(duration_s)) * 1e9)
            msg.duration = duration
            self.goto_pub.publish(msg)

            # The ROS backend provides a single GoTo command rather than a 50 ms
            # stream; wait for its legacy-compatible duration, then verify arrival.
            time.sleep(duration_s)
            reached = self.wait_navigation_complete(
                Point3D(x, y, z), timeout=max(2.0, duration_s * 0.25)
            )
            if not reached:
                raise RuntimeError(
                    f"ROS waypoint {index + 1}/{len(points)} not reached: "
                    f"target=({x}, {y}, {z})"
                )
            current_position = target

        self.printDebug(f"ROS follow_setpoints_simple completed ({len(points)} setpoints)")

    def run_sequence(self, sequence, origin_x, origin_y, origin_z, origin_yaw, loops: int = 1):
        """
        Execute a compressed trajectory using only GoTo messages.

        New supported input (array-length=1 only):
          - sequence: list of dict elements with:
              - {"type":"start","x":..,"y":..,"z":..,"yaw":..}
              - {"type":"segment","duration":..,"x":[dx], "y":[dy], "z":[dz], "yaw":[dyaw]}

        Mapping (because we only support array length 1):
          - Each segment becomes one GoTo.
          - Treat x/y/z as per-segment relative increments (dx, dy, dz) in meters.
          - Treat yaw as per-segment relative increment (dyaw) in degrees unless you decide otherwise.
          - Convert to absolute goal using origin_* + accumulated relative offsets.
        """

        self.printDebug("ROS run_sequence() started")
        self.printDebug(f"\tOrigin: x={origin_x}, y={origin_y}, z={origin_z}, yaw={origin_yaw}")
        self.printDebug(f"\tElements: {len(sequence) if sequence else 0}")

        if not sequence:
            raise ValueError("Empty sequence")

        # Yaw in degrees for GoTo
        yaw_deg = float(origin_yaw)

        # Optional start element
        idx = 0
        first = sequence[0]
        if isinstance(first, dict) and first.get("type") == "start":
            idx = 1

        # Each segment -> one GoTo
        for seg_i in range(idx, len(sequence)):
            seg = sequence[seg_i]
            if not isinstance(seg, dict) or seg.get("type") != "segment":
                raise ValueError(f"Invalid trajectory element at index {seg_i}: {seg}")

            duration_s = float(seg.get("duration", 0.0))
            if duration_s <= 0.0:
                raise ValueError(f"Invalid duration at index {seg_i}: {duration_s}")

            # New format: x/y/z/yaw each are arrays of length 0 or 1
            def _get_coeff(axis: str, default: float = 0.0) -> float:
                arr = seg.get(axis, None)
                if arr is None:
                    return default
                if not isinstance(arr, list):
                    raise ValueError(f"Invalid '{axis}' (expected list) at index {seg_i}: {arr}")
                if len(arr) == 0:
                    return default
                if len(arr) != 1:
                    raise ValueError(f"Only array length 0 or 1 supported for '{axis}' at index {seg_i}: {arr}")
                return float(arr[0])

            dx = _get_coeff("x", 0.0)
            dy = _get_coeff("y", 0.0)
            dz = _get_coeff("z", 0.0)
            dyaw = _get_coeff("yaw", 0.0)

            # Absolute target
            ax = float(origin_x) + dx
            ay = float(origin_y) + dy
            az = float(origin_z) + dz
            ayaw = float(yaw_deg) + dyaw

            self.printDebug(
                f"Segment {seg_i}: dt={duration_s}s "
                f"rel=({dx},{dy},{dz}),(yaw={dyaw}) -> abs=({ax},{ay},{az}),(yaw={ayaw}) "
            )

            msg = GoTo()
            msg.group_mask = 0
            msg.relative = False
            msg.linear = False

            msg.goal = Point(x=ax, y=ay, z=az)
            msg.yaw = float(ayaw)  # degrees

            dur = Duration()
            dur.sec = int(duration_s)
            dur.nanosec = int((duration_s - int(duration_s)) * 1e9)
            msg.duration = dur

            self.goto_pub.publish(msg)

            ok = self.wait_navigation_complete(Point3D(ax, ay, az))
            if not ok:
                self.printDebug(f"Segment {seg_i} target not reached in time")
                return False

            self.printDebug(f"Segment {seg_i} reached")

        self.printDebug("ROS run_sequence() completed successfully")
        return True

    def rotate_yaw_simple(self, yaw_deg: float = 90.0, duration_s: float = 2.0):
        self.printDebug(
            f"ROS rotate_yaw_simple is not implemented yet "
            f"(yaw_deg={yaw_deg}, duration_s={duration_s})"
        )

    def spiral_simple(
            self,
            angle: float,
            r0: float,
            rF: float,
            duration_s: float,
            clockwise: bool = False
    ):
        raise NotImplementedError(
            "Spiral control is not implemented for --dscf mode"
        )

    # Helper
    def wait_takeoff_landing_complete(
            self,
            target_z: float,
            timeout: float = 5.0,
            isTakeOff: bool = True,
            z_tol: float = 0.05
    ):
        start = time.time()
        while time.time() - start < timeout:
            z = self.positionEstimator.position_estimate[2]
            if isTakeOff:
                if self.is_flying and abs(z - target_z) < z_tol:
                    return True
            else:
                if not self.is_flying and abs(z - target_z) < z_tol:
                    return True

            time.sleep(0.05)

        return False

    # Helper
    def wait_navigation_complete(
            self,
            targetPoint: Point3D,
            timeout: float = 5.0,
            pos_tol: float = 0.05
    ):
        start = time.time()

        while time.time() - start < timeout:
            x, y, z = self.positionEstimator.position_estimate

            if (
                    abs(x - targetPoint.x) < pos_tol and
                    abs(y - targetPoint.y) < pos_tol and
                    abs(z - targetPoint.z) < pos_tol
            ):
                return True

            time.sleep(0.05)

        return False

    def initialize_led_deck(self):
        self.printDebug("ROS Color LED support is not configured")
        return {"orientation": "unsupported"}

    def set_led_color(self, r: int, g: int, b: int, w: int = 0):
        raise NotImplementedError(
            "Color LED control is not implemented for --dscf mode"
        )

    def multiranger_push_simple(
            self,
            min_distance: float = 0.4,
            velocity: float = 0.2,
            loop_delay: float = 0.1
    ):
        self.printDebug(
            "ROS multiranger push is not implemented for ds-crazyflie yet "
            f"(min_distance={min_distance}, velocity={velocity}, loop_delay={loop_delay})"
        )

    def stop_multiranger_push(self):
        self.printDebug("ROS stop multiranger push (no-op)")
