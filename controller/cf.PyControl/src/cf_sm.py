import asyncio
import math
import time
from typing import Optional
from cflib.positioning.position_hl_commander import PositionHlCommander
from statemachine import StateMachine, State
from statemachine.contrib.diagram import DotGraphMachine
from cf_ops import CFOperationStrategy
from cf_positioning import PositionEstimationStrategy


class StateMachineDrone(StateMachine):
    _IS_DEBUG = False
    loggingPeriod_in_ms = 100  # ms

    _uav_name = "uav1"
    uavOpStrategyImpl = None
    goalReached = False
    isFlying = False
    targetPointsQueue = []

    _position_estimation_strategy: Optional["PositionEstimationStrategy"] = None

    _trajectory_sequence = None
    _trajectory_base_x = 0.0
    _trajectory_base_y = 0.0
    _trajectory_base_z = 0.0
    _trajectory_base_yaw = 0.0
    _loops = 1.0

    def __init__(self, drone_id: str, debug: bool = False):
        super().__init__()
        self._IS_DEBUG = debug
        if drone_id:
            self.set_uav_name(drone_id)
        self.current_transition = None
        self._takeoff_height = None
        self._takeoff_velocity = None
        self._multiranger_min_distance = 0.4
        self._multiranger_velocity = 0.2
        self._multiranger_loop_delay = 0.1
        self._rotate_yaw_deg = 90.0
        self._rotate_duration_s = 2.0
        self._spiral_angle = 2.0 * math.pi
        self._spiral_r0 = 0.5
        self._spiral_rF = 0.5
        self._spiral_duration_s = 8.0
        self._spiral_clockwise = False
        self._follow_setpoints = None
        self._follow_setpoints_return_state = None
        self._follow_setpoints_takeoff_height = None
        self._follow_setpoints_velocity = None
        self._follow_setpoints_error = None

    # State Machine
    # The OSGi lifecycle states
    installed = State('INSTALLED', initial=True)
    resolved = State('RESOLVED')
    starting = State('STARTING')
    active = State('ACTIVE')
    stopping = State('STOPPING')
    uninstalled = State('UNINSTALLED', final=True)

    # The UAV operation states
    idle = State('IDLE')
    hovering = State('HOVERING')
    flying = State('FLYING')
    flying_trajectory = State('FLYING_TRAJECTORY')
    follow_setpoints = State('FOLLOW_SETPOINTS')
    multiranger_push = State('MULTIRANGER_PUSH')
    landed = State('LANDING')
    shutdown = State('SHUTDOWN')

    # The transitions for a "OSGi"-like software bundle lifecycle
    install = installed.to(resolved, cond='dependencies_resolved')
    start = resolved.to(starting)
    initialize = starting.to(active)
    stop = active.to(stopping)
    stopped = stopping.to(resolved)
    uninstall = resolved.to(uninstalled)

    # The transitions for UAV operation
    activate_idle = active.to(idle)
    begin_takeoff = idle.to(hovering)  # cond="reached_Height"
    begin_landing = hovering.to(landed)
    begin_nav_goal_sequence = hovering.to(flying)
    begin_fly_trajectory = hovering.to(flying_trajectory)
    finish_fly_trajectory = flying_trajectory.to(hovering)
    begin_follow_setpoints = idle.to(follow_setpoints) | hovering.to(follow_setpoints)
    finish_follow_setpoints_to_idle = follow_setpoints.to(idle)
    finish_follow_setpoints_to_hovering = follow_setpoints.to(hovering)
    start_rotating = hovering.to(hovering)
    start_spiral = hovering.to(hovering)
    begin_multiranger_push = idle.to(multiranger_push)
    end_multiranger_push = multiranger_push.to(idle)

    next_nav_goal = flying.to(flying, cond='goal_reached')
    keep_hovering = flying.to(hovering, cond='goal_reached')
    landing_completed = landed.to(idle, cond="is_not_flying")
    shutdown_command = idle.to(shutdown) | hovering.to(shutdown)
    begin_stopping = shutdown.to(stopping)

    def set_rotate_yaw_params(self, yaw_deg: float = 90.0, duration_s: float = 2.0):
        if float(duration_s) <= 0.0:
            raise ValueError("duration_s must be > 0")

        self._rotate_yaw_deg = float(yaw_deg)
        self._rotate_duration_s = float(duration_s)


    def get_rotate_yaw_params(self):
        return {
            "yaw_deg": self._rotate_yaw_deg,
            "duration_s": self._rotate_duration_s
        }

    def set_spiral_params(
            self,
            angle: float = 2.0 * math.pi,
            r0: float = 0.5,
            rF: float = 0.5,
            duration_s: float = 8.0,
            clockwise: bool = False
    ):
        def finite_float(name, value):
            if isinstance(value, bool):
                raise ValueError(f"{name} must be a finite number")
            try:
                value = float(value)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"{name} must be a finite number") from exc
            if not math.isfinite(value):
                raise ValueError(f"{name} must be a finite number")
            return value

        angle = finite_float("angle", angle)
        r0 = finite_float("r0", r0)
        rF = finite_float("rF", rF)
        duration_s = finite_float("duration_s", duration_s)

        if angle == 0.0 or abs(angle) > 2.0 * math.pi:
            raise ValueError("angle must be non-zero and within -2*pi..2*pi radians")
        if r0 <= 0.0:
            raise ValueError("r0 must be > 0")
        if rF <= 0.0:
            raise ValueError("rF must be > 0")
        if duration_s <= 0.0:
            raise ValueError("duration_s must be > 0")
        if not isinstance(clockwise, bool):
            raise ValueError("clockwise must be a boolean")

        self._spiral_angle = angle
        self._spiral_r0 = r0
        self._spiral_rF = rF
        self._spiral_duration_s = duration_s
        self._spiral_clockwise = clockwise

    def get_spiral_params(self):
        return {
            "angle": self._spiral_angle,
            "r0": self._spiral_r0,
            "rF": self._spiral_rF,
            "duration_s": self._spiral_duration_s,
            "clockwise": self._spiral_clockwise,
            "ascent": 0.0,
            "sideways": False,
        }

    def set_led_color(self, r: int, g: int, b: int, w: int = 0):
        if self.uavOpStrategyImpl is None:
            raise RuntimeError("No CF Operation Strategy selected!")

        return self.uavOpStrategyImpl.set_led_color(r=r, g=g, b=b, w=w)

    def set_multiranger_push_params(
            self,
            min_distance: float = 0.4,
            velocity: float = 0.2,
            loop_delay: float = 0.1
    ):
        if float(min_distance) <= 0.0:
            raise ValueError("min_distance must be > 0")
        if float(velocity) <= 0.0:
            raise ValueError("velocity must be > 0")
        if float(loop_delay) <= 0.0:
            raise ValueError("loop_delay must be > 0")

        self._multiranger_min_distance = float(min_distance)
        self._multiranger_velocity = float(velocity)
        self._multiranger_loop_delay = float(loop_delay)

    def get_multiranger_push_params(self):
        return {
            "min_distance": self._multiranger_min_distance,
            "velocity": self._multiranger_velocity,
            "loop_delay": self._multiranger_loop_delay
        }

    def set_takeoff_params(self, height=None, velocity=None):
        if height is not None and float(height) <= 0.0:
            raise ValueError("height must be > 0")
        if velocity is not None and float(velocity) <= 0.0:
            raise ValueError("velocity must be > 0")

        self._takeoff_height = None if height is None else float(height)
        self._takeoff_velocity = None if velocity is None else float(velocity)

    def get_takeoff_height(self):
        return self._takeoff_height

    def get_takeoff_velocity(self):
        return self._takeoff_velocity

    def setPositionEstimator(self, strategy):
        if strategy is None:
            raise ValueError("PositionEstimationStrategy must not be None")

        if not isinstance(strategy, PositionEstimationStrategy):
            raise TypeError(
                f"strategy must be of type {PositionEstimationStrategy.__qualname__}"
            )

        self._position_estimation_strategy = strategy

    def getPositionEstimator(self):
        if self._position_estimation_strategy is None:
            raise RuntimeError("PositionEstimationStrategy has not been set")
        return self._position_estimation_strategy

    def hasPositionEstimator(self) -> bool:
        return self._position_estimation_strategy is not None

    @property
    def uav_name(self):
        return self._uav_name

    def set_uav_name(self, drone_id):
        if not drone_id:
            raise ValueError("drone_id must be set and cannot be None or empty")
        self._uav_name = drone_id

    def set_uavOpsImpl(self, uavOpsImpl):
        if not uavOpsImpl:
            raise ValueError(
                f"uavOpsImpl must be set and cannot be None or empty. uavOpsImpl must be of type {CFOperationStrategy.__qualname__}")
        self.uavOpStrategyImpl = uavOpsImpl

        if hasattr(self.uavOpStrategyImpl, "set_multiranger_push_finished_callback"):
            self.uavOpStrategyImpl.set_multiranger_push_finished_callback(self._on_multiranger_push_finished)

    def _on_multiranger_push_finished(self):
        self.printDebug("External multiranger event received; ending multiranger push state")

        if self.current_state == self.multiranger_push:
            self.end_multiranger_push()

    def printDebug(self, msg: str):
        if self._IS_DEBUG:
            print(msg)

    def set_trajectory_sequence(self, sequence):
        if sequence is None or len(sequence) == 0:
            raise ValueError("Trajectory sequence must not be empty")
        self._trajectory_sequence = sequence

    def set_trajectory_base(self, x: float, y: float, z: float, yaw: float = 0.0, loops: int=1):
        self._trajectory_base_x = float(x)
        self._trajectory_base_y = float(y)
        self._trajectory_base_z = float(z)
        self._trajectory_base_yaw = float(yaw)
        self._loops = int(loops)

    def get_trajectory_sequence(self):
        return self._trajectory_sequence

    def get_trajectory_base_x(self):
        return self._trajectory_base_x

    def get_trajectory_base_y(self):
        return self._trajectory_base_y

    def get_trajectory_base_z(self):
        return self._trajectory_base_z

    def get_trajectory_base_yaw(self):
        return self._trajectory_base_yaw

    def get_loops(self):
        return self._loops

    def set_follow_setpoints(
            self,
            setpoints,
            takeoff_height: Optional[float] = None,
            velocity: Optional[float] = None,
    ):
        """Store absolute (x, y, z, yaw_degrees) waypoints for execution.

        From IDLE, the state machine wraps the path in takeoff and landing.
        From HOVERING, it follows the path without initiating takeoff/landing.
        """
        state = self.get_current_state()
        if state not in {"idle", "hovering"}:
            raise ValueError(
                "FOLLOW_SETPOINTS can only start from idle or hovering; "
                f"current state is {state!r}"
            )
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
                    raise ValueError(f"setpoints[{index}].{axis} must be finite numeric")
                try:
                    number = float(value)
                except (TypeError, ValueError) as exc:
                    raise ValueError(
                        f"setpoints[{index}].{axis} must be finite numeric"
                    ) from exc
                if not math.isfinite(number):
                    raise ValueError(f"setpoints[{index}].{axis} must be finite numeric")
                values.append(number)
            normalized.append(tuple(values))

        def _optional_positive(name, value):
            if value is None:
                return None
            if isinstance(value, bool):
                raise ValueError(f"{name} must be a finite number > 0")
            try:
                number = float(value)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"{name} must be a finite number > 0") from exc
            if not math.isfinite(number) or number <= 0.0:
                raise ValueError(f"{name} must be a finite number > 0")
            return number

        validated_takeoff_height = _optional_positive("takeoff_height", takeoff_height)
        validated_velocity = _optional_positive("velocity", velocity)
        self._follow_setpoints = normalized
        self._follow_setpoints_return_state = state
        self._follow_setpoints_takeoff_height = validated_takeoff_height
        self._follow_setpoints_velocity = validated_velocity
        self._follow_setpoints_error = None

    def get_follow_setpoints(self):
        return self._follow_setpoints

    def get_follow_setpoints_params(self):
        return {
            "return_state": self._follow_setpoints_return_state,
            "takeoff_height": self._follow_setpoints_takeoff_height,
            "velocity": self._follow_setpoints_velocity,
            "error": self._follow_setpoints_error,
            "setpoint_count": len(self._follow_setpoints or []),
        }

    def _execute_follow_setpoints(self):
        """Execute a setpoint path and always leave FOLLOW_SETPOINTS on failure.

        This method runs from ``after_transition``.  Do not re-raise an
        operation exception here: raising out of a state-machine callback can
        interrupt the enclosing transition after a nested recovery transition
        has already run.  The original error is retained in
        ``_follow_setpoints_error`` and the HTTP route reports it after this
        callback returns.
        """
        return_state = self._follow_setpoints_return_state

        try:
            if self.uavOpStrategyImpl is None:
                raise RuntimeError("No CF Operation Strategy selected!")
            if not self._follow_setpoints:
                raise RuntimeError("Setpoints were not configured before FOLLOW_SETPOINTS")

            if return_state == "idle":
                self.printDebug("FOLLOW_SETPOINTS: starting from IDLE; taking off")
                self.uavOpStrategyImpl.take_off_simple(
                    height=self._follow_setpoints_takeoff_height,
                    velocity=None,
                )

            self.uavOpStrategyImpl.follow_setpoints_simple(
                self._follow_setpoints,
                velocity=self._follow_setpoints_velocity,
            )

            if return_state == "idle":
                self.printDebug("FOLLOW_SETPOINTS: path complete; landing")
                self.uavOpStrategyImpl.landing_simple()
                self.finish_follow_setpoints_to_idle()
            else:
                self.finish_follow_setpoints_to_hovering()
            return

        except Exception as exc:
            self._follow_setpoints_error = str(exc)
            self.printDebug(f"FOLLOW_SETPOINTS failed: {exc}")

        # A transition callback can raise after the state change has already
        # committed.  In that case, keep the state that was successfully set
        # and avoid repeating takeoff/landing operations.
        if self.get_current_state() != "follow_setpoints":
            return

        # If the flight began from the ground, attempt to land before restoring
        # IDLE.  A failed landing must not be represented as IDLE; instead use
        # HOVERING as the recoverable control state so the caller can issue a
        # landing command or other recovery action.  For a path that began while
        # hovering, restore HOVERING directly and leave the aircraft airborne.
        landed_safely = False
        if return_state == "idle" and self.uavOpStrategyImpl is not None:
            try:
                self.uavOpStrategyImpl.landing_simple()
                landed_safely = True
                self.printDebug("FOLLOW_SETPOINTS recovery landing completed")
            except Exception as landing_exc:
                detail = f"recovery landing failed: {landing_exc}"
                self._follow_setpoints_error = f"{self._follow_setpoints_error}; {detail}"
                self.printDebug(f"FOLLOW_SETPOINTS {detail}; restoring HOVERING for recovery access")

        target_state = "idle" if landed_safely else "hovering"
        transition = (
            self.finish_follow_setpoints_to_idle
            if target_state == "idle"
            else self.finish_follow_setpoints_to_hovering
        )
        try:
            if self.get_current_state() == "follow_setpoints":
                transition()
        except Exception as transition_exc:
            # Some state-machine callbacks (for example graph rendering) may
            # fail after the state itself has changed.  Inspect the actual
            # state before trying the alternate recovery transition.
            self.printDebug(f"FOLLOW_SETPOINTS state recovery transition failed: {transition_exc}")

        if self.get_current_state() == "follow_setpoints":
            # Last-resort state exit: prefer an accessible HOVERING state over
            # leaving all ordinary controls blocked in FOLLOW_SETPOINTS.
            try:
                self.finish_follow_setpoints_to_hovering()
            except Exception as transition_exc:
                self.printDebug(f"FOLLOW_SETPOINTS fallback to HOVERING failed: {transition_exc}")

        if self.get_current_state() == "follow_setpoints":
            detail = "state recovery failed; FOLLOW_SETPOINTS remains active"
            self._follow_setpoints_error = f"{self._follow_setpoints_error}; {detail}"
            self.printDebug(f"FOLLOW_SETPOINTS {detail}")

    # Conditional methods for transitions (if needed)
    def dependencies_resolved(self):
        return True

    # Add custom logic here
    def goal_reached(self):
        self.goalReached = True
        self.printDebug(f"<Condition/> reached for [{self.current_state}]: goal_reached={self.goalReached}")
        return self.goalReached

    def can_install(self):
        return True

    def is_not_flying(self):
        self.printDebug(f"<Condition> Checking for [{self.current_state}]: is_Flying={self.isFlying}")
        while self.isFlying:
            time.sleep(self.loggingPeriod_in_ms / 2 / 1000)
        self.printDebug(f"</Condition> reached for [{self.current_state}]: is_Flying={self.isFlying}")
        return True

    def before_transition(self, event, state):
        self.current_transition = event
        return "before_transition_return"

    # This is for executing long-running UAV-actions
    def on_transition(self, event, state):
        self.printDebug(f"OT: On '{event}' at state '{state.id}' .")

        if event == "initialize":
            if self.uavOpStrategyImpl is None:
                raise Exception("No CF Operation Strategy selected!")
            if self.uavOpStrategyImpl.requires_scf() and not self.uavOpStrategyImpl.isSetSCF():
                raise Exception("SCF not initialized for CF operation strategy!")
        if event == "activate_idle":
            self.uavOpStrategyImpl.activate_idle_simple()
        if event == "begin_takeoff":
            h = self.get_takeoff_height()
            v = self.get_takeoff_velocity()
            self.uavOpStrategyImpl.take_off_simple(height=h, velocity=v)
        if event == "begin_landing":
            self.uavOpStrategyImpl.landing_simple()
        if event == "begin_nav_goal_sequence" or event == "next_nav_goal":
            navigate_to_simple(self)
        if event == "begin_fly_trajectory":
            start_trajectory(self)
        if event == "start_rotating":
            params = self.get_rotate_yaw_params()
            self.uavOpStrategyImpl.rotate_yaw_simple(
                yaw_deg=params["yaw_deg"],
                duration_s=params["duration_s"]
            )
        if event == "start_spiral":
            params = self.get_spiral_params()
            self.uavOpStrategyImpl.spiral_simple(
                angle=params["angle"],
                r0=params["r0"],
                rF=params["rF"],
                duration_s=params["duration_s"],
                clockwise=params["clockwise"],
            )
        if event == "begin_multiranger_push":
            print("Multiranger Push will be started now.")
            params = self.get_multiranger_push_params()
            self.uavOpStrategyImpl.multiranger_push_simple(
                min_distance=params["min_distance"],
                velocity=params["velocity"],
                loop_delay=params["loop_delay"]
            )
        if event == "end_multiranger_push":
            print("end_multiranger_push called on transition.")
            self.uavOpStrategyImpl.stop_multiranger_push()
        if event == "shutdown_command":
            self.uavOpStrategyImpl.shutdown()

        return "on_transition_return"

    def on_exit_state(self, event, state):
        self.printDebug(f"OnExState: Exiting '{state.id}' state from '{event}' event.")
        return "on_exit_state"

    def on_enter_state(self, event, state):
        self.printDebug(f"OnEnState: Entering '{state.id}' state from '{event}' event.")
        self.writeSMGraph()
        # if state == self.hovering:
        #     self.printDebug("\tHovering now")
            # time.sleep(0.1)
        return "on_enter_state"

    def after_transition(self, event, state):
        self.printDebug(f"AT: After '{event}' at state '{state.id}'.")
        if state == self.follow_setpoints and event == "begin_follow_setpoints":
            self._execute_follow_setpoints()
        if state == self.flying and (event == "next_nav_goal" or event == "begin_nav_goal_sequence"):
            if len(self.targetPointsQueue) != 0:
                self.printDebug(f"\tNext Nav-Goal Count: {len(self.targetPointsQueue)}")
                self.next_nav_goal()
            else:
                self.printDebug("\tNav-Goals are empty.")
                self.keep_hovering()
        if state == self.landed:
            self.printDebug("\tState landed reached")
            self.landing_completed()
        self.writeSMGraph()
        return "after_transition"

    def writeSMGraph(self):
        asyncio.run(self.writePNG())

    # Generate the state diagram
    async def writePNG(self):
        smGraph = DotGraphMachine(self)
        smGraphPath = "./webview/img/" + self._uav_name + ".png"
        dot = smGraph()
        dot.write_png(smGraphPath)

    def get_current_state(self):
        return self.current_state.id

    def get_current_transition(self):
        return self.current_transition


# Track the flying state
def checkIfFlying(drone: StateMachineDrone):
    return drone.isFlying


# This method implements a larger action sequence in the state machine.
# It  implements navigation for drones based on a set of coordinates.
# It wraps calls to the atomic action "navigate_to_simple" of a drone
def navigate_to_simple(drone: StateMachineDrone):
    if isinstance(drone.uavOpStrategyImpl.mc, PositionHlCommander):
        drone.printDebug(f"\tCurrent Position H1Commander: {drone.uavOpStrategyImpl.mc.get_position()}")
    if len(drone.targetPointsQueue) != 0:
        targetPoint = drone.targetPointsQueue.pop(0)

        # Possibility to modify coordinates here, using other estimates
        drone.uavOpStrategyImpl.navigate_to_simple(targetPoint=targetPoint)

        if isinstance(drone.uavOpStrategyImpl.mc, PositionHlCommander):
            drone.printDebug(f"\tCurrent Position H1Commander (LPS): {drone.uavOpStrategyImpl.mc.get_position()}")
        return
    drone.printDebug("\tAll Nav-Goals finished! keep hovering now.")
    drone.keep_hovering()

def start_trajectory(drone: StateMachineDrone):
    drone.printDebug("Flying trajectory now!")

    sequence = drone.get_trajectory_sequence()
    x0 = drone.get_trajectory_base_x()
    y0 = drone.get_trajectory_base_y()
    z0 = drone.get_trajectory_base_z()
    yaw0 = drone.get_trajectory_base_yaw()
    loops = drone.get_loops()

    drone.printDebug("Trajectory parameters:")
    drone.printDebug(f"\tBase position:")
    drone.printDebug(f"\t\tx    = {x0}")
    drone.printDebug(f"\t\ty    = {y0}")
    drone.printDebug(f"\t\tz    = {z0}")
    drone.printDebug(f"\t\tyaw  = {yaw0}")
    drone.printDebug(f"\t\tloops  = {loops}")

    if sequence is None:
        raise RuntimeError("Trajectory sequence not set before starting trajectory")

    drone.uavOpStrategyImpl.run_sequence(sequence=sequence, origin_x=x0, origin_y=y0, origin_z=z0, origin_yaw=yaw0, loops=loops)

    return drone.finish_fly_trajectory()