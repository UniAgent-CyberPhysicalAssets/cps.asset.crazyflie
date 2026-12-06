import math
import sys
from pathlib import Path

from flask import Blueprint, jsonify, request, current_app
from statemachine import exceptions
from werkzeug.routing import BaseConverter, ValidationError

from cf_positioning import Point3D


TRAJECTORY_BUILDER_PLUGIN_DIR = (
    Path(__file__).resolve().parents[1]
    / "plugin"
    / "trajectory-setpoint-builder"
)
if TRAJECTORY_BUILDER_PLUGIN_DIR.is_dir():
    plugin_path = str(TRAJECTORY_BUILDER_PLUGIN_DIR)
    if plugin_path not in sys.path:
        sys.path.insert(0, plugin_path)

from trajectory_setpoint_builder import TrajectorySetpointBuilder


drone_blueprint = Blueprint('drone', __name__)
DEBUG = False


@drone_blueprint.errorhandler(exceptions.TransitionNotAllowed)
def handle_transition_not_allowed_error(error):
    return jsonify({"error": str(error)}), 400


@drone_blueprint.route('/routes', methods=['GET'])
def routes():
    urls = []
    for rule in current_app.url_map.iter_rules():
        if DEBUG:
            print(f"http://{request.host}{rule}")
        urls.append(f"http://{request.host}{rule}")
    return jsonify({"routes": urls})


@drone_blueprint.route('/install', methods=['POST'])
def install():
    drone = current_app.config['DRONE']
    if drone.can_install():
        drone.install()
        return jsonify({"message": "Transitioned to", "state": drone.get_current_state()})
    return jsonify({"message": "Cannot transition to", "state": drone.get_current_state()}), 400


@drone_blueprint.route('/start', methods=['POST'])
def start():
    drone = current_app.config['DRONE']
    drone.start()
    return jsonify({"message": "Transitioned to", "state": drone.get_current_state()})


@drone_blueprint.route('/initialize', methods=['POST'])
def initialize():
    drone = current_app.config['DRONE']
    drone.initialize()
    return jsonify({"message": "Transitioned to", "state": drone.get_current_state()})


@drone_blueprint.route('/stop', methods=['POST'])
def stop():
    drone = current_app.config['DRONE']
    drone.stop()
    return jsonify({"message": "Transitioned to", "state": drone.get_current_state()})


@drone_blueprint.route('/uninstall', methods=['POST'])
def uninstall():
    drone = current_app.config['DRONE']
    drone.uninstall()
    return jsonify({"message": "Transitioned to", "state": drone.get_current_state()})


@drone_blueprint.route('/activate_idle', methods=['POST'])
def activate_idle():
    drone = current_app.config['DRONE']
    drone.activate_idle()
    return jsonify({"message": "Transitioned to", "state": drone.get_current_state()})


@drone_blueprint.route('/begin_takeoff', methods=['POST'])
def begin_takeoff():
    drone = current_app.config['DRONE']
    data = request.get_json(silent=True) or {}

    # Optional overrides (meters, m/s)
    height = data.get("height", None)
    velocity = data.get("velocity", None)

    try:
        if height is not None:
            height = float(height)
        if velocity is not None:
            velocity = float(velocity)

        drone.set_takeoff_params(height=height, velocity=velocity)
        drone.begin_takeoff()

        return jsonify({
            "message": "Transitioned to",
            "state": drone.get_current_state(),
            "takeoff": {"height": height, "velocity": velocity}
        })
    except Exception as e:
        return jsonify({"error": str(e), "state": drone.get_current_state()}), 400

@drone_blueprint.route('/begin_landing', methods=['POST'])
def begin_landing():
    drone = current_app.config['DRONE']
    drone.begin_landing()
    return jsonify({"message": "Transitioned to", "state": drone.get_current_state()})


@drone_blueprint.route('/navigate/<string:x>/<string:y>/<string:z>', methods=['POST'])
def navigate_to(x, y, z):
    x, y, z = float(x), float(y), float(z)
    drone = current_app.config['DRONE']
    print(f"API: Point3D(x,y,z): Point3D({x},{y},{z})")
    drone.targetPointsQueue.append(Point3D(x, y, z))
    drone.begin_nav_goal_sequence()
    return jsonify({"message": f'Navigating to ({x}, {y}, {z}) completed', "state": drone.get_current_state()})


@drone_blueprint.route('/navigate/append/<string:x>/<string:y>/<string:z>', methods=['POST'])
def append_navigation_goal(x, y, z):
    x, y, z = float(x), float(y), float(z)
    drone = current_app.config['DRONE']
    print(f"API: Point3D(x,y,z): Point3D({x},{y},{z})")
    drone.targetPointsQueue.append(Point3D(x, y, z))
    return jsonify(
        {"message": f'Appended Target for Navigation to ({x}, {y}, {z})', "state": drone.get_current_state()})


def _ready_estimated_position(drone):
    """Return a validated current XYZ estimate or raise a clear error."""
    estimator = drone.getPositionEstimator()
    if not estimator.is_ready():
        raise RuntimeError("Position estimator not ready yet")
    position = tuple(float(value) for value in estimator.position_estimate)
    if len(position) != 3 or not all(math.isfinite(value) for value in position):
        raise ValueError(f"Invalid position estimate: {position!r}")
    return estimator, position


def _load_pattern_space(data, current_position, current_state):
    """Resolve an inline or YAML space; otherwise center a default space locally."""
    inline_space = data.get("space")
    yaml_space = data.get("space_yaml")
    if inline_space is not None and yaml_space is not None:
        raise ValueError("Provide either 'space' or 'space_yaml', not both")

    if inline_space is not None:
        return TrajectorySetpointBuilder.validate_space_config(inline_space), False

    if yaml_space is not None:
        if not isinstance(yaml_space, str) or not yaml_space.strip():
            raise ValueError("space_yaml must be a non-empty path string")
        default_space_root = Path(__file__).resolve().parents[1]
        allowed_root = Path(
            current_app.config.get("TRAJECTORY_SPACE_DIR", default_space_root)
        ).resolve()
        candidate = Path(yaml_space)
        if not candidate.is_absolute():
            candidate = allowed_root / candidate
        candidate = candidate.resolve()
        try:
            candidate.relative_to(allowed_root)
        except ValueError as exc:
            raise ValueError(
                f"space_yaml must be inside the configured trajectory space directory: {allowed_root}"
            ) from exc
        return TrajectorySetpointBuilder.load_space_yaml(candidate), False

    # Without a supplied space, center the requested pattern at the current estimator position.
    x, y, z = current_position
    params = data.get("parameters", {})
    radius = float(params.get("radius", 0.5))
    side_length = float(params.get("side_length", 1.0))
    takeoff_height = data.get("takeoff_height")
    if takeoff_height is None:
        takeoff_height = 0.55
    else:
        takeoff_height = float(takeoff_height)
    default_altitude = z if current_state == "hovering" else z + takeoff_height
    altitude = float(params.get("altitude", default_altitude))
    if not all(math.isfinite(value) for value in (radius, side_length, altitude)):
        raise ValueError("radius, side_length, and altitude must be finite numbers")
    if radius <= 0.0 or side_length <= 0.0:
        raise ValueError("radius and side_length must be > 0")
    if current_state == "idle" and altitude <= z:
        raise ValueError("An IDLE-start pattern altitude must be above the current ground position")
    extent = max(radius, side_length / 2.0, 0.5)
    space = {
        "home": {"x": x, "y": y, "z": z},
        "range": {"x": extent, "y": extent, "z": max(0.0, altitude - z)},
    }
    params.setdefault("radius", radius)
    params.setdefault("side_length", side_length)
    params.setdefault("altitude", altitude)
    data["parameters"] = params
    return TrajectorySetpointBuilder.validate_space_config(space), True


@drone_blueprint.route('/follow-setpoints', methods=['POST'])
def follow_setpoints():
    """Execute absolute [x, y, z, yaw_degrees] waypoints through FOLLOW_SETPOINTS.

    From IDLE the state machine wraps the waypoint path in takeoff and landing.
    From HOVERING it follows the path without initiating takeoff or landing.
    """
    drone = current_app.config['DRONE']
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
        return jsonify({"error": "Request body must be a JSON object"}), 400

    try:
        source_state = drone.get_current_state()
        if source_state not in {"idle", "hovering"}:
            return jsonify({
                "error": "FOLLOW_SETPOINTS can only start from idle or hovering",
                "state": source_state,
            }), 409
        try:
            _ready_estimated_position(drone)
        except RuntimeError as exc:
            return jsonify({"error": str(exc), "state": source_state}), 409

        setpoints = data.get("setpoints")
        takeoff_height = data.get("takeoff_height")
        velocity = data.get("velocity")
        drone.set_follow_setpoints(
            setpoints,
            takeoff_height=takeoff_height if source_state == "idle" else None,
            velocity=velocity,
        )
        drone.begin_follow_setpoints()
        params = drone.get_follow_setpoints_params()
        if params.get("error"):
            raise RuntimeError(params["error"])
        return jsonify({
            "message": "Setpoint path completed",
            "source_state": source_state,
            "state": drone.get_current_state(),
            "setpoint_count": params["setpoint_count"],
            "completed": True,
        })
    except (TypeError, ValueError) as exc:
        return jsonify({"error": str(exc), "state": drone.get_current_state()}), 400
    except Exception as exc:
        params = drone.get_follow_setpoints_params()
        return jsonify({
            "error": str(exc),
            "operation_error": params.get("error"),
            "state": drone.get_current_state(),
        }), 500


@drone_blueprint.route('/follow-pattern', methods=['POST'])
def follow_pattern():
    """Build a named pattern and execute its pattern-only waypoints.

    Request fields: pattern, optional parameters, and either inline ``space``
    or a server-local ``space_yaml`` path. When no space is supplied, the
    current estimated pose becomes the pattern center.
    """
    drone = current_app.config['DRONE']
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
        return jsonify({"error": "Request body must be a JSON object"}), 400

    try:
        source_state = drone.get_current_state()
        if source_state not in {"idle", "hovering"}:
            return jsonify({
                "error": "FOLLOW_SETPOINTS can only start from idle or hovering",
                "state": source_state,
            }), 409
        try:
            _, current_position = _ready_estimated_position(drone)
        except RuntimeError as exc:
            return jsonify({"error": str(exc), "state": source_state}), 409

        pattern = data.get("pattern")
        if not isinstance(pattern, str) or not pattern.strip():
            raise ValueError("pattern must be a non-empty string")
        pattern = pattern.strip().lower()
        parameters = data.get("parameters", {})
        if not isinstance(parameters, dict):
            raise ValueError("parameters must be a JSON object")
        data = dict(data)
        data["parameters"] = dict(parameters)
        space, generated_default_space = _load_pattern_space(data, current_position, source_state)
        parameters = data["parameters"]
        if generated_default_space:
            altitude = float(parameters["altitude"])
        else:
            home = space["home"]
            ranges = space["range"]
            altitude = float(parameters.get("altitude", home["z"] + ranges["z"]))

        setpoints = TrajectorySetpointBuilder.build(
            [pattern],
            space,
            random_seed=data.get("random_seed"),
            include_takeoff_landing=False,
            pattern_parameters=parameters,
        )
        if not setpoints:
            raise ValueError("The selected pattern generated no setpoints")

        # When starting on the ground, preserve the suite's full-flight shape:
        # take off, transit to the configured home at pattern altitude, execute
        # the pattern, return home at altitude, then land via the state machine.
        if source_state == "idle":
            home = space["home"]
            home_yaw = float(parameters.get("yaw", 0.0))
            home_setpoint = (home["x"], home["y"], altitude, home_yaw)
            setpoints = [home_setpoint] + list(setpoints) + [home_setpoint]

        takeoff_height = data.get("takeoff_height")
        if source_state == "idle":
            if altitude <= current_position[2]:
                raise ValueError(
                    "Pattern altitude must be above the current ground position when starting from IDLE"
                )
            if takeoff_height is None:
                takeoff_height = altitude - current_position[2]
            else:
                if isinstance(takeoff_height, bool):
                    raise ValueError("takeoff_height must be a finite number > 0")
                takeoff_height = float(takeoff_height)
            if not math.isfinite(takeoff_height) or takeoff_height <= 0.0:
                raise ValueError("takeoff_height must be a finite number > 0 when starting from IDLE")
        else:
            takeoff_height = None

        drone.set_follow_setpoints(
            setpoints,
            takeoff_height=takeoff_height,
            velocity=data.get("velocity"),
        )
        drone.begin_follow_setpoints()
        params = drone.get_follow_setpoints_params()
        if params.get("error"):
            raise RuntimeError(params["error"])
        return jsonify({
            "message": f"Pattern '{pattern}' completed",
            "pattern": pattern,
            "source_state": source_state,
            "state": drone.get_current_state(),
            "setpoint_count": params["setpoint_count"],
            "completed": True,
        })
    except (TypeError, ValueError) as exc:
        return jsonify({"error": str(exc), "state": drone.get_current_state()}), 400
    except Exception as exc:
        params = drone.get_follow_setpoints_params()
        return jsonify({
            "error": str(exc),
            "operation_error": params.get("error"),
            "state": drone.get_current_state(),
        }), 500


@drone_blueprint.route('/fly-trajectory', methods=['POST'])
def fly_trajectory():
    drone = current_app.config['DRONE']

    data = request.get_json(silent=True) or {}

    try:
        posEstimator = drone.getPositionEstimator()
    except Exception as e:
        return jsonify({
            "error": f"Position estimator not configured: {e}",
            "state": drone.get_current_state()
        }), 500

    if not posEstimator.is_ready():
        return jsonify({
            "error": "Position estimator not ready yet",
            "state": drone.get_current_state()
        }), 409

    default_x, default_y, default_z = posEstimator.position_estimate
    default_yaw = posEstimator.flight_attitude_estimate[0]  # Yaw, Pitch, Roll

    sequence = data.get("sequence", [])
    base_x = float(data.get("base_x", default_x))
    base_y = float(data.get("base_y", default_y))
    base_z = float(data.get("base_z", default_z))
    base_yaw = float(data.get("base_yaw", default_yaw))
    loops = float(data.get("loops", 1.0))

    drone.set_trajectory_sequence(sequence)
    drone.set_trajectory_base(x=base_x, y=base_y, z=base_z, yaw=base_yaw, loops=loops)

    try:
        drone.begin_fly_trajectory()
        return jsonify({
            "message": f"Trajectory accepted ({len(sequence)} points)",
            "state": drone.get_current_state()
        })
    except Exception as e:
        return jsonify({
            "error": str(e),
            "state": drone.get_current_state()
        }), 500

@drone_blueprint.route('/start_rotating', methods=['POST'])
def start_rotating():
    drone = current_app.config['DRONE']
    data = request.get_json(silent=True) or {}

    try:
        yaw_deg = float(data.get("yaw_deg", 90.0))
        duration_s = float(data.get("duration_s", 2.0))

        drone.set_rotate_yaw_params(
            yaw_deg=yaw_deg,
            duration_s=duration_s
        )

        drone.start_rotating()

        return jsonify({
            "message": "Transitioned to",
            "state": drone.get_current_state(),
            "rotate_yaw": {
                "yaw_deg": yaw_deg,
                "duration_s": duration_s
            }
        })

    except Exception as e:
        return jsonify({
            "error": str(e),
            "state": drone.get_current_state()
        }), 400

@drone_blueprint.route('/start_spiral', methods=['POST'])
def start_spiral():
    drone = current_app.config['DRONE']
    data = request.get_json(silent=True)
    if data is None:
        data = {}

    try:
        if not isinstance(data, dict):
            raise ValueError("Request body must be a JSON object")

        drone.set_spiral_params(
            angle=data.get("angle", 2.0 * math.pi),
            r0=data.get("r0", 0.5),
            rF=data.get("rF", 0.5),
            duration_s=data.get("duration_s", 8.0),
            clockwise=data.get("clockwise", False),
        )
        drone.start_spiral()
        params = drone.get_spiral_params()

        return jsonify({
            "message": "Spiral command accepted",
            "state": drone.get_current_state(),
            "spiral": params,
        })
    except NotImplementedError as e:
        return jsonify({
            "error": str(e),
            "state": drone.get_current_state(),
        }), 501
    except Exception as e:
        return jsonify({
            "error": str(e),
            "state": drone.get_current_state(),
        }), 400


@drone_blueprint.route('/set_led_color', methods=['POST'])
def set_led_color():
    drone = current_app.config['DRONE']
    data = request.get_json(silent=True) or {}

    try:
        if not isinstance(data, dict) or not data:
            raise ValueError("Request body must include at least one color channel")
        if not ({"r", "g", "b", "w"} & set(data.keys())):
            raise ValueError("Request body must include at least one of r, g, b, w")

        channels = {
            "r": data.get("r", 0),
            "g": data.get("g", 0),
            "b": data.get("b", 0),
            "w": data.get("w", 0),
        }

        for name, value in channels.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"{name} must be an integer in the range 0..255")
            if isinstance(value, float) and not value.is_integer():
                raise ValueError(f"{name} must be an integer in the range 0..255")
            channels[name] = int(value)
            if not 0 <= channels[name] <= 255:
                raise ValueError(f"{name} must be in the range 0..255")

        led = drone.set_led_color(**channels)
        return jsonify({
            "message": "LED color set",
            "led_color": led,
            "state": drone.get_current_state(),
        })
    except NotImplementedError as e:
        return jsonify({
            "error": str(e),
            "state": drone.get_current_state(),
        }), 501
    except Exception as e:
        return jsonify({
            "error": str(e),
            "state": drone.get_current_state(),
        }), 400


@drone_blueprint.route('/begin_multiranger_push', methods=['POST'])
def begin_multiranger_push():
    drone = current_app.config['DRONE']
    data = request.get_json(silent=True) or {}

    try:
        min_distance = float(data.get("min_distance", 0.4))
        velocity = float(data.get("velocity", 0.2))
        loop_delay = float(data.get("loop_delay", 0.1))

        drone.set_multiranger_push_params(
            min_distance=min_distance,
            velocity=velocity,
            loop_delay=loop_delay
        )

        drone.begin_multiranger_push()

        return jsonify({
            "message": "Transitioned to",
            "state": drone.get_current_state(),
            "multiranger_push": {
                "min_distance": min_distance,
                "velocity": velocity,
                "loop_delay": loop_delay
            }
        })

    except Exception as e:
        return jsonify({
            "error": str(e),
            "state": drone.get_current_state()
        }), 400


@drone_blueprint.route('/end_multiranger_push', methods=['POST'])
def end_multiranger_push():
    drone = current_app.config['DRONE']

    try:
        drone.end_multiranger_push()

        return jsonify({
            "message": "Transitioned to",
            "state": drone.get_current_state()
        })

    except Exception as e:
        return jsonify({
            "error": str(e),
            "state": drone.get_current_state()
        }), 400

@drone_blueprint.route('/shutdown_command', methods=['POST'])
def begin_stopping():
    drone = current_app.config['DRONE']
    state = drone.get_current_state()

    if state in ("idle", "hovering"):
        drone.shutdown_command()
    elif state == "shutdown":
        drone.begin_stopping()
    else:
        return jsonify({
            "error": f"Cannot begin stopping from state {state}"
        }), 400

    return jsonify({
        "message": "Transitioned to",
        "state": drone.get_current_state()
    })


@drone_blueprint.route('/state', methods=['GET'])
def state():
    drone = current_app.config['DRONE']
    return jsonify({"state": drone.get_current_state()})


@drone_blueprint.route('/transition', methods=['GET'])
def transition():
    drone = current_app.config['DRONE']
    return jsonify({"transition": drone.get_current_transition()})


@drone_blueprint.route('/status', methods=['GET'])
def status():
    drone = current_app.config['DRONE']
    return jsonify({"state": drone.get_current_state(), "transition": drone.get_current_transition()})
