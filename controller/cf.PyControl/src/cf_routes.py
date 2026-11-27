import math

from flask import Blueprint, jsonify, request, current_app
from statemachine import exceptions
from werkzeug.routing import BaseConverter, ValidationError

from cf_positioning import Point3D

# Define a blueprint
drone_blueprint = Blueprint('drone', __name__)
DEBUG = False


@drone_blueprint.errorhandler(exceptions.TransitionNotAllowed)
def handle_transition_not_allowed_error(error):
    return jsonify({"error": str(error)}), 400


# Print available URLs when the Flask server starts
@drone_blueprint.route('/routes', methods=['GET'])
def routes():
    urls = []
    for rule in current_app.url_map.iter_rules():
        if DEBUG:
            print(f"http://{request.host}{rule}")
        urls.append(f"http://{request.host}{rule}")
    return jsonify({"routes": urls})


# Define REST endpoints for each transition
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
