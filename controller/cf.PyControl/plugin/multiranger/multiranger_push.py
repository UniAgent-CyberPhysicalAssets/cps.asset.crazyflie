#!/usr/bin/env python3
"""
Multiranger push demo with simple occupancy-grid web dashboard.

Dashboard:
- Runs on --dashboard-port, default 9876
- White grid
- Black pixels = observed obstacles from Multiranger
- Blue pixel = drone origin at center
- Ctrl + mouse wheel zooms the grid
- Pixel scale configurable in browser, e.g. 0.01 m = 1 cm per pixel
"""
import argparse
import logging
import sys
import threading
import time
from pathlib import Path

from flask import Flask, jsonify, request

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.positioning.motion_commander import MotionCommander
from cflib.utils.multiranger import Multiranger

SCRIPT_DIR = Path(__file__).resolve().parent
DASHBOARD_FILE = "index.html"
DEFAULT_URI = "radio://0/80/2M"

logging.basicConfig(level=logging.ERROR)
logging.getLogger("werkzeug").setLevel(logging.ERROR)

# Shared dashboard state
grid_lock = threading.Lock()
obstacle_cells = {}  # (x, y) -> last_seen_timestamp
latest_ranges = {
    "front": None,
    "back": None,
    "left": None,
    "right": None,
    "up": None,
}
latest_position = {
    "x": 0.0,
    "y": 0.0,
    "z": 0.0,
}
latest_pixel_scale_m = 0.01


def parse_args():
    parser = argparse.ArgumentParser(
        description="Multiranger push demo with configurable velocity and web dashboard."
    )

    parser.add_argument(
        "uri",
        nargs="?",
        default=DEFAULT_URI,
        help=f"Crazyflie URI. Default: {DEFAULT_URI}"
    )

    parser.add_argument(
        "--velocity",
        "-v",
        type=float,
        default=0.5,
        help="Push avoidance velocity in m/s. Default: 0.5"
    )

    parser.add_argument(
        "--min-distance",
        type=float,
        default=0.2,
        help="Obstacle threshold distance in meters. Default: 0.2"
    )

    parser.add_argument(
        "--takeoff-height",
        type=float,
        default=0.3,
        help="Takeoff height in meters. Default: 0.3"
    )

    parser.add_argument(
        "--takeoff-velocity",
        type=float,
        default=0.2,
        help="Takeoff velocity in m/s. Default: 0.2"
    )

    parser.add_argument(
        "--loop-delay",
        type=float,
        default=0.1,
        help="Main loop delay in seconds. Default: 0.1"
    )

    parser.add_argument(
        "--dashboard-host",
        default="0.0.0.0",
        help="Dashboard host. Default: 0.0.0.0"
    )

    parser.add_argument(
        "--dashboard-port",
        type=int,
        default=9876,
        help="Dashboard port. Default: 9876"
    )

    parser.add_argument(
        "--pixel-scale",
        type=float,
        default=0.01,
        help="Meters per dashboard pixel/cell. Default: 0.01 = 1 cm"
    )

    return parser.parse_args()

def position_log_callback(timestamp, data, logconf):
    global latest_position

    with grid_lock:
        latest_position = {
            "x": float(data["stateEstimate.x"]),
            "y": float(data["stateEstimate.y"]),
            "z": float(data["stateEstimate.z"]),
        }


def start_position_logging(scf):
    logconf = LogConfig(name="Position", period_in_ms=100)
    logconf.add_variable("stateEstimate.x")
    logconf.add_variable("stateEstimate.y")
    logconf.add_variable("stateEstimate.z")

    scf.cf.log.add_config(logconf)
    logconf.data_received_cb.add_callback(position_log_callback)
    logconf.start()

    return logconf

def is_close(range_value, min_distance: float) -> bool:
    if range_value is None:
        return False
    return range_value < min_distance


def fmt_range(value):
    return "None" if value is None else f"{value:.3f} m"


def print_if_close(name, value, min_distance: float) -> bool:
    if is_close(value, min_distance):
        print(f"\tTOO CLOSE: {name}={fmt_range(value)}")
        return True
    return False


def print_ranges(multi_ranger):
    print(
        f"front={fmt_range(multi_ranger.front)} | "
        f"back={fmt_range(multi_ranger.back)} | "
        f"left={fmt_range(multi_ranger.left)} | "
        f"right={fmt_range(multi_ranger.right)} | "
        f"up={fmt_range(multi_ranger.up)}"
    )

def prune_obstacle_cells(max_age_s: float = 30.0):
    now = time.time()
    expired = [
        cell for cell, last_seen in obstacle_cells.items()
        if now - last_seen > max_age_s
    ]

    for cell in expired:
        del obstacle_cells[cell]

def range_to_cell(direction: str, distance_m: float, pixel_scale_m: float, drone_x: float, drone_y: float):
    """
    Grid world coordinates:
    +x = front
    -x = back
    +y = left
    -y = right

    Cell coordinates are world meters / pixel_scale_m.
    """
    if distance_m is None or distance_m <= 0:
        return None

    obstacle_x = drone_x
    obstacle_y = drone_y

    if direction == "front":
        obstacle_x += distance_m
    elif direction == "back":
        obstacle_x -= distance_m
    elif direction == "left":
        obstacle_y += distance_m
    elif direction == "right":
        obstacle_y -= distance_m
    else:
        return None

    return (
        int(round(obstacle_x / pixel_scale_m)),
        int(round(obstacle_y / pixel_scale_m))
    )


def update_dashboard_from_ranges(multi_ranger):
    global latest_ranges

    ranges = {
        "front": multi_ranger.front,
        "back": multi_ranger.back,
        "left": multi_ranger.left,
        "right": multi_ranger.right,
        "up": multi_ranger.up,
    }

    with grid_lock:
        latest_ranges = ranges
        pixel_scale_m = latest_pixel_scale_m
        drone_x = latest_position["x"]
        drone_y = latest_position["y"]

        for direction in ("front", "back", "left", "right"):
            cell = range_to_cell(
                direction,
                ranges[direction],
                pixel_scale_m,
                drone_x,
                drone_y
            )

            if cell is not None:
                obstacle_cells[cell] = time.time()


def create_dashboard_app():
    app = Flask(
        __name__,
        static_folder=str(SCRIPT_DIR),
        static_url_path=""
    )

    @app.route("/")
    def index():
        return app.send_static_file(DASHBOARD_FILE)

    @app.route("/api/grid", methods=["GET"])
    def api_grid():
        with grid_lock:
            prune_obstacle_cells(max_age_s=30.0)
            return jsonify({
                "obstacles": [
                    {"x": x, "y": y, "last_seen": last_seen}
                    for (x, y), last_seen in obstacle_cells.items()
                ],
                "ranges": latest_ranges,
                "position": latest_position,
                "drone": {
                    "x": int(round(latest_position["x"] / latest_pixel_scale_m)),
                    "y": int(round(latest_position["y"] / latest_pixel_scale_m)),
                    "z": latest_position["z"],
                },
                "pixel_scale_m": latest_pixel_scale_m,
            })

    @app.route("/api/config", methods=["POST"])
    def api_config():
        global latest_pixel_scale_m

        data = request.get_json(silent=True) or {}
        pixel_scale_m = float(data.get("pixel_scale_m", latest_pixel_scale_m))

        if pixel_scale_m <= 0:
            return jsonify({"error": "pixel_scale_m must be > 0"}), 400

        with grid_lock:
            latest_pixel_scale_m = pixel_scale_m
            obstacle_cells.clear()

        return jsonify({"pixel_scale_m": latest_pixel_scale_m})

    @app.route("/api/clear", methods=["POST"])
    def api_clear():
        with grid_lock:
            prune_obstacle_cells(max_age_s=30.0)
            obstacle_cells.clear()

        return jsonify({"status": "cleared"})

    return app


def start_dashboard(host: str, port: int):
    app = create_dashboard_app()
    thread = threading.Thread(
        target=lambda: app.run(host=host, port=port, debug=False, use_reloader=False),
        daemon=True
    )
    thread.start()
    print(f"Dashboard running at http://127.0.0.1:{port}")



if __name__ == "__main__":
    args = parse_args()
    latest_pixel_scale_m = args.pixel_scale

    start_dashboard(args.dashboard_host, args.dashboard_port)

    print(f"Using URI: {args.uri}")
    print(f"Using avoidance velocity: {args.velocity:.3f} m/s")
    print(f"Using min distance: {args.min_distance:.3f} m")
    print(f"Using takeoff height: {args.takeoff_height:.3f} m")
    print(f"Using takeoff velocity: {args.takeoff_velocity:.3f} m/s")
    print(f"Using dashboard pixel scale: {args.pixel_scale:.4f} m/cell")

    cflib.crtp.init_drivers(enable_debug_driver=False)

    cf = Crazyflie(rw_cache="./cache")

    try:
        with SyncCrazyflie(args.uri, cf=cf) as scf:
            scf.cf.platform.send_arming_request(True)
            time.sleep(1.0)

            position_logconf = start_position_logging(scf)

            print(
                f"Taking off to {args.takeoff_height:.3f} m "
                f"with {args.takeoff_velocity:.3f} m/s ..."
            )

            motion_commander = MotionCommander(
                scf,
                default_height=args.takeoff_height
            )

            motion_commander.take_off(
                height=args.takeoff_height,
                velocity=args.takeoff_velocity
            )

            time.sleep(1.0)

            try:
                with Multiranger(scf) as multi_ranger:
                    keep_flying = True

                    while keep_flying:
                        velocity_x = 0.0
                        velocity_y = 0.0

                        print_ranges(multi_ranger)
                        update_dashboard_from_ranges(multi_ranger)

                        if print_if_close("front", multi_ranger.front, args.min_distance):
                            velocity_x -= args.velocity

                        if print_if_close("back", multi_ranger.back, args.min_distance):
                            velocity_x += args.velocity

                        if print_if_close("left", multi_ranger.left, args.min_distance):
                            velocity_y -= args.velocity

                        if print_if_close("right", multi_ranger.right, args.min_distance):
                            velocity_y += args.velocity

                        if print_if_close("up", multi_ranger.up, args.min_distance):
                            keep_flying = False

                        motion_commander.start_linear_motion(
                            velocity_x,
                            velocity_y,
                            0
                        )

                        time.sleep(args.loop_delay)

            finally:
                print("Landing ...")
                motion_commander.land()
    except KeyboardInterrupt:
        print("Interrupted by user.")
        sys.exit(0)