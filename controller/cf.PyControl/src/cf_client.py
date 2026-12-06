#!/usr/bin/env python3
"""
Client orchestrator for multiple cf.PyCtrl REST APIs.

This class drives one or more Crazyflie controller instances through their REST endpoints and executes predefined state-machine sequences, such as:

- `activate_idle -> begin_takeoff -> navigate-> begin_landing`

Thus, this specific "sequence executor" (execute_sequence) assumes that the corresponding cf.PyCtrl servers are already running.


Author: Tianxiong Zhang

Maintainer: Dominik Grzelak
"""
import asyncio
import ast
import json
import logging
import math
import time
from pathlib import Path
from typing import List, Dict, Any, Optional, Tuple

import requests
import websockets

# Configure logging
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger(__name__)

class CfPyCtrlApiClient:
    def __init__(self, base_url: str = "http://127.0.0.1:5000", wshost: str = "127.0.0.1", wsport: int = 8765):  #5001 5002 ...
        """Initialize the automatic state machine controller

        Args:
            base_url: Base URL of the API server
        """
        self.base_url = base_url
        self.websocket_port = wsport
        self.websocket_host = wshost
        self.current_state = None
        self.navigation_points = []
        self.latest_position = None

    def get_current_state(self) -> str:
        """Get current state"""
        try:
            response = requests.get(f"{self.base_url}/status")
            if response.status_code == 200:
                self.current_state = response.json()["state"]
                return self.current_state
            else:
                logger.error(f"Failed to get status: {response.status_code}")
                return None
        except Exception as e:
            logger.error(f"An error occurred while getting the status: {str(e)}")
            return None

    def get_websocket_port(self):
        return self.websocket_port

    def get_websocket_host(self):
        return self.websocket_host

    def activate_idle(self) -> bool:
        """Activate idle state"""
        try:
            response = requests.post(f"{self.base_url}/activate_idle")
            if response.status_code == 200:
                self.current_state = response.json()["state"]
                logger.info(f"Activated idle state, current state: {self.current_state}")
                return True

            response_text = response.text or ""

            if "activate_idle when in IDLE" in response_text or "activate_idle when in HOVERING" in response_text:
                self.current_state = "idle"
                logger.info("Drone is already in idle/hovering state; treating activate_idle as successful")
                return True

            logger.error(f"Failed to activate idle state: {response.status_code}")
            logger.error(response_text)
            return False
        except Exception as e:
            logger.error(f"An error occurred while activating the idle state: {str(e)}")
            return False

    def begin_takeoff(self) -> bool:
        """Start takeoff"""
        try:
            response = requests.post(f"{self.base_url}/begin_takeoff")
            if response.status_code == 200:
                self.current_state = response.json()["state"]
                logger.info(f"Takeoff started, current state: {self.current_state}")
                return True
            else:
                logger.error(f"Failed to start takeoff: {response.status_code}")
                return False
        except Exception as e:
            logger.error(f"An error occurred while starting takeoff: {str(e)}")
            return False

    def begin_landing(self) -> bool:
        """Start landing"""
        try:
            response = requests.post(f"{self.base_url}/begin_landing")
            if response.status_code == 200:
                self.current_state = response.json()["state"]
                logger.info(f"Landing started, current state: {self.current_state}")
                return True
            else:
                logger.error(f"Failed to start landing: {response.status_code}")
                return False
        except Exception as e:
            logger.error(f"An error occurred while starting landing: {str(e)}")
            return False

    def fly_trajectory(self, trajectory_file: Optional[str] = None, payload: Optional[Dict[str, Any]] = None) -> bool:
        """Execute a trajectory via the /fly-trajectory endpoint.

        Args:
            trajectory_file: Optional path to a JSON trajectory file.
            payload: Optional trajectory payload dictionary. If both are provided, payload wins.

        Returns:
            bool: Whether the trajectory command was accepted successfully.
        """
        try:
            if payload is None:
                if trajectory_file is None:
                    raise ValueError("trajectory_file or payload must be provided")

                trajectory_path = Path(trajectory_file)
                with trajectory_path.open("r", encoding="utf-8") as f:
                    payload = json.load(f)

            response = requests.post(
                f"{self.base_url}/fly-trajectory",
                json=payload,
                headers={"Content-Type": "application/json"}
            )

            if response.status_code == 200:
                data = response.json()
                self.current_state = data.get("state")
                sequence_len = len(payload.get("sequence", []))
                logger.info(
                    f"Trajectory command accepted ({sequence_len} elements), "
                    f"current state: {self.current_state}"
                )
                return True

            logger.error(f"Failed to execute trajectory: {response.status_code}")
            logger.error(response.text)
            return False

        except Exception as e:
            logger.error(f"An error occurred while executing trajectory: {str(e)}")
            return False

    def follow_setpoints(
            self,
            setpoints: List[List[float]] | List[Tuple[float, float, float, float]],
            *,
            takeoff_height: Optional[float] = None,
            velocity: Optional[float] = None,
    ) -> bool:
        """Follow absolute ``[x, y, z, yaw_degrees]`` setpoints via the REST API.

        The request blocks until the synchronous state-machine operation has
        processed the path. Starting from ``idle`` performs takeoff and landing;
        starting from ``hovering`` follows the path without those lifecycle steps.
        """
        try:
            if not isinstance(setpoints, (list, tuple)) or not setpoints:
                raise ValueError("setpoints must be a non-empty list")
            payload: Dict[str, Any] = {"setpoints": setpoints}
            if takeoff_height is not None:
                payload["takeoff_height"] = takeoff_height
            if velocity is not None:
                payload["velocity"] = velocity
            response = requests.post(
                f"{self.base_url}/follow-setpoints",
                json=payload,
                headers={"Content-Type": "application/json"},
            )
            if response.status_code == 200:
                data = response.json()
                self.current_state = data.get("state")
                logger.info(
                    "Setpoint path completed (%s setpoints), source_state=%s, state=%s",
                    data.get("setpoint_count", len(setpoints)),
                    data.get("source_state"), self.current_state,
                )
                return True
            logger.error("Failed to follow setpoints: %s", response.status_code)
            logger.error(response.text)
            try:
                self.current_state = response.json().get("state", self.current_state)
            except Exception:
                pass
            return False
        except Exception as exc:
            logger.error("An error occurred while following setpoints: %s", exc)
            return False

    def follow_pattern(
            self,
            pattern: str,
            *,
            parameters: Optional[Dict[str, Any]] = None,
            space: Optional[Dict[str, Any]] = None,
            space_yaml: Optional[str] = None,
            takeoff_height: Optional[float] = None,
            velocity: Optional[float] = None,
            random_seed: Optional[int] = None,
    ) -> bool:
        """Request a named pattern (triangle, hourglass, xy_polygon, octagon, etc.).

        ``space`` uses ``home`` and ``range`` mappings. ``space_yaml`` is a
        server-local YAML file path constrained by the service's configured
        trajectory space directory. If neither is provided, the server centers
        the pattern at the current estimated pose.
        """
        try:
            if not isinstance(pattern, str) or not pattern.strip():
                raise ValueError("pattern must be a non-empty string")
            if space is not None and space_yaml is not None:
                raise ValueError("Provide either space or space_yaml, not both")
            payload: Dict[str, Any] = {
                "pattern": pattern,
                "parameters": parameters or {},
            }
            if space is not None:
                payload["space"] = space
            if space_yaml is not None:
                payload["space_yaml"] = space_yaml
            if takeoff_height is not None:
                payload["takeoff_height"] = takeoff_height
            if velocity is not None:
                payload["velocity"] = velocity
            if random_seed is not None:
                payload["random_seed"] = random_seed
            response = requests.post(
                f"{self.base_url}/follow-pattern",
                json=payload,
                headers={"Content-Type": "application/json"},
            )
            if response.status_code == 200:
                data = response.json()
                self.current_state = data.get("state")
                logger.info(
                    "Pattern '%s' completed (%s setpoints), source_state=%s, state=%s",
                    data.get("pattern", pattern), data.get("setpoint_count"),
                    data.get("source_state"), self.current_state,
                )
                return True
            logger.error("Failed to follow pattern '%s': %s", pattern, response.status_code)
            logger.error(response.text)
            try:
                self.current_state = response.json().get("state", self.current_state)
            except Exception:
                pass
            return False
        except Exception as exc:
            logger.error("An error occurred while following pattern '%s': %s", pattern, exc)
            return False

    def start_rotating(
            self,
            yaw_deg: float = 90.0,
            duration_s: float = 2.0
    ) -> bool:
        """Rotate the Crazyflie yaw via the /start_rotating endpoint.

        Args:
            yaw_deg: Target yaw rotation in degrees.
            duration_s: Duration of the rotation in seconds.

        Returns:
            bool: Whether the rotation command was accepted successfully.
        """
        try:
            payload = {
                "yaw_deg": yaw_deg,
                "duration_s": duration_s
            }

            response = requests.post(
                f"{self.base_url}/start_rotating",
                json=payload
            )

            if response.status_code == 200:
                self.current_state = response.json().get("state")
                logger.info(
                    f"Yaw rotation started "
                    f"(yaw_deg={yaw_deg}, duration_s={duration_s}), "
                    f"current state: {self.current_state}"
                )
                return True

            logger.error(f"Failed to start yaw rotation: {response.status_code}")
            logger.error(response.text)
            return False

        except Exception as e:
            logger.error(f"An error occurred while starting yaw rotation: {str(e)}")
            return False

    def start_spiral(
            self,
            angle: float = 2.0 * math.pi,
            r0: float = 0.5,
            rF: float = 0.5,
            duration_s: float = 8.0,
            clockwise: bool = False
    ) -> bool:
        try:
            payload = {
                "angle": angle,
                "r0": r0,
                "rF": rF,
                "duration_s": duration_s,
                "clockwise": clockwise,
            }

            response = requests.post(
                f"{self.base_url}/start_spiral",
                json=payload
            )

            if response.status_code == 200:
                self.current_state = response.json().get("state")
                logger.info(
                    "Spiral command accepted "
                    f"(angle={angle}, r0={r0}, rF={rF}, "
                    f"duration_s={duration_s}, clockwise={clockwise}), "
                    f"current state: {self.current_state}"
                )
                return True

            logger.error(f"Failed to start spiral: {response.status_code}")
            logger.error(response.text)
            return False

        except Exception as e:
            logger.error(f"An error occurred while starting spiral: {str(e)}")
            return False

    def navigate_to(self, x: float, y: float, z: float) -> bool:
        """Navigate to specified position

        Args:
            x: x coordinate
            y: y coordinate
            z: z coordinate

        Returns:
            bool: Whether the navigation command was sent successfully
        """
        try:
            response = requests.post(f"{self.base_url}/navigate/{x}/{y}/{z}")

            if response.status_code == 200:
                self.current_state = response.json()["state"]
                logger.info(f"Navigation command sent to position ({x}, {y}, {z}), current state: {self.current_state}")
                return True
            else:
                logger.error(f"Failed to send navigation command: {response.status_code}")
                return False
        except Exception as e:
            logger.error(f"An error occurred while sending navigation command: {str(e)}")
            return False

    def add_navigation_point(self, x: float, y: float, z: float) -> bool:
        """Add a single navigation point to the queue

        Args:
            x: x coordinate
            y: y coordinate
            z: z coordinate

        Returns:
            bool: Whether the point was added successfully
        """
        try:
            self.navigation_points.append({"x": x, "y": y, "z": z})
            return True
        except Exception as e:
            logger.error(f"Failed to add navigation point: {str(e)}")
            return False

    def add_navigation_points(self, points: List[Dict[str, float]]) -> bool:
        """Add multiple navigation points at once

        Args:
            points: List of dictionaries containing x, y, z coordinates

        Returns:
            bool: Whether all points were added successfully
        """
        try:
            time.sleep(0.5)  # 1 -> 0.5

            for point in points:
                x, y, z = point['x'], point['y'], point['z']

                response = requests.post(
                    f"{self.base_url}/navigate/append/{x}/{y}/{z}"
                )

                if response.status_code != 200:
                    logger.error(f"Failed to add navigation point: {point}")
                    return False
                logger.info(f"Added navigation point: ({x}, {y}, {z})")
                time.sleep(0.2)
            return True
        except Exception as e:
            logger.error(f"An error occurred while adding navigation points: {str(e)}")
            return False

    def wait_for_state(self, target_state: str, timeout: float = 10.0) -> bool:
        """Wait for state machine to transition to specified state

        Args:
            target_state: Target state
            timeout: Timeout in seconds

        Returns:
            bool: Whether the target state was reached
        """
        start_time = time.time()
        while time.time() - start_time < timeout:
            current_state = self.get_current_state()
            if current_state == target_state:
                logger.info(f"Target state reached: {target_state}")
                return True
            time.sleep(0.1)
        logger.error(f"Waiting for state {target_state} timed out (current_state={self.get_current_state()})")
        return False

    def execute_sequence(self, sequence: List[Dict[str, Any]], batch_navigation: bool = False) -> bool:
        """Execute state machine transition sequence

        Args:
            sequence: Transition sequence, each element is a dictionary containing:
                - action: Action to execute (activate_idle/begin_takeoff/begin_landing/navigate/
                  start_rotating/start_spiral/fly_trajectory/follow_setpoints/follow_pattern)
                - wait_state: State to wait for
                - timeout: Wait timeout (optional)
                - wait_time: Optional additional wait time in this state
                - x/y/z: Navigation target coordinates (only for navigate action)
                - trajectory_file or payload: Trajectory input (only for fly_trajectory action)
                - yaw_deg/duration_s: Rotation parameters (only for start_rotating)
                - angle/r0/rF/duration_s/clockwise: Spiral parameters (only for start_spiral)
                - setpoints/takeoff_height/velocity: Waypoint path parameters (follow_setpoints)
                - pattern/parameters/space/space_yaml: Pattern parameters (follow_pattern)
            batch_navigation: If True, send all navigation points at once. If False, send one point at a time.

        Returns:
            bool: Whether the sequence executed successfully
        """
        self.navigation_points = []
        for step in sequence:
            if step["action"] == "navigate":
                self.add_navigation_point(step["x"], step["y"], step["z"])

        nav_index = 0
        i = 0
        while i < len(sequence):
            step = sequence[i]
            action = step["action"]
            wait_state = step["wait_state"]
            timeout = step.get("timeout", 10.0)

            if action == "activate_idle":
                success = self.activate_idle()
                if not success or not self.wait_for_state(wait_state, timeout):
                    return False
            elif action == "begin_takeoff":
                success = self.begin_takeoff()
                if not success or not self.wait_for_state(wait_state, timeout):
                    return False
            elif action == "begin_landing":
                success = self.begin_landing()
                if not success or not self.wait_for_state(wait_state, timeout):
                    return False
            elif action == "start_rotating":
                success = self.start_rotating(
                    yaw_deg=step.get("yaw_deg", 90.0),
                    duration_s=step.get("duration_s", 2.0)
                )
                if not success or not self.wait_for_state(wait_state, timeout):
                    return False
            elif action == "start_spiral":
                success = self.start_spiral(
                    angle=step.get("angle", 2.0 * math.pi),
                    r0=step.get("r0", 0.5),
                    rF=step.get("rF", 0.5),
                    duration_s=step.get("duration_s", 8.0),
                    clockwise=step.get("clockwise", False),
                )
                if not success or not self.wait_for_state(wait_state, timeout):
                    return False
            elif action == "fly_trajectory":
                success = self.fly_trajectory(
                    trajectory_file=step.get("trajectory_file"),
                    payload=step.get("payload")
                )
                if not success or not self.wait_for_state(wait_state, timeout):
                    return False
            elif action == "follow_setpoints":
                success = self.follow_setpoints(
                    setpoints=step.get("setpoints"),
                    takeoff_height=step.get("takeoff_height"),
                    velocity=step.get("velocity"),
                )
                if not success or not self.wait_for_state(wait_state, timeout):
                    return False
            elif action == "follow_pattern":
                success = self.follow_pattern(
                    pattern=step.get("pattern", ""),
                    parameters=step.get("parameters"),
                    space=step.get("space"),
                    space_yaml=step.get("space_yaml"),
                    takeoff_height=step.get("takeoff_height"),
                    velocity=step.get("velocity"),
                    random_seed=step.get("random_seed"),
                )
                if not success or not self.wait_for_state(wait_state, timeout):
                    return False
            elif action == "navigate":
                if batch_navigation:
                    if nav_index == 0:
                        if len(self.navigation_points) > 1:
                            points_to_add = self.navigation_points[:-1]
                            if not self.add_navigation_points(points_to_add):
                                logger.error("Failed to add navigation points")
                                return False
                        if len(self.navigation_points) > 0:
                            last_point = self.navigation_points[-1]
                            success = self.navigate_to(last_point["x"], last_point["y"], last_point["z"])
                            if not success:
                                return False
                        if not self.wait_for_state("hovering", timeout):
                            logger.error("Failed to reach hovering state after batch navigation")
                            return False
                        last_navigate_index = max(idx for idx, s in enumerate(sequence) if s["action"] == "navigate")
                        i = last_navigate_index + 1
                        nav_index += 1
                        continue
                    else:
                        i += 1
                        nav_index += 1
                        continue
                else:
                    if nav_index < len(self.navigation_points):
                        point = self.navigation_points[nav_index]
                        logger.info(f"Sending navigation point {nav_index+1}/{len(self.navigation_points)}: ({point['x']}, {point['y']}, {point['z']})")
                        current_state = self.get_current_state()
                        logger.info(f"Current state before navigation: {current_state}")
                        success = self.navigate_to(point["x"], point["y"], point["z"])
                        if not success:
                            return False
                        if not self.wait_for_state("hovering", timeout):
                            logger.error("Failed to reach hovering state after navigation")
                            return False
                        if "wait_time" in step:
                            logger.info(f"Waiting for additional {step['wait_time']} seconds")
                            time.sleep(step["wait_time"])
                            logger.info(f"Additional wait time completed")
                        nav_index += 1
                    else:
                        logger.error(f"Invalid navigation index: {nav_index}")
                        return False
            else:
                logger.error(f"Unknown action: {action}")
                return False
            if "wait_time" in step and action != "navigate":
                logger.info(f"Waiting for additional {step['wait_time']} seconds")
                time.sleep(step["wait_time"])
                logger.info(f"Additional wait time completed")
            i += 1
        return True

    def begin_multiranger_push(
            self,
            min_distance: float = 0.4,
            velocity: float = 0.2,
            loop_delay: float = 0.1
    ) -> bool:
        try:
            payload = {
                "min_distance": min_distance,
                "velocity": velocity,
                "loop_delay": loop_delay
            }

            response = requests.post(
                f"{self.base_url}/begin_multiranger_push",
                json=payload
            )

            if response.status_code == 200:
                self.current_state = response.json().get("state")
                logger.info(
                    f"Multiranger push started, current state: {self.current_state}"
                )
                return True

            logger.error(f"Failed to start multiranger push: {response.status_code}")
            logger.error(response.text)
            return False

        except Exception as e:
            logger.error(f"An error occurred while starting multiranger push: {str(e)}")
            return False


    def end_multiranger_push(self) -> bool:
        try:
            response = requests.post(f"{self.base_url}/end_multiranger_push")

            if response.status_code == 200:
                self.current_state = response.json().get("state")
                logger.info(
                    f"Multiranger push ended, current state: {self.current_state}"
                )
                return True

            logger.error(f"Failed to end multiranger push: {response.status_code}")
            logger.error(response.text)
            return False

        except Exception as e:
            logger.error(f"An error occurred while ending multiranger push: {str(e)}")
            return False

    def read_position_websocket(
            self,
            timeout: float = 5.0
    ) -> Optional[Tuple[float, float, float]]:
        return asyncio.run(
            self.read_position_websocket_async(timeout=timeout)
        )

    async def read_position_websocket_async(
            self,
            timeout: float = 5.0
    ) -> Optional[Tuple[float, float, float]]:
        """
        Read one Crazyflie position sample from the cf.PyCtrl WebSocket.

        Expected message format:
            {
                "message": "crazyflie_position",
                "value": "[x, y, z]"
            }

        Returns:
            (x, y, z) if a position sample was received, otherwise None.
        """
        ws_url = f"ws://{self.websocket_host}:{self.websocket_port}"

        try:
            async with websockets.connect(ws_url) as websocket:
                while True:
                    raw_msg = await asyncio.wait_for(websocket.recv(), timeout=timeout)

                    try:
                        msg = json.loads(raw_msg)
                    except json.JSONDecodeError:
                        logger.warning(f"Invalid websocket JSON: {raw_msg}")
                        continue

                    if msg.get("message") != "crazyflie_position":
                        continue

                    raw_value = msg.get("value")
                    if raw_value is None:
                        continue

                    try:
                        values = ast.literal_eval(raw_value)
                    except Exception:
                        logger.warning(f"Invalid position payload: {raw_value}")
                        continue

                    if not isinstance(values, list) or len(values) != 3:
                        logger.warning(f"Invalid position vector: {values}")
                        continue

                    position = (
                        float(values[0]),
                        float(values[1]),
                        float(values[2])
                    )

                    self.latest_position = position

                    logger.info(
                        f"WebSocket position received: "
                        f"x={position[0]:.3f}, y={position[1]:.3f}, z={position[2]:.3f}"
                    )

                    return position

        except Exception as e:
            logger.error(f"Failed to read websocket position from {ws_url}: {e}")
            return None
