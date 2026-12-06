#!/usr/bin/env python3
"""
Example:
./cfpyctrl.sh --uri radio://0/80/2M/E7E7E7E7E1  --ps "LPS" --port 5000 --wsendpoint --wsport 8765
./cfpyctrl.sh --uri radio://1/80/2M/E7E7E7E7E5 --ps "LPS|bcFlow2" --port 5001 --wsendpoint --wsport 8766

Assumed coordinate convention:
    +X = forward
    +Y = right
    -Y = left
"""

from __future__ import annotations

import argparse
import logging
import math
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Iterable, Optional, Tuple

PROJECT_ROOT = Path(__file__).resolve().parents[1]
CLIENT_SRC = PROJECT_ROOT / "src"

if str(CLIENT_SRC) not in sys.path:
    sys.path.insert(0, str(CLIENT_SRC))

from cf_client import CfPyCtrlApiClient

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s - %(levelname)s - %(message)s",
)
logger = logging.getLogger(__name__)

# ---- Flight configuration -------------------------------------------------
DRONE1_BASE_URL = "http://127.0.0.1:5000"
DRONE2_BASE_URL = "http://127.0.0.1:5001"
WEBSOCKET_HOST = "127.0.0.1"
DRONE1_WEBSOCKET_PORT = 8765
DRONE2_WEBSOCKET_PORT = 8766

FORWARD_STEP_M = 0.5
LATERAL_STEP_M = 0.3
FLIGHT_ALTITUDE_M = 0.50

OPENING_SEQUENCE_MODE = "coordinated"
VALID_OPENING_SEQUENCE_MODES = {"sequential", "coordinated"}

STATE_TIMEOUT_S = 15.0
NAVIGATION_TIMEOUT_S = 40.0
POSITION_TIMEOUT_S = 5.0
LANDING_TIMEOUT_S = 20.0
POLL_INTERVAL_S = 0.2

# Physical operation states that confirm the drone is on the ground.
GROUND_STATES = {"idle", "landed"}
AIRBORNE_STATES = {"hovering", "flying", "flying_trajectory", "multiranger_push"}

Position = Tuple[float, float, float]
FlightOperation = Callable[[], None]


@dataclass(frozen=True)
class DroneSpec:
    name: str
    base_url: str
    websocket_port: int
    lateral_direction: str  # "left" for Drone 1, "right" for Drone 2
    position_offset_x_m: float = 0.0
    position_offset_y_m: float = 0.0
    position_offset_z_m: float = 0.0

    def __post_init__(self) -> None:
        if self.lateral_direction not in {"left", "right"}:
            raise ValueError(
                f"{self.name}: lateral_direction must be 'left' or 'right', "
                f"got {self.lateral_direction!r}"
            )
        for field_name in (
                "position_offset_x_m",
                "position_offset_y_m",
                "position_offset_z_m",
        ):
            value = getattr(self, field_name)
            try:
                numeric_value = float(value)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"{self.name}: {field_name} must be numeric") from exc
            if not math.isfinite(numeric_value):
                raise ValueError(f"{self.name}: {field_name} must be finite")
            object.__setattr__(self, field_name, numeric_value)

    @property
    def position_offset(self) -> Position:
        return (
            self.position_offset_x_m,
            self.position_offset_y_m,
            self.position_offset_z_m,
        )


def make_client(spec: DroneSpec) -> CfPyCtrlApiClient:
    return CfPyCtrlApiClient(
        base_url=spec.base_url,
        wshost=WEBSOCKET_HOST,
        wsport=spec.websocket_port,
    )


def wait_for_any_state(
        client: CfPyCtrlApiClient,
        target_states: Iterable[str],
        timeout_s: float,
        context: str,
) -> str:
    """Poll the API until one of target_states is reached or timeout expires."""
    accepted = set(target_states)
    deadline = time.monotonic() + timeout_s
    last_state: Optional[str] = None

    while time.monotonic() < deadline:
        last_state = client.get_current_state()
        if last_state in accepted:
            logger.info("%s: reached state '%s'", context, last_state)
            return last_state
        time.sleep(POLL_INTERVAL_S)

    raise RuntimeError(
        f"{context}: timed out after {timeout_s:.1f}s; "
        f"expected one of {sorted(accepted)}, last state={last_state!r}"
    )


def require_success(success: bool, operation: str) -> None:
    if not success:
        raise RuntimeError(f"API operation failed: {operation}")


def read_start_position(client: CfPyCtrlApiClient, spec: DroneSpec) -> Position:
    position = client.read_position_websocket(timeout=POSITION_TIMEOUT_S)
    if position is None:
        raise RuntimeError(
            f"{spec.name}: could not read an initial position from WebSocket. "
            "Check the WebSocket endpoint/port before flying."
        )

    x, y, z = (float(value) for value in position)
    if not all(math.isfinite(value) for value in (x, y, z)):
        raise RuntimeError(f"{spec.name}: WebSocket returned a non-finite position: {position!r}")

    logger.info(
        "%s initial absolute position: x=%.3f, y=%.3f, z=%.3f",
        spec.name, x, y, z,
    )
    logger.info(
        "%s configured target correction: dx=%.3f, dy=%.3f, dz=%.3f m",
        spec.name,
        spec.position_offset_x_m,
        spec.position_offset_y_m,
        spec.position_offset_z_m,
    )
    return x, y, z


def apply_position_offset(spec: DroneSpec, target: Position) -> Position:
    """Add the drone-specific signed XYZ correction to an absolute target."""
    x, y, z = (float(value) for value in target)
    if not all(math.isfinite(value) for value in (x, y, z)):
        raise ValueError(f"{spec.name}: target coordinates must be finite: {target!r}")

    offset_x, offset_y, offset_z = spec.position_offset
    return x + offset_x, y + offset_y, z + offset_z


def goto_absolute(
        client: CfPyCtrlApiClient,
        spec: DroneSpec,
        target: Position,
) -> None:
    """Apply the offset and call the existing absolute /navigate API.

    All absolute navigation commands pass through this function so the
    correction is applied exactly once per goto target.
    """
    command_target = apply_position_offset(spec, target)
    x, y, z = command_target
    logger.info(
        "%s goto: logical=(%.3f, %.3f, %.3f), offset=(%.3f, %.3f, %.3f), "
        "command=(%.3f, %.3f, %.3f) m",
        spec.name,
        target[0], target[1], target[2],
        spec.position_offset_x_m,
        spec.position_offset_y_m,
        spec.position_offset_z_m,
        x, y, z,
    )

    require_success(
        client.navigate_to(x, y, z),
        f"{spec.name} navigate_to({x:.3f}, {y:.3f}, {z:.3f})",
    )
    wait_for_any_state(
        client,
        {"hovering"},
        NAVIGATION_TIMEOUT_S,
        f"{spec.name} navigation completion",
    )


def prepare_drone(client: CfPyCtrlApiClient, spec: DroneSpec) -> Position:
    """Confirm the drone is on the ground and record its starting coordinates."""
    state = client.get_current_state()

    # The REST service can report "active" before the operational state machine
    # is initialized. Activate it before applying the ground-state guard.
    if state == "active":
        logger.info("%s: API reports 'active'; calling activate_idle()", spec.name)
        require_success(client.activate_idle(), f"{spec.name} activate_idle")
        wait_for_any_state(client, {"idle"}, STATE_TIMEOUT_S, f"{spec.name} confirm idle")
    elif state == "idle":
        logger.info("%s: already idle; confirming activate_idle()", spec.name)
        require_success(client.activate_idle(), f"{spec.name} activate_idle")
        wait_for_any_state(client, {"idle"}, STATE_TIMEOUT_S, f"{spec.name} confirm idle")
    elif state == "landed":
        logger.info("%s: already landed; proceeding from confirmed ground state", spec.name)
    else:
        raise RuntimeError(
            f"{spec.name}: API reports state {state!r}; expected 'active', 'idle', "
            "or 'landed' before takeoff. No flight command was sent. "
            "If the drone is airborne, land it and retry."
        )

    return read_start_position(client, spec)


def takeoff(client: CfPyCtrlApiClient, spec: DroneSpec) -> None:
    logger.info("%s: takeoff requested", spec.name)
    require_success(client.begin_takeoff(), f"{spec.name} begin_takeoff")
    wait_for_any_state(client, {"hovering"}, STATE_TIMEOUT_S, f"{spec.name} takeoff")


def land(client: CfPyCtrlApiClient, spec: DroneSpec) -> None:
    logger.info("%s: landing requested", spec.name)
    require_success(client.begin_landing(), f"{spec.name} begin_landing")
    wait_for_any_state(client, GROUND_STATES, LANDING_TIMEOUT_S, f"{spec.name} landing")
    logger.info("%s: landing confirmed", spec.name)


def run_parallel_phase(
        phase_name: str,
        operations: Iterable[Tuple[str, FlightOperation]],
) -> None:
    """Start phase operations concurrently and wait for all to finish.

    Waiting for every future creates a phase barrier. If one operation fails,
    all other submitted operations are still joined before the failure escapes.
    """
    operation_list = list(operations)
    if not operation_list:
        return

    logger.info(
        "========== Phase '%s' starting: %s ==========" ,
        phase_name,
        ", ".join(name for name, _ in operation_list),
    )
    failures = []
    with ThreadPoolExecutor(max_workers=len(operation_list)) as executor:
        future_to_name = {
            executor.submit(operation): operation_name
            for operation_name, operation in operation_list
        }
        for future in as_completed(future_to_name):
            operation_name = future_to_name[future]
            try:
                future.result()
            except Exception as exc:
                failures.append((operation_name, exc))
                logger.exception("Phase '%s': operation for %s failed", phase_name, operation_name)

    if failures:
        summary = "; ".join(f"{name}: {error}" for name, error in failures)
        raise RuntimeError(f"Phase '{phase_name}' failed: {summary}") from failures[0][1]

    logger.info("========== Phase '%s' completed ==========" , phase_name)


def land_best_effort(client: CfPyCtrlApiClient, spec: DroneSpec) -> None:
    """Attempt a recovery landing if the API reports that the drone is airborne."""
    try:
        state = client.get_current_state()
    except Exception:
        logger.exception("%s: could not read state for recovery landing", spec.name)
        return

    if state not in AIRBORNE_STATES:
        logger.warning("%s: skipping recovery landing; current state is %r", spec.name, state)
        return

    logger.warning("%s: attempting recovery landing", spec.name)
    try:
        if client.begin_landing():
            wait_for_any_state(
                client,
                GROUND_STATES,
                LANDING_TIMEOUT_S,
                f"{spec.name} recovery landing",
            )
        else:
            logger.error("%s: recovery landing command failed", spec.name)
    except Exception:
        logger.exception("%s: recovery landing did not complete successfully", spec.name)


def recover_all_drones(
        specs: Tuple[DroneSpec, ...],
        clients: dict[str, CfPyCtrlApiClient],
) -> None:
    """Attempt recovery landings concurrently so both drones are handled promptly."""
    run_parallel_phase(
        "best-effort recovery landing",
        [
            (spec.name, lambda spec=spec: land_best_effort(clients[spec.name], spec))
            for spec in specs
        ],
    )


def calculate_flight_targets(spec: DroneSpec, start_position: Position) -> Tuple[Position, Position]:
    """Return the absolute forward and lateral targets for one drone."""
    start_x, start_y, _ = start_position
    forward_target = (
        start_x + FORWARD_STEP_M,
        start_y,
        FLIGHT_ALTITUDE_M,
    )
    lateral_delta = -LATERAL_STEP_M if spec.lateral_direction == "left" else LATERAL_STEP_M
    lateral_target = (
        start_x + FORWARD_STEP_M,
        start_y + lateral_delta,
        FLIGHT_ALTITUDE_M,
    )
    return forward_target, lateral_target


def run_sequential_opening_sequence(
        drone1: DroneSpec,
        drone2: DroneSpec,
        clients: dict[str, CfPyCtrlApiClient],
        start_positions: dict[str, Position],
) -> None:
    """Complete Drone 1's takeoff, forward, lateral, and landing actions first;
    then perform the same full flight for Drone 2.
    """
    logger.info("Starting SEQUENTIAL opening sequence: Drone 1, then Drone 2")
    logger.info("Coordinate convention: +X forward, +Y right, -Y left")

    for spec in (drone1, drone2):
        client = clients[spec.name]
        forward_target, lateral_target = calculate_flight_targets(
            spec, start_positions[spec.name]
        )
        logger.info("========== %s: sequential flight starting ==========", spec.name)
        takeoff(client, spec)
        goto_absolute(client, spec, forward_target)
        goto_absolute(client, spec, lateral_target)
        land(client, spec)
        logger.info("========== %s: sequential flight completed ==========", spec.name)


def run_coordinated_opening_sequence(
        drone1: DroneSpec,
        drone2: DroneSpec,
        clients: dict[str, CfPyCtrlApiClient],
        start_positions: dict[str, Position],
) -> None:
    """Execute the coordinated choreography with synchronization barriers."""
    d1_forward_target, d1_lateral_target = calculate_flight_targets(
        drone1, start_positions[drone1.name]
    )
    d2_forward_target, d2_lateral_target = calculate_flight_targets(
        drone2, start_positions[drone2.name]
    )

    logger.info("Starting COORDINATED opening sequence")
    logger.info("Coordinate convention: +X forward, +Y right, -Y left")
    logger.info(
        "Configured steps: forward=%.3f m, lateral=%.3f m, altitude=%.3f m",
        FORWARD_STEP_M,
        LATERAL_STEP_M,
        FLIGHT_ALTITUDE_M,
    )

    # First, Drone 1 takes off by itself.
    takeoff(clients[drone1.name], drone1)

    # Phase 1: Drone 1 advances while Drone 2 takes off.
    run_parallel_phase(
        "Drone 1 forward + Drone 2 takeoff",
        [
            (
                drone1.name,
                lambda: goto_absolute(clients[drone1.name], drone1, d1_forward_target),
            ),
            (
                drone2.name,
                lambda: takeoff(clients[drone2.name], drone2),
            ),
        ],
    )

    # Phase 2: Drone 1 moves laterally while Drone 2 moves forward.
    run_parallel_phase(
        "Drone 1 lateral + Drone 2 forward",
        [
            (
                drone1.name,
                lambda: goto_absolute(clients[drone1.name], drone1, d1_lateral_target),
            ),
            (
                drone2.name,
                lambda: goto_absolute(clients[drone2.name], drone2, d2_forward_target),
            ),
        ],
    )

    # Phase 3: only Drone 2 moves laterally; Drone 1 holds position.
    goto_absolute(clients[drone2.name], drone2, d2_lateral_target)

    # Phase 4: both drones land concurrently and the barrier confirms both
    # have reached a ground state before the script exits successfully.
    run_parallel_phase(
        "parallel landing",
        [
            (drone1.name, lambda: land(clients[drone1.name], drone1)),
            (drone2.name, lambda: land(clients[drone2.name], drone2)),
        ],
    )


def run_opening_sequence(
        drone1: DroneSpec,
        drone2: DroneSpec,
        clients: dict[str, CfPyCtrlApiClient],
        start_positions: dict[str, Position],
        mode: Optional[str] = None,
) -> None:
    """Run the configured opening sequence strategy.

    Args:
        mode: "sequential" completes Drone 1's entire flight before Drone 2;
            "coordinated" uses the parallel choreography and phase barriers.
    """
    selected_mode = OPENING_SEQUENCE_MODE if mode is None else mode
    normalized_mode = selected_mode.strip().lower() if isinstance(selected_mode, str) else ""
    if normalized_mode not in VALID_OPENING_SEQUENCE_MODES:
        raise ValueError(
            f"Unsupported opening sequence mode {selected_mode!r}; "
            f"choose one of {sorted(VALID_OPENING_SEQUENCE_MODES)}"
        )

    logger.info("Opening sequence mode: %s", normalized_mode)
    if normalized_mode == "sequential":
        run_sequential_opening_sequence(drone1, drone2, clients, start_positions)
    else:
        run_coordinated_opening_sequence(drone1, drone2, clients, start_positions)

def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Run a two-drone opening sequence.")
    parser.add_argument(
        "--mode",
        choices=sorted(VALID_OPENING_SEQUENCE_MODES),
        default=OPENING_SEQUENCE_MODE,
        help=(
            "Execution strategy: 'sequential' completes Drone 1 before Drone 2; "
            "'coordinated' runs the parallel choreography (default: %(default)s)."
        ),
    )
    args = parser.parse_args(argv)

    specs = (
        DroneSpec(
            name="Drone 1",
            base_url=DRONE1_BASE_URL,
            websocket_port=DRONE1_WEBSOCKET_PORT,
            lateral_direction="left",
            # Corrections in metres
            position_offset_x_m=0.0,
            position_offset_y_m=0.0,
            position_offset_z_m=-0.0,
        ),
        DroneSpec(
            name="Drone 2",
            base_url=DRONE2_BASE_URL,
            websocket_port=DRONE2_WEBSOCKET_PORT,
            lateral_direction="right",
            position_offset_x_m=0.0,
            position_offset_y_m=0.0,
            position_offset_z_m=0.0,
        ),
    )
    clients: dict[str, CfPyCtrlApiClient] = {}

    try:
        for spec in specs:
            clients[spec.name] = make_client(spec)

        start_positions: dict[str, Position] = {}
        for spec in specs:
            start_positions[spec.name] = prepare_drone(clients[spec.name], spec)

        logger.info("Starting two-drone opening sequence in %r mode", args.mode)
        logger.info("Offset corrections are applied only inside goto_absolute()")
        run_opening_sequence(specs[0], specs[1], clients, start_positions, mode=args.mode)
        logger.info("Both drones completed the %s opening sequence", args.mode)
        return 0

    except Exception as exc:
        logger.exception("Opening sequence failed; aborting remaining phases: %s", exc)
        if clients:
            recoverable_specs = tuple(spec for spec in specs if spec.name in clients)
            try:
                recover_all_drones(recoverable_specs, clients)
            except Exception:
                logger.exception("Recovery orchestration failed")
        logger.error("Keep the operator ready to take control of either drone.")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
