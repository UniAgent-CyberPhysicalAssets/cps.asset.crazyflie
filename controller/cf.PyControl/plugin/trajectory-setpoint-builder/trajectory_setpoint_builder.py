"""Build Crazyflie-style position setpoints from named patterns and a YAML space.

This module extracts the trajectory-generation responsibilities of the
Crazyflie Suite scripts into a reusable static helper class.

Setpoints use the original format: ``(x, y, z, yaw)``. Coordinates are absolute; yaw in degrees.

See: https://github.com/tudelft/crazyflie-suite/tree/master
"""

from __future__ import annotations

import math
import random
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any, TypeAlias

import yaml

Setpoint: TypeAlias = tuple[float, float, float, float]
SpaceConfig: TypeAlias = dict[str, dict[str, float]]


class TrajectorySetpointBuilder:
    """Stateless helper for loading space YAML and building setpoint lists.

    High-level entry point::

        setpoints = TrajectorySetpointBuilder.build_from_yaml(
            "space_cyberzoo.yaml", ["square", "triangle"]
        )

    Generated flight sequences match the supplied Crazyflie Suite convention:
    one initial takeoff setpoint, each requested pattern in order, and two
    landing setpoints at the end. Passing ``"nothing"`` returns ``None``, as
    in the original implementation, to indicate that no setpoint sequence
    should be flown.

    The class intentionally contains only deterministic/configuration and
    setpoint-generation logic. It has no cflib, ROS, state-machine, or REST API
    dependency.
    """

    SUPPORTED_TRAJECTORIES = frozenset(
        {
            "hover", "hover_fw", "square", "square_fw", "octagon",
            "triangle", "hourglass", "xy_polygon", "random", "scan",
        }
    )

    @staticmethod
    def load_space_yaml(yaml_path: str | Path) -> SpaceConfig:
        """Load and validate ``home`` and ``range`` from a space YAML file.

        Expected format::

            home: {x: 0.0, y: 0.0, z: 0.0}
            range: {x: 2.0, y: 2.0, z: 1.0}

        ``range.x`` and ``range.y`` are half-ranges around ``home``;
        ``range.z`` is a non-negative one-sided altitude offset.
        """
        path = Path(yaml_path)
        try:
            with path.open("r", encoding="utf-8") as handle:
                raw = yaml.safe_load(handle)
        except OSError as exc:
            raise ValueError(f"Could not read space YAML '{path}': {exc}") from exc
        except yaml.YAMLError as exc:
            raise ValueError(f"Invalid YAML in '{path}': {exc}") from exc

        return TrajectorySetpointBuilder.validate_space_config(raw, source=str(path))

    @staticmethod
    def validate_space_config(config: Any, source: str = "space config") -> SpaceConfig:
        """Validate and normalize a loaded YAML mapping."""
        if not isinstance(config, Mapping):
            raise ValueError(f"{source} must contain a YAML object with 'home' and 'range'")

        normalized: SpaceConfig = {}
        for section in ("home", "range"):
            values = config.get(section)
            if not isinstance(values, Mapping):
                raise ValueError(f"{source}: '{section}' must be an object")
            normalized[section] = {}
            for axis in ("x", "y", "z"):
                if axis not in values:
                    raise ValueError(f"{source}: missing '{section}.{axis}'")
                value = values[axis]
                if isinstance(value, bool) or not isinstance(value, (int, float)):
                    raise ValueError(f"{source}: '{section}.{axis}' must be a finite number")
                number = float(value)
                if not math.isfinite(number):
                    raise ValueError(f"{source}: '{section}.{axis}' must be a finite number")
                normalized[section][axis] = number

        if normalized["range"]["x"] <= 0.0:
            raise ValueError(f"{source}: 'range.x' must be > 0")
        if normalized["range"]["y"] <= 0.0:
            raise ValueError(f"{source}: 'range.y' must be > 0")
        if normalized["range"]["z"] < 0.0:
            raise ValueError(f"{source}: 'range.z' must be >= 0")
        return normalized

    @staticmethod
    def build_from_yaml(
            yaml_path: str | Path,
            trajectory_names: Sequence[str],
            *,
            random_seed: int | None = None,
            include_takeoff_landing: bool = True,
            pattern_parameters: Mapping[str, Any] | None = None,
    ) -> list[Setpoint] | None:
        """Load a YAML space file and build the requested trajectory.

        ``include_takeoff_landing=True`` preserves the original Crazyflie
        Suite output. Set it to ``False`` when a state machine owns takeoff
        and landing and needs only the requested pattern's waypoints.
        """
        space = TrajectorySetpointBuilder.load_space_yaml(yaml_path)
        return TrajectorySetpointBuilder.build(
            trajectory_names,
            space,
            random_seed=random_seed,
            include_takeoff_landing=include_takeoff_landing,
            pattern_parameters=pattern_parameters,
        )

    @staticmethod
    def build(
            trajectory_names: Sequence[str],
            space_config: Mapping[str, Any],
            *,
            random_seed: int | None = None,
            include_takeoff_landing: bool = True,
            pattern_parameters: Mapping[str, Any] | None = None,
    ) -> list[Setpoint] | None:
        """Build a sequence of absolute ``(x, y, z, yaw_degrees)`` setpoints.

        Args:
            trajectory_names: Ordered pattern names, e.g. ``["square"]``.
            space_config: Parsed/validated ``home`` and ``range`` mapping.
            random_seed: Optional seed to make the ``random`` pattern repeatable.
            include_takeoff_landing: Include the legacy takeoff and landing
                waypoints. Use ``False`` when those are managed by the caller.
            pattern_parameters: Optional overrides for ``radius``,
                ``side_length``, ``altitude``, ``yaw``, ``n_vertices``,
                ``spacing``, and ``count``. These apply to each requested pattern.

        Returns:
            Absolute setpoints, or ``None`` for the source-suite ``nothing``
            sentinel.
        """
        if isinstance(trajectory_names, str) or not isinstance(trajectory_names, Sequence):
            raise ValueError("trajectory_names must be a sequence of pattern names")
        if not isinstance(include_takeoff_landing, bool):
            raise ValueError("include_takeoff_landing must be a boolean")
        if pattern_parameters is None:
            parameters: dict[str, Any] = {}
        elif isinstance(pattern_parameters, Mapping):
            parameters = dict(pattern_parameters)
        else:
            raise ValueError("pattern_parameters must be an object")

        allowed_parameters = {
            "radius", "side_length", "altitude", "yaw", "n_vertices", "spacing", "count"
        }
        unknown_parameters = sorted(set(parameters) - allowed_parameters)
        if unknown_parameters:
            raise ValueError(
                "Unsupported pattern parameter(s): " + ", ".join(unknown_parameters)
            )

        def numeric_parameter(name: str, default: float) -> float:
            value = parameters.get(name, default)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"pattern parameter '{name}' must be a finite number")
            number = float(value)
            if not math.isfinite(number):
                raise ValueError(f"pattern parameter '{name}' must be a finite number")
            return number

        names: list[str] = []
        for name in trajectory_names:
            if not isinstance(name, str) or not name.strip():
                raise ValueError("Each trajectory name must be a non-empty string")
            names.append(name.strip().lower())

        space = TrajectorySetpointBuilder.validate_space_config(space_config)
        home = space["home"]
        ranges = space["range"]
        x0, y0 = home["x"], home["y"]
        default_radius = min(ranges["x"], ranges["y"])
        default_side_length = default_radius * 2.0
        altitude = numeric_parameter("altitude", home["z"] + ranges["z"])
        radius = numeric_parameter("radius", default_radius)
        side_length = numeric_parameter("side_length", default_side_length)
        yaw = numeric_parameter("yaw", 0.0)
        spacing = numeric_parameter("spacing", 0.5)

        if radius <= 0.0:
            raise ValueError("pattern parameter 'radius' must be > 0")
        if side_length <= 0.0:
            raise ValueError("pattern parameter 'side_length' must be > 0")
        if spacing <= 0.0:
            raise ValueError("pattern parameter 'spacing' must be > 0")

        n_vertices_value = parameters.get("n_vertices", 5)
        if (
                isinstance(n_vertices_value, bool)
                or not isinstance(n_vertices_value, (int, float))
                or not math.isfinite(float(n_vertices_value))
                or int(n_vertices_value) != float(n_vertices_value)
                or int(n_vertices_value) < 3
        ):
            raise ValueError("pattern parameter 'n_vertices' must be an integer >= 3")
        n_vertices = int(n_vertices_value)

        count_value = parameters.get("count", 10)
        if (
                isinstance(count_value, bool)
                or not isinstance(count_value, (int, float))
                or not math.isfinite(float(count_value))
                or int(count_value) != float(count_value)
                or int(count_value) < 0
        ):
            raise ValueError("pattern parameter 'count' must be an integer >= 0")
        count = int(count_value)

        x_bound = (x0 - ranges["x"], x0 + ranges["x"])
        y_bound = (y0 - ranges["y"], y0 + ranges["y"])
        rng = random.Random(random_seed)
        points: list[Setpoint] = []

        for name in names:
            if name == "nothing":
                return None
            if name not in TrajectorySetpointBuilder.SUPPORTED_TRAJECTORIES:
                valid = ", ".join(sorted(TrajectorySetpointBuilder.SUPPORTED_TRAJECTORIES))
                raise ValueError(f"Unknown trajectory '{name}'. Supported names: {valid}, nothing")

            # ``hover_fw`` historically faces +90 degrees. An explicit yaw
            # parameter overrides the pattern's default orientation.
            pattern_yaw = numeric_parameter("yaw", 90.0 if name == "hover_fw" else 0.0)

            if name == "hover":
                pattern_points = TrajectorySetpointBuilder.takeoff(x0, y0, altitude, pattern_yaw) * 9
            elif name == "hover_fw":
                pattern_points = TrajectorySetpointBuilder.takeoff(x0, y0, altitude, pattern_yaw) * 9
            elif name == "square":
                pattern_points = TrajectorySetpointBuilder.xy_square(
                    x0, y0, side_length, altitude, pattern_yaw
                )
            elif name == "square_fw":
                pattern_points = TrajectorySetpointBuilder.xy_square_fw(
                    x0, y0, side_length, altitude, pattern_yaw
                )
            elif name == "octagon":
                pattern_points = TrajectorySetpointBuilder.xy_polygon(
                    x0, y0, 8, radius, altitude, pattern_yaw
                )
            elif name == "triangle":
                pattern_points = TrajectorySetpointBuilder.xy_polygon(
                    x0, y0, 3, radius, altitude, pattern_yaw
                )
            elif name == "xy_polygon":
                pattern_points = TrajectorySetpointBuilder.xy_polygon(
                    x0, y0, n_vertices, radius, altitude, pattern_yaw
                )
            elif name == "hourglass":
                pattern_points = TrajectorySetpointBuilder.xy_hourglass(
                    x0, y0, side_length, altitude, pattern_yaw
                )
            elif name == "random":
                random_points = TrajectorySetpointBuilder.random_points(
                    x_bound, y_bound, altitude, rng=rng, count=count
                )
                pattern_points = [(x, y, z, pattern_yaw) for x, y, z, _ in random_points]
            else:  # scan
                scan_points = TrajectorySetpointBuilder.scan(
                    x_bound, y_bound, altitude, spacing=spacing
                )
                pattern_points = [(x, y, z, pattern_yaw) for x, y, z, _ in scan_points]

            points.extend(pattern_points)

        if include_takeoff_landing:
            points = (
                    TrajectorySetpointBuilder.takeoff(x0, y0, altitude, yaw)
                    + points
                    + TrajectorySetpointBuilder.landing(x0, y0, altitude, yaw)
            )
        return points

    # --- Primitive trajectory functions (same setpoint conventions as source) ---

    @staticmethod
    def takeoff(x: float, y: float, altitude: float, yaw: float = 0.0) -> list[Setpoint]:
        return [(float(x), float(y), float(altitude), float(yaw))]

    @staticmethod
    def landing(x: float, y: float, altitude: float, yaw: float = 0.0) -> list[Setpoint]:
        return [
            (float(x), float(y), float(altitude), float(yaw)),
            (float(x), float(y), 0.0, float(yaw)),
        ]

    @staticmethod
    def scan_area(
            x_bound: Sequence[float],
            y_bound: Sequence[float],
            spacing: float,
            altitude: float,
            yaw: float = 0.0,
    ) -> list[Setpoint]:
        if not math.isfinite(float(spacing)) or float(spacing) <= 0.0:
            raise ValueError("spacing must be a finite number > 0")
        if len(x_bound) != 2 or len(y_bound) != 2:
            raise ValueError("x_bound and y_bound must each contain [min, max]")
        x_min, x_max = map(float, x_bound)
        y_min, y_max = map(float, y_bound)
        if x_max < x_min or y_max < y_min:
            raise ValueError("Bounds must be ordered as [min, max]")

        n_lines = math.floor((x_max - x_min) / float(spacing)) + 1
        setpoints: list[Setpoint] = []
        y_is_min = True
        for i in range(n_lines):
            x_line = x_min + i * float(spacing)
            y = y_min if y_is_min else y_max
            setpoints.append((x_line, y, float(altitude), float(yaw)))
            y_is_min = not y_is_min
            y = y_min if y_is_min else y_max
            setpoints.append((x_line, y, float(altitude), float(yaw)))
        return setpoints

    @staticmethod
    def xy_square(
            x0: float, y0: float, side_length: float, altitude: float, yaw: float = 0.0
    ) -> list[Setpoint]:
        x_min, x_max = float(x0) - float(side_length) / 2.0, float(x0) + float(side_length) / 2.0
        y_min, y_max = float(y0) - float(side_length) / 2.0, float(y0) + float(side_length) / 2.0
        return [
            (x_min, y_min, float(altitude), float(yaw)),
            (x_min, y_max, float(altitude), float(yaw)),
            (x_max, y_max, float(altitude), float(yaw)),
            (x_max, y_min, float(altitude), float(yaw)),
            (x_min, y_min, float(altitude), float(yaw)),
        ]

    @staticmethod
    def xy_square_fw(
            x0: float, y0: float, side_length: float, altitude: float, yaw0: float = 0.0
    ) -> list[Setpoint]:
        x_min, x_max = float(x0) - float(side_length) / 2.0, float(x0) + float(side_length) / 2.0
        y_min, y_max = float(y0) - float(side_length) / 2.0, float(y0) + float(side_length) / 2.0
        altitude, yaw0 = float(altitude), float(yaw0)
        return [
            (x_min, y_min, altitude, yaw0),
            (x_min, y_min, altitude, yaw0 + 90.0),
            (x_min, y_max, altitude, yaw0 + 90.0),
            (x_min, y_max, altitude, yaw0),
            (x_max, y_max, altitude, yaw0),
            (x_max, y_max, altitude, yaw0 - 90.0),
            (x_max, y_min, altitude, yaw0 - 90.0),
            (x_max, y_min, altitude, yaw0),
        ]

    @staticmethod
    def xy_hourglass(
            x0: float, y0: float, side_length: float, altitude: float, yaw: float = 0.0
    ) -> list[Setpoint]:
        x_min, x_max = float(x0) - float(side_length) / 2.0, float(x0) + float(side_length) / 2.0
        y_min, y_max = float(y0) - float(side_length) / 2.0, float(y0) + float(side_length) / 2.0
        altitude, yaw = float(altitude), float(yaw)
        return [
            (x_max, y_max, altitude, yaw),
            (x_max, y_min, altitude, yaw),
            (x_min, y_max, altitude, yaw),
            (x_min, y_min, altitude, yaw),
        ]

    @staticmethod
    def xy_polygon(
            x0: float, y0: float, n_vertices: int, radius: float, altitude: float, yaw: float = 0.0
    ) -> list[Setpoint]:
        if isinstance(n_vertices, bool) or int(n_vertices) != n_vertices or int(n_vertices) < 3:
            raise ValueError("n_vertices must be an integer >= 3")
        points: list[Setpoint] = []
        for i in range(int(n_vertices)):
            angle = 2.0 * math.pi * i / int(n_vertices)
            x = float(x0) + float(radius) * math.cos(angle)
            y = float(y0) + float(radius) * math.sin(angle)
            points.append((x, y, float(altitude), float(yaw)))
        points.append(points[0])  # close the polygon, as in the source suite
        return points

    # --- Prepared trajectory patterns ---

    @staticmethod
    def hover(x0: float, y0: float, altitude: float) -> list[Setpoint]:
        return TrajectorySetpointBuilder.takeoff(x0, y0, altitude, 0.0) * 9

    @staticmethod
    def hover_fw(x0: float, y0: float, altitude: float) -> list[Setpoint]:
        return TrajectorySetpointBuilder.takeoff(x0, y0, altitude, 90.0) * 9

    @staticmethod
    def square(x0: float, y0: float, side_length: float, altitude: float) -> list[Setpoint]:
        return TrajectorySetpointBuilder.xy_square(x0, y0, side_length, altitude, 0.0)

    @staticmethod
    def square_fw(x0: float, y0: float, side_length: float, altitude: float) -> list[Setpoint]:
        return TrajectorySetpointBuilder.xy_square_fw(x0, y0, side_length, altitude, 0.0)

    @staticmethod
    def octagon(x0: float, y0: float, radius: float, altitude: float) -> list[Setpoint]:
        return TrajectorySetpointBuilder.xy_polygon(x0, y0, 8, radius, altitude, 0.0)

    @staticmethod
    def triangle(x0: float, y0: float, radius: float, altitude: float) -> list[Setpoint]:
        return TrajectorySetpointBuilder.xy_polygon(x0, y0, 3, radius, altitude, 0.0)

    @staticmethod
    def hourglass(x0: float, y0: float, side_length: float, altitude: float) -> list[Setpoint]:
        return TrajectorySetpointBuilder.xy_hourglass(x0, y0, side_length, altitude, 0.0)

    @staticmethod
    def random_points(
            x_bound: Sequence[float], y_bound: Sequence[float], altitude: float,
            *, rng: random.Random | None = None, count: int = 10,
    ) -> list[Setpoint]:
        if count < 0:
            raise ValueError("count must be >= 0")
        rng = rng or random.Random()
        x_min, x_max = map(float, x_bound)
        y_min, y_max = map(float, y_bound)
        if x_max < x_min or y_max < y_min:
            raise ValueError("Bounds must be ordered as [min, max]")
        return [
            (rng.uniform(x_min, x_max), rng.uniform(y_min, y_max), float(altitude), 0.0)
            for _ in range(count)
        ]

    @staticmethod
    def scan(
            x_bound: Sequence[float], y_bound: Sequence[float], altitude: float,
            *, spacing: float = 0.5,
    ) -> list[Setpoint]:
        return TrajectorySetpointBuilder.scan_area(x_bound, y_bound, spacing, altitude, 0.0)
