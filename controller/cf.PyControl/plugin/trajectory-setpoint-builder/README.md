# Trajectory Setpoint Builder

A standalone utility extracted from the provided `crazyflie-suite` trajectory code. 
It loads a space YAML file and returns a composed list of absolute Crazyflie-style setpoints.

## Dependency

```bash
python3 -m pip install PyYAML
```

The implementation uses only the Python standard library plus PyYAML.

## Usage

```python
from trajectory_setpoint_builder import TrajectorySetpointBuilder

setpoints = TrajectorySetpointBuilder.build_from_yaml(
    "space_cyberzoo.yaml",
    ["square", "triangle"],
)

for x, y, z, yaw in setpoints:
    print(x, y, z, yaw)
```

Equivalent CLI preview:

```bash
python3 examples/build_setpoints_example.py space_cyberzoo.yaml square triangle
python3 examples/build_setpoints_example.py space_cyberzoo.yaml scan --json
python3 examples/build_setpoints_example.py space_cyberzoo.yaml random --random-seed 42
```

## YAML format

```yaml
home:
  x: 0.0
  y: 0.0
  z: 0.0
range:
  x: 2.0
  y: 2.0
  z: 1.0
```

`range.x` and `range.y` are half-ranges about the home coordinates. 
The nominal flight altitude is `home.z + range.z`.

## Supported trajectory names

- `hover`, `hover_fw`, `square`, `square_fw`, `octagon`, `triangle`, `hourglass`, `random`, and `scan`. 
- Names are case-insensitive. 
- Patterns are appended in the supplied order.
- If `"nothing"` appears in the requested list, the utility returns `None`, matching the original sentinel behavior.

## Setpoint semantics

Each point is a tuple `(x, y, z, yaw)`. 
XYZ coordinates are absolute in the configured control frame; yaw is in degrees, matching the supplied suite's `send_position_setpoint(*point)` call. 

The `random` pattern accepts an optional `random_seed` through `build_from_yaml()` or `build()` for reproducible preview/test output.

## Tests

Run from this directory:

```bash
python3 -m unittest discover -s tests -v
```

## References
- Trajectory methods from: https://github.com/tudelft/crazyflie-suite/tree/master