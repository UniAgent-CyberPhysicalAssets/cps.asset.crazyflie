# cf.PyControl

**cf.PyControl** is a Terminal-based _WebService_ written in _Python_ for the _Crazyflie 2.X (Brushless)_ used in combination
with the _FlowDeck_ and/or the _Loco Position System (LPS)_.

The high-level actions of the drone are internally managed by a [*State
Machine*](Development.md#drone-software-controller-specification) and can be triggered via [*Web
Endpoints*](#basic-operations).

**Features**

- Supported Flight Operations: TakeOff, Landing, Navigate, Follow Setpoints, Fly Trajectories,
  Spiral / Circular Movement
- State-independent Color LED deck control via `POST /set_led_color` for compatible hardware
  (RGBW channels; does not change the flight state)
- Web-based, Terminal-based Crazyflie Controller:
    - Hardware control
    - sim_cf2 simulation mode
    - ds-crazyflie simulation mode
- Multi-drone coordination:
  - [Coordinate multiple virtual or physical Crazyflie drones by using one `CfPyCtrlApiClient` for each running `cf.PyCtrl` instance](#multi-drone-coordination)
  - [Keyboard Controller Client](#keyboard-client)
  - Execute predefined command sequences per drone
- WebView (Live State Updates)

**Screenshot**

<img src="docs/cf-pycontrol-terminal-screenshot-v1.png" alt="" style="zoom: 54%;" />

## Installation

> [!NOTE]
>
> (For End-users) Start quickly using the Docker image: [Container-Setup.md](Container-Setup.md).
>
> (For Developers) For instructions on setting up the local workspace for cf.PyControl and getting started with
> development: [Development.md](Development.md).

## tl;dr; (API)

- **Start**
    - Connect the Crazyradio 2.0 to a USB port
    - Switch on the Crazyflie 2.X drone
    - Start the Crazyflie Client (Test): `cfclient`
- **Webserver and Websocket Ports**
    - ./cfpyctrl.sh --uri radio://0/80/2M/E7E7E7E7E1 --port 5000
    - ./cfpyctrl.sh --uri radio://0/80/2M/E7E7E7E7E7 --port 5000 --wsendpoint --wsport 8765
    - ./cfpyctrl.sh --uri radio://0/80/2M/E7E7E7E7E1 --ps "LPS|bcFlow2" --port 5000 --wsendpoint --wsport 8765
    - ./cfpyctrl.sh --uri radio://1/80/2M/E7E7E7E7E2 --ps "LPS|bcFlow2" --port 5001 --wsendpoint --wsport 8766
- **Positioning System**
    - ./cfpyctrl.sh --uri radio://0/80/2M/E7E7E7E7E2 --port 5001 --ps "bcFlow2" # default
    - ./cfpyctrl.sh --uri radio://0/80/2M/E7E7E7E7E2 --port 5001 --ps "LPS"
    - ./cfpyctrl.sh --uri radio://0/80/2M/E7E7E7E7E2 --port 5001 --ps "LPS|bcFlow2"
- **Flight Operations**
    - curl -d {} http://127.0.0.1:5000/activate_idle && curl -d {} http://127.0.0.1:5001/activate_idle
    - curl -d {} http://127.0.0.1:5000/begin_takeoff
    - curl -d {} http://127.0.0.1:5000/activate_idle && curl -d {} http://127.0.0.1:5000/begin_takeoff
    - curl -H "Content-Type: application/json" -d '{"yaw_deg": 90.0, "duration_s": 3.0}' http://127.0.0.1:5000/start_rotating
    - curl -H "Content-Type: application/json" -d '{"angle": 6.283185307179586, "r0": 0.5, "rF": 0.5, "duration_s": 8.0, "clockwise": false}' http://127.0.0.1:5000/start_spiral
    - curl -d {} http://127.0.0.1:5000/begin_landing
- **Color LED Deck** _(requires compatible Color LED hardware)_
    - Set RGBW channels (example: pink/magenta): `curl -X POST "http://127.0.0.1:5000/set_led_color" -H "Content-Type: application/json" -d '{"r":255,"g":0,"b":100,"w":0}'`
    - Turn off all channels: `curl -X POST "http://127.0.0.1:5000/set_led_color" -H "Content-Type: application/json" -d '{"r":0,"g":0,"b":0,"w":0}'`
- **Simulation Mode** _(requires running Simulator)_
    - ds-crazflie:
        - ./cfpyctrl.sh --dscf --cf-prefix /cf0 --wsendpoint
        - ./cfpyctrl.sh --dscf --cf-prefix /cf1 --port 5001 --wsendpoint --wsport 8766
    - sim_cf2:
        - ./cfpyctrl.sh --uri radio://0/80/2M/E7E7E7E701 --wsendpoint --sim
        - ./cfpyctrl.sh --uri radio://0/80/2M/E7E7E7E702 --port 5001 --wsendpoint --wsport 8766 --sim
- **Keyboard Controller**
  - Inside `bin/` directory (start cfpyctrl.sh before in 2nd terminal):
  ```shell
  $ python3 cf-keyboard.py \
  --base-url http://127.0.0.1:5000 \
  --websocket-host 127.0.0.1 \
  --websocket-port 8765 \
  --websocket-timeout 2.0 \
  --step-xy 0.25 \
  --step-z 0.15 \
  --min-z 0.25 \
  --max-z 1.50 \
  --min-rotate-degree-angle 10 \
  --multiranger-min-distance 0.3 \
  --multiranger-velocity 0.3 \
  --multiranger-loop-delay 0.1
  ```


## Getting Started

> [!NOTE]
>
> This example doesn’t directly control the Crazyflie 2.x. It’s a quick demo to illustrate the intended usage.

Start the Crazyflie control service with the following argument:

```shell
$ ./cfpyctrl.sh --debug --uri radio://0/80/2M/E7E7E7E7E1
```

`cfpyctrl.sh` is a convenient startup shell script located in the root (dockerized-version) and also the `bin` directory.

> [!NOTE]
>
> You may need to update the radio URI.
>
> The default is usually: `radio://0/80/2M/E7E7E7E7E1`
>
> For details, see the standard setup guide at [bitcraze.io](https://www.bitcraze.io/).

Open the `webview.html` in the `webview` folder to see the state machine updating live.
See also [here](#live-state-update-via-webview), when running the dockerized-version of the script.

Therefore, open another terminal and change the states (or, run another Docker container):

```shell
$ curl http://127.0.0.1:5000/status
$ curl -d {} http://127.0.0.1:5000/activate_idle
$ curl http://127.0.0.1:5000/status
```

Now, view the live state machine overview in your browser.

#### cf.PyCtrol Runtime Configuration

**Webserver and Websocket:**

- use `--port` for the web server port to access the drone actions
- use `--wshost` and `--wsport` for web socket server that publishes state information about the drone (e.g.,
  position) - only in combination with the argument `--wsendpoint`. The rate can be set via `--wsrate` (ms).

**Mode:**

- `--sim` when using with _sim_cf2_ simulator
- `--dscf --cf-prefix /cf0` for _ds-crazyflie_ simulator
- `--debug` for more debug and verbose output in the terminal

**Positioning System:**

- use `--ps` to specify which positioning backend to use for the drone
- available options:
  - `"bcFlow2"` Flow deck–based optical positioning (default)
  - `"LPS"` Local Positioning System
  - `"LPS|bcFlow2"` hybrid mode (uses both)

#### Operations, Composition and Client APIs

The following sections:

- Explain available drone actions via the REST API
- Describe advanced use cases
- Show how to configure the service


## Basic Operations

Technically, this service implements the *state machine pattern* to model and execute basic drone operations such as *TakeOff*, *Landing*, *Navigate*, and so forth.
The drone actions are accessible via a RESTful API, which makes it easy to integrate **cf.PyControl** with other systems or
user interfaces.
The state machine of the Crazyflie 2.X in cf.PyControl is specified as described
in ["Drone Software Controller Specification"](Development.md#drone-software-controller-specification).
Note that this is a custom design choice.
It is general enough to be used in different use cases and applications.

**Before You Start**

When running *cf.PyControl* for the first time or after a long time, it is recommended to verify that your Crazyflie setup
is working correctly:

- Connect the Crazyradio PA 2.0 to a USB port on your computer.
- Power on the Crazyflie 2.X (Brushless) drone.
- Launch the Crazyflie Client inside the Docker container to test the connection: `cfclient`
- Confirm that the drone connects and functions as expected within the client.
- Once verified, close the client and proceed with the rest of this section.

### Activate the Drone

This is usually the <u>first command</u> you need to run to allow the Crazyflie to fly.

The security lock is released that prevents accepting commands right after the drone was switched on.

```shell
curl -d {} http://127.0.0.1:5000/activate_idle
```

### Begin Takeoff

Initiates the takeoff sequence for the Crazyflie.  
The controller will command the Crazyflie to ascend to its takeoff altitude and stabilize in hover mode before awaiting
further mission commands.

**Default (uses internal constants)**

```shell
$ curl -H "Content-Type: application/json" \
  -d '{}' \
  http://127.0.0.1:5000/begin_takeoff
```

Defaults:

- DEFAULT_HEIGHT = 0.5 m
- DEFAULT_VELOCITY = 0.3 m/s
- Modify defaults in: cf_ops.py

Override height and velocity:

```shell
$ curl -H "Content-Type: application/json" \
  -d '{"height": 0.5, "velocity": 0.3}' \
  http://127.0.0.1:5000/begin_takeoff
```

Initiates the takeoff sequence for the Crazyflie.
The controller will command the Crazyflie to ascend to its default takeoff altitude and stabilize in hover mode before
awaiting further mission commands.

- DEFAULT_HEIGHT = 0.50 m
- DEFAULT_VELOCITY = 0.3 m/s
- Modify Parameter: [`src/cf_ops.py`](src/cf_ops.py)

### Begin Landing

```shell
$ curl -d {} http://127.0.0.1:5000/begin_landing
```

Initiates the landing sequence for the Crazyflie.

### NavigateToTarget (x,y,z)

```shell
$ curl -d {} http://127.0.0.1:5000/navigate/x/y/z
```

Example:

```shell
$ curl -d {} http://localhost:5000/navigate/1.0/1.0/0.5
```

Moves to `(1, 1, 0.5)` from the current position and then hovers.

Ensure you have enough space.

- With the Flow deck, the initial position is approximately `(0, 0, 0)` on the ground, when the drone is started.
- With LPS, the initial position depends on the LPS node system’s origin and the drone’s placement.

> **Note:**
> You can use either the `kalmanEstimate` or `stateEstimate` to obtain the position.
> Accuracy depends on the positioning system in use (both LPS and Flow deck support this).
> This can be changed in `cf-service.py` by changing the global variable `POSITION_ESTIMATE_FILTER`.

### Follow Setpoints

The `FOLLOW_SETPOINTS` operation executes a sequence of absolute `(x, y, z, yaw)` setpoints. Position coordinates are in metres and yaw is in degrees. 
Both endpoints work only while the state machine is in `IDLE` or `HOVERING`, and the position estimator must be ready.

#### Follow an explicit setpoint path

`POST /follow-setpoints` accepts a non-empty `setpoints` array. Each entry must contain four numbers: `[x, y, z, yaw_degrees]`. 
When started from `IDLE`, the state machine performs takeoff, follows the path, and lands. When started from `HOVERING`, it follows the path without initiating takeoff or landing.

```shell
# Example from IDLE: follow a square path at z = 0.55 m.
curl -X POST "http://127.0.0.1:5000/activate_idle" \
  -H "Content-Type: application/json" \
  -d '{}' && \
curl -X POST "http://127.0.0.1:5000/follow-setpoints" \
  -H "Content-Type: application/json" \
  -d '{
    "setpoints": [
      [0.2, 0.0, 0.55, 0.0],
      [0.2, 0.2, 0.55, 0.0],
      [0.0, 0.2, 0.55, 0.0],
      [0.0, 0.0, 0.55, 0.0]
    ],
    "takeoff_height": 0.55,
    "velocity": 0.2
  }'
```

`takeoff_height` and `velocity` are optional positive values; `takeoff_height` is used when starting from `IDLE`, and `velocity` is the setpoint-following speed in m/s. The coordinates are absolute in the configured control frame, not offsets from the drone's current position.

#### Follow a generated pattern

`POST /follow-pattern` builds pattern waypoints with the trajectory setpoint builder and then executes them through `FOLLOW_SETPOINTS`. 
If `space` or `space_yaml` is omitted, the current estimated pose is used as the pattern centre. 
In the example below, the builder generates a five-vertex polygon of radius `0.4` m at altitude `0.55` m.

```shell
curl -X POST "http://127.0.0.1:5000/follow-pattern" \
  -H "Content-Type: application/json" \
  -d '{
    "pattern": "xy_polygon",
    "parameters": {
      "radius": 0.4,
      "altitude": 0.55,
      "n_vertices": 5,
      "yaw": 0.0
    },
    "velocity": 0.2
  }'
```

Supported pattern names include `hover`, `hover_fw`, `square`, `square_fw`, `octagon`, `triangle`, `xy_polygon`, `hourglass`, `random`, and `scan`. `parameters` accepts pattern-specific overrides such as `radius`, `side_length`, `altitude`, `yaw`, `n_vertices`, `spacing`, and `count`. For a fixed coordinate frame, pass an inline `space` object with `home` and `range`, or use a server-local `space_yaml` path. When starting from `IDLE`, the route manages takeoff and landing; from `HOVERING`, the path runs without either operation.

> **Flight safety:** Verify the coordinate frame, estimated position, altitude, and available flight area before running these examples on a physical drone.

### Fly Trajectories

Executes a time-parameterized, compressed trajectory.
The trajectory is defined as a sequence of trajectory elements:

- a mandatory `start` element (initial pose)
- followed by one or more `segment` elements (motion primitives)
- Relative positions

By default, the trajectory origin is taken from the current position estimate  (LPS / Flow with state-based or
Kalman-based estimator). Optional base coordinates can be provided to override this behavior.

**Basic example (estimator-relative)**

```shell
$ curl -H "Content-Type: application/json" \
-d '{
  "sequence": [
    {
      "type": "start",
      "x": 0.0,
      "y": 0.0,
      "z": 0.0,
      "yaw": 0.0
    },
    {
      "type": "segment",
      "duration": 2.0,
      "x": [0.25],
      "y": [0.0],
      "z": [0.0],
      "yaw": [0.0]
    },
    {
      "type": "segment",
      "duration": 2.0,
      "x": [0.25],
      "y": [0.0],
      "z": [0.0],
      "yaw": [0.0]
    }
  ],
  "loops": 2.0
}' \
http://127.0.0.1:5000/fly-trajectory
```

Note:

- This executes the trajectory relative to the current estimated pose of the drone.
- The drone must not be in IDLE (e.g., call `/begin_takeoff` first).
- Waypoints are executed in order.
- Looping tells how many times the sequence shall be executed (1x is the default).
- This skill supersedes /navigate by executing a multi-goal trajectory in one command.

**Basic example (using JSON file)**

Create a JSON file with the sequence data and execute the trajectory:

```shell
$ curl http://127.0.0.1:5000/fly-trajectory \
-H "Content-Type: application/json" \
-d @examples/trajectories/tra-1.json
```

**Override base pose explicitly**

```shell
$ curl -H "Content-Type: application/json" \
-d '{
  "sequence": [
    {
      "type": "start",
      "x": 0.0,
      "y": 0.0,
      "z": 0.0,
      "yaw": 0.0
    },
    {
      "type": "segment",
      "duration": 2.0,
      "x": [0.25],
      "y": [0.0],
      "z": [0.0],
      "yaw": [0.0]
    }
  ],
  "base_x": 0.6,
  "base_y": 0.9,
  "base_z": 0.4,
  "base_yaw": 0.0
}' \
http://127.0.0.1:5000/fly-trajectory
```

This runs the trajectory relative to (0.6, 0.9, 0.4) with yaw = 0.0 rad, regardless of the estimator's current position.

**Trajectory element format**

Start element:

```json
{
  "type": "start",
  "x": 0.0,
  "y": 0.0,
  "z": 0.0,
  "yaw": 0.0
}
```

A Segment element defines a compressed polynomial motion segment executed over a fixed duration:

```json
{
  "type": "segment",
  "duration": 2.0,
  "x": [c0],
  "y": [c0],
  "z": [c0],
  "yaw": [c0]
}
```

Units:

- position (x, y, z): meters
- duration: seconds
- yaw: radians

Each axis (x, y, z, yaw) is represented by an array of coefficients.
The length of the array for each variable x,y,z,yaw determines the polynomial order used internally by the Crazyflie
high-level commander. Allowed: 0, 1, 3, 7.
See here for examples:

- https://github.com/bitcraze/crazyflie-lib-python/blob/master/examples/autonomy/autonomous_sequence_high_level.py
- https://github.com/bitcraze/crazyflie-lib-python/blob/master/examples/autonomy/autonomous_sequence_high_level_compressed.py
- https://github.com/bitcraze/crazyflie-lib-python/blob/master/cflib/crazyflie/mem/trajectory_memory.py#L103

### Rotate Yaw

Rotates the Crazyflie around its yaw axis while staying in `HOVERING`.

The operation uses the Crazyflie high-level commander and keeps the current position by sending a relative `go_to` command with zero translation and a yaw target.

The drone must already be in `HOVERING`, for example after calling `/begin_takeoff`.

```shell
$ curl -H "Content-Type: application/json" \
  -d '{"yaw_deg": 90.0, "duration_s": 2.0}' \
  http://127.0.0.1:5000/start_rotating
```

Parameters:

* `yaw_deg`: yaw rotation target in degrees
* `duration_s`: duration of the rotation in seconds

Example response:

```json
{
  "message": "Transitioned to",
  "state": "hovering",
  "rotate_yaw": {
    "yaw_deg": 90.0,
    "duration_s": 2.0
  }
}
```

**Example: Full hover test**

```shell
$ curl -d {} http://127.0.0.1:5000/activate_idle && \
curl -H "Content-Type: application/json" \
  -d '{"height": 0.5, "velocity": 0.3}' \
  http://127.0.0.1:5000/begin_takeoff && \
curl -H "Content-Type: application/json" \
  -d '{"yaw_deg": 90.0, "duration_s": 2.0}' \
  http://127.0.0.1:5000/start_rotating && \
curl -d {} http://127.0.0.1:5000/begin_landing
```

Notes:

- Rotation is only allowed from `HOVERING`.
- Positive `yaw_deg` rotates in the positive yaw direction.
- Avoid sending overlapping rotation commands. Wait until the configured `duration_s` has completed before sending another rotation command.


### Spiral / Circular Maneuver

Executes a level circular or spiral-like maneuver using the Crazyflie's onboard High-Level Commander.

The current cf.PyControl implementation waits for `duration_s` plus `0.1` seconds before the REST request returns.

#### Endpoint

`POST /start_spiral`

```shell
curl -X POST "http://127.0.0.1:5000/start_spiral" \
  -H "Content-Type: application/json" \
  -d '{"angle": 6.28, "r0": 0.5, "rF": 0.5, "duration_s": 8.0, "clockwise": false}'
```

#### Parameters

| Field | Meaning | Default | Constraints |
|---|---|---:|---|
| `angle` | Angular extent in radians; `2 * pi` is one full revolution | `2 * pi` | Non-zero; absolute value must be at most `2 * pi` |
| `r0` | Initial radius in metres | `0.5` | Greater than `0` |
| `rF` | Final radius in metres | `0.5` | Greater than `0` |
| `duration_s` | Maneuver duration in seconds | `8.0` | Greater than `0` |
| `clockwise` | Selects clockwise rotation when `true` | `false` | JSON boolean |

When `r0` and `rF` are equal, the command requests a circular arc.

#### Example response

```json
{
  "message": "Spiral command accepted",
  "state": "hovering",
  "spiral": {
    "angle": 6.283185307179586,
    "r0": 0.5,
    "rF": 0.5,
    "duration_s": 8.0,
    "clockwise": false,
    "ascent": 0.0,
    "sideways": false
  }
}
```

The Crazyflie protocol version must be 8 or later. Invalid parameter values are returned as `400 Bad Request`. The ROS/`--dscf` implementation is intentionally unimplemented and returns `501 Not Implemented`.

#### Full takeoff → circle → landing example

```shell
curl -X POST "http://127.0.0.1:5000/activate_idle" -d '{}' && \
  curl -X POST "http://127.0.0.1:5000/begin_takeoff" -H "Content-Type: application/json" -d '{}' && \
  curl -X POST "http://127.0.0.1:5000/start_spiral" -H "Content-Type: application/json" \
    -d '{"angle": 6.283185307179586, "r0": 0.5, "rF": 0.5, "duration_s": 8.0, "clockwise": false}' && \
  curl -X POST "http://127.0.0.1:5000/begin_landing" -d '{}'
```

### Color LED Deck Control

The Color LED endpoint controls a compatible Bitcraze Color LED deck directly through the Crazyflie parameter interface. It is independent of the flight state machine: changing the LED color does **not** create a state transition and does not require an activation, takeoff, or landing command. It changes LED output only; it is not a flight-control operation.
When the cflib connection is established, `cf.PyControl` attempts to detect the Color LED deck during service startup.

#### Endpoint

`POST /set_led_color`

Send a JSON object with at least one of the `r`, `g`, `b`, or `w` channels. Each channel is a whole-number intensity from `0` to `255`:

| Field | Meaning | Accepted range | Default when omitted |
|---|---|---:|---:|
| `r` | Red intensity | `0`–`255` | `0` |
| `g` | Green intensity | `0`–`255` | `0` |
| `b` | Blue intensity | `0`–`255` | `0` |
| `w` | White intensity | `0`–`255` | `0` |

For example, the following request sets a pink/magenta-like color:

```shell
curl -X POST "http://127.0.0.1:5000/set_led_color" \
  -H "Content-Type: application/json" \
  -d '{"r":255,"g":0,"b":100,"w":0}'

# Turn off all channels
curl -X POST "http://127.0.0.1:5000/set_led_color" \
  -H "Content-Type: application/json" \
  -d '{"r":0,"g":0,"b":0,"w":0}'
```

#### Response

```json
{
  "message": "LED color set",
  "led_color": {
    "r": 255,
    "g": 0,
    "b": 100,
    "w": 0,
    "value": 16711780,
    "deck": "bottom"
  },
  "state": "hovering"
}
```

HTTP status codes:

| Status | Meaning |
|---|---|
| `200 OK` | The color parameter was written successfully. |
| `400 Bad Request` | The JSON body/channel values are invalid, or the Color LED deck was not initialized. |
| `501 Not Implemented` | The selected backend does not implement LED control; this currently applies to `--dscf` mode. |


### Multiranger Push

Starts the `MULTIRANGER_PUSH` mode from `IDLE` only.

```shell
$ curl -d '{
    "min_distance": 0.4,
    "velocity": 0.2,
    "loop_delay": 0.1
  }' \
  http://127.0.0.1:5000/begin_multiranger_push
```

Parameters:

- min_distance: obstacle threshold in meters
- velocity: push-away velocity in m/s
- loop_delay: control-loop delay in seconds

Stops MULTIRANGER_PUSH and returns to IDLE:

```shell
$ curl -d {} http://127.0.0.1:5000/end_multiranger_push
```

**Example (Full Test Sequence):**

```shell
$ curl -d {} http://127.0.0.1:5000/activate_idle
$ curl -d '{"height": 0.5, "velocity": 0.3}' \
http://127.0.0.1:5000/begin_takeoff
$ curl -d '{"min_distance": 0.3, "velocity": 0.3, "loop_delay": 0.1}' \
http://127.0.0.1:5000/begin_multiranger_push
$ curl -d {} http://127.0.0.1:5000/end_multiranger_push
```


## Client API and Monitoring

### Keyboard Client

The keyboard client `cf-keyboard.py` provides manual control of one running `cf.PyCtrl` REST API server.

It reads the latest Crazyflie position from the cf.PyCtrl WebSocket endpoint and sends new absolute navigation targets through the REST API. The client is useful for interactive testing, manual motion checks, and simple keyboard-based control similar to the cfclient interface.

#### Controls

| Key         | Action |
|-------------|---|
| `W`         | Move forward (`+x`) |
| `S`         | Move backward (`-x`) |
| `A`         | Move left (`+y`) |
| `D`         | Move right (`-y`) |
| `Q`         | Rotate yaw left (`-10°` by default) |
| `E`         | Rotate yaw right (`+10°` by default) |
| `UP`        | Move up (`+z`) |
| `DOWN`      | Move down (`-z`) |
| `ENTER`     | Activate idle |
| `SPACE`     | Takeoff / landing |
| `Q` / `ESC` | Quit |

#### Example

Start a cf.PyCtrl server first, for example:

```shell
./cfpyctrl.sh --dscf --cf-prefix /cf0 --port 5000 --wsendpoint --wsport 8765
```

Then run the keyboard client (inside the `bin` folder):

```shell
python3 cf-keyboard.py \
  --base-url http://127.0.0.1:5000 \
  --websocket-host 127.0.0.1 \
  --websocket-port 8765
```

Optional movement parameters:

```shell
python3 cf-keyboard.py \
--base-url http://127.0.0.1:5000 \
--websocket-host 127.0.0.1 \
--websocket-port 8765 \
--step-xy 0.25 \
--step-z 0.10 \
--min-z 0.25 \
--max-z 1.00 \
--min-rotate-degree-angle -45 \
--websocket-timeout 2.0
```

The client uses `cf_pyctrl_client.py` as the REST/WebSocket access layer.


### Multi-drone coordination

The `CfPyCtrlApiClient` in `controller/cf.PyControl/src/client/` is a Python client wrapper for one running `cf.PyCtrl` REST/WebSocket server. It allows to coordinate multiple drones by creating one client object per `cf.PyCtrl` control server.

The actual drone state machine runs inside the `cf.PyCtrl` server. The client only sends REST commands, reads WebSocket position data, and provides helper methods for scripted tests, keyboard control, and multi-drone coordination.

Main responsibilities:

- call REST endpoints such as `/activate_idle`, `/begin_takeoff`, `/begin_landing`, `/navigate`, `/fly-trajectory`, and `/start_spiral`
- read live position data from the `cf.PyCtrl` WebSocket endpoint
- execute predefined command sequences with `timeout` and `wait_time`

#### Start one cf.PyCtrl server

Example for a physical Crazyflie using Flow deck / LPS positioning and WebSocket position output:

```shell
./cfpyctrl.sh --uri radio://0/80/2M/E7E7E7E7E1 --ps "bcFlow2" --port 5000 --wsendpoint --wsport 8765
```
<small>For LPS, use `LPS`; for hybrid LPS and Flow deck setup, use `LPS|bcFlow2`.</small>

Example for `ds-crazyflie` simulation:

```shell
./cfpyctrl.sh --dscf --cf-prefix /cf0 --port 5000 --wsendpoint --wsport 8765
```

#### Use the client in Python

```python
from cf_pyctrl_client import CfPyCtrlApiClient

client = CfPyCtrlApiClient(
    base_url="http://127.0.0.1:5000",
    wshost="127.0.0.1",
    wsport=8765,
)

client.activate_idle()
client.begin_takeoff()
client.navigate_to(0.2, 0.0, 0.5)
client.begin_landing()
```

#### Start a spiral with the Python client

The `CfPyCtrlApiClient.start_spiral()` method calls `POST /start_spiral`. The drone must already be in `HOVERING` (for example, after `begin_takeoff()`). Equal values for `r0` and `rF` request a circular maneuver.

```python
import math
from cf_pyctrl_client import CfPyCtrlApiClient

client = CfPyCtrlApiClient(base_url="http://127.0.0.1:5000")
client.activate_idle()
client.begin_takeoff()
client.start_spiral(
    angle=2 * math.pi,
    r0=0.5,
    rF=0.5,
    duration_s=8.0,
    clockwise=False,
)
client.begin_landing()
```

`start_spiral()` waits for the server response; the current server implementation keeps the request open for approximately the maneuver duration before returning.

Read one position sample from the WebSocket endpoint:

```python
position = client.read_position_websocket(timeout=2.0)
print(position)  # (x, y, z)
```

#### Execute a scripted sequence

The client can execute a list of steps. Each step defines an `action`, the expected `wait_state`, and optional timing parameters:

- `timeout`: maximum time in seconds to wait until the expected state is reached
- `wait_time`: optional additional delay in seconds after the step completed successfully

```python
import math

sequence = [
    {
        "action": "activate_idle",
        "wait_state": "idle",
        "timeout": 5.0,
    },
    {
        "action": "begin_takeoff",
        "wait_state": "hovering",
        "timeout": 10.0,
        "wait_time": 2.0,
    },
    {
        "action": "navigate",
        "x": 0.0,
        "y": -0.5,
        "z": 0.6,
        "wait_state": "hovering",
        "timeout": 60.0,
    },
    {
        "action": "fly_trajectory",
        "trajectory_file": "../../examples/trajectories/tra-1.json",
        "wait_state": "hovering",
        "timeout": 60.0,
        "wait_time": 1.0,
    },
    {
      "action": "start_rotating",
      "wait_state": "hovering",
      "timeout": 5.0,
      "wait_time": 2.0,
      "yaw_deg": 90.0,
      "duration_s": 2.0
    },
    {
        "action": "start_spiral",
        "wait_state": "hovering",
        "timeout": 10.0,
        "angle": 2 * math.pi,
        "r0": 0.5,
        "rF": 0.5,
        "duration_s": 8.0,
        "clockwise": False,
    },
    {
        "action": "begin_landing",
        "wait_state": "idle",
        "timeout": 10.0,
    },
]

client.execute_sequence(sequence)
```

#### Multi-drone coordination

For multiple drones, start one `cf.PyCtrl` server per Crazyflie. 
Each server must use a different REST port and WebSocket port.

Example with `ds-crazyflie`:

```shell
./cfpyctrl.sh --dscf --cf-prefix /cf0 --port 5000 --wsendpoint --wsport 8765
./cfpyctrl.sh --dscf --cf-prefix /cf1 --port 5001 --wsendpoint --wsport 8766
```

Then create one client per server:

```python
from cf_pyctrl_client import CfPyCtrlApiClient

cf0 = CfPyCtrlApiClient(base_url="http://127.0.0.1:5000", wsport=8765)
cf1 = CfPyCtrlApiClient(base_url="http://127.0.0.1:5001", wsport=8766)

cf0.activate_idle()
cf1.activate_idle()

cf0.begin_takeoff()
cf1.begin_takeoff()
```

A script such as `main.py` can run separate sequences for each client, for example using Python threads.

### Monitoring the Drone States

#### Drone State Updates via WebSocket Endpoint

With [websocat](https://github.com/vi/websocat) installed on your system, you can use the following command to test the
WebSocket endpoint of cf.PyControl:

```shell
$ websocat ws://localhost:8765
```

It provides you with live updates of the drone’s state (e.g., position).
Some output will be also visible in the terminal where cf.PyControl is running.

Therefore, the controller must be started with the `--wsendpoint --wsport 8765` flag.
The last argument is the port of the WebSocket endpoint, which can be changed.

#### Show Current State

Inside the Docker container run:

```shell
$ cd /home/user/dev_ws/libs/crazyflie-controller/src/webview/img
$ python3 -c "import cv2; cv2.imshow('uav1.png', cv2.imread('uav1.png')); cv2.waitKey(0); cv2.destroyAllWindows()"
```

#### Live State Update via WebView

> This assumes that you have build the Docker image and started the container: [Container-Setup.md](Container-Setup.md).

First, check that the host has the directory for the shared data configured: `mkdir -p shared`.

Second, find out the container name:

```shell
$ docker ps --filter "ancestor=cf-pyctrl:latest" --format "{{.ID}}"
8205624872ec
7f39caff4dbd
[...]
```

Select one of the possible outputs. 
There is one ID per running Docker container.

Then, execute the following shell script inside the `plugin/webview` folder for convenience:

```shell
# Change Folder
$ cd plugin/webview
# Make Executable
$ chmod +x ./sync-webview.sh

# Show Usage
$ ./sync-webview.sh
Usage: ./sync-webview.sh <container_id_or_name> [--verbose]

Arguments:
  <container_id_or_name>   Name or ID of the Docker container
  --verbose                Enable verbose output (shows docker cp output)

# Example  
$ ./sync-webview.sh 8205624872ec
$ ./sync-webview.sh --verbose 8205624872ec 
$ CONTAINER_ID="$(docker ps --filter "ancestor=cf-pyctrl:latest" --format "{{.ID}}" | head -n 1)" && [ -n "$CONTAINER_ID" ] && ./sync-webview.sh "$CONTAINER_ID" --verbose || echo "No running container found for image cf-pyctrl:latest"
```

This script uses a loop that periodically copies data from container to host.

Change - in this example - into the `plugin/webview/8205624872ec/webview` folder of this project on your host system.
Open the `webview.html` in the browser to the see the drones status.

For each container, a separate folder is created on the host to enable live updates of each drone's internal state
machine for parallel monitoring and debugging purposes.

## Composed Operations

#### TakeOff → Landing

You can initiate the simple drone mission "TakeOff-Landing" as follows by composing HTTP POST requests in a row (order
is important):

```shell
$ curl -d {} http://127.0.0.1:5000/activate_idle && \
curl -d {} http://127.0.0.1:5000/begin_takeoff && \
curl -d {} http://127.0.0.1:5000/begin_landing
```

#### 2x TakeOff → Navigate → Landing

```shell
$ curl -d {} http://127.0.0.1:5000/activate_idle && \
curl -d {} http://127.0.0.1:5000/begin_takeoff && \
curl -d {} http://localhost:5000/navigate/0.2/0.2/0.6 && \
curl -d {} http://127.0.0.1:5000/begin_landing

# And back
$ curl -d {} http://127.0.0.1:5000/activate_idle && \
curl -d {} http://127.0.0.1:5000/begin_takeoff && \
curl -d {} http://localhost:5000/navigate/0.0/0.0/0.4 && \
curl -d {} http://127.0.0.1:5000/begin_landing
```

#### TakeOff → Navigate → Navigate →... → Landing

- Each target is represented as one Flying state

```shell
$ curl -d {} http://127.0.0.1:5000/activate_idle && \
curl -d {} http://127.0.0.1:5000/begin_takeoff && \
curl -d {} http://127.0.0.1:5000/navigate/0.3/0.0/0.4 && \
curl -d {} http://127.0.0.1:5000/navigate/0.0/0.0/0.4 && \
curl -d {} http://127.0.0.1:5000/navigate/0.0/0.3/0.4 && \
curl -d {} http://127.0.0.1:5000/navigate/0.0/0.0/0.4 && \
curl -d {} http://127.0.0.1:5000/begin_landing
```

#### TakeOff → Navigate → Navigate →... → Landing (Continuous)

All targets are managed within a single Flying state:

```shell
$ curl -d {} http://127.0.0.1:5000/activate_idle && \
curl -d {} http://127.0.0.1:5000/begin_takeoff && \
curl -d {} http://127.0.0.1:5000/navigate/append/0.3/0.0/0.4 && \
curl -d {} http://127.0.0.1:5000/navigate/append/0.0/0.0/0.5 && \
curl -d {} http://127.0.0.1:5000/navigate/append/0.0/0.3/0.6 && \
curl -d {} http://localhost:5000/navigate/0.0/0.0/0.4 && \
curl -d {} http://127.0.0.1:5000/begin_landing
```

## Error Handling

If the state machine cannot start, this can have several reasons:

- Your system environment is incomplete (e.g., missing packages) or not suited for this library (e.g., unsupported OS)
- The Crazyflie 2.x itself reports problems (perform a health check, battery/propeller test, check Crazyflie Radio USB)

What usually helps is the following:

- Try to disconnect crazyflie, Crazyradio first. Then reconnect the antenna first to the host computer, then connect CF
  via usb, switch it on, start the cfclient and try to connect, check battery and then disconnect. Switch off the
  Crazyflie and unplug the USB from it.
- Place the Crazyflie somewhere with enough space, switch it on, then start the controller again.

## License

**cf.PyControl** is Open Source software released under the Apache 2.0 license.

## Acknowledgment

This tool is developed and maintained by the UniAgent Developers and contributors:

- Thanks to Mikhail Belov for providing the initial version of this script and the webview for the internal state
  machine.
- Thanks to Tianxiong Zhang for continuous testing and feature requests.

---

Copyright © 2026 The UniAgent Developers and Contributors. <br/>
Main Developer: Dominik Grzelak <br/>
Contributor(s): Tianxiong Zhang