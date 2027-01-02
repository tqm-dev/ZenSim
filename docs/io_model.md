# Writing io_model.yaml

The devices of a machine: what its actuators (motors) are, what each Zephyr node has on its controllers, and what the sensors, switches and lamps are wired to. Also the recording of the items' motion, and the display. How the physics treats the parts, and which actuator moves which part and how, are in [`phy_model.yaml`](phy_model.md).

- It goes next to `phy_model.yaml` in the machine folder (`samples/<name>/machine/io_model.yaml`). It is optional: without it the machine has no actuators, sensors, buttons and so on.
- It is read by the Backend at startup. After a change, run `docker compose restart sim-backend`.
- Unknown keys, out-of-range values and duplicate keys are errors at startup.
- Units are SI unless the key's name has another (`_ms`, `_deg`).
- **Each Zephyr node has peripherals of its own.** What is on a device is found by the name it has in [`nodes`](#nodes), or by its `address`. When the nodes differ, `node` says which node's it is, from 0.
- `address` is a peripheral of the node (a PWM, stepper or GPIO controller, or a sensor), an integer from 0. It counts within the node, so two nodes may have the same addresses. It is the `device_id` of [the interface](../sim_backend/device_emulation/sim_frontend_api.yaml): use the same number as in `device-id` of the Sim Frontend's devicetree.
- `port` is which one on that controller: the PWM channel, the motor of the stepper controller, or the GPIO pin (the `channel` of the interface). It counts within the controller, so two controllers may have the same ports.
- The checks and the defaults are implemented in [`sim_backend/io_config.py`](../sim_backend/io_config.py).

## Overview

| Section | Contents |
|---|---|
| [`devices`](#devices) | Actuator specifications, by name |
| [`nodes`](#nodes) | What each Zephyr node has on its controllers: [`actuators`](#actuators), [`gpio_inputs`](#gpio_inputs) and [`gpio_outputs`](#gpio_outputs) |
| [`sensors`](#sensors) | Sensors: of items touching or near a part, and of the parts' motion |
| [`outputs`](#outputs) | GPIO outputs that act on the parts |
| [`switches`](#switches) | Switches operated from the browser |
| [`lamps`](#lamps) | Lamps shown in the browser |
| [`trace`](#trace) | Defaults for recording the items' motion |
| [`display`](#display) | The display in the viewer |

An example:

```yaml
devices:
  sg90:
    type: servo
    params:
      min_pulse_us: 500
      max_pulse_us: 2500
      max_angle_deg: 180
      speed_dps: 600

nodes:
  "*":
    actuators:
      arm_servo: {device: sg90, address: 0, port: 0}
    gpio_inputs:
      button_start: {address: 1, port: 0}
      stopper_sensor: {address: 1, port: 1}
    gpio_outputs:
      lamp_ready: {address: 1, port: 2}

sensors:
  stopper:
    part: stopper_sensor
    gpio_input: stopper_sensor
    type: contact
    params:
      min_force: 0.2
  imu:
    part: body
    address: 2
    type: imu
    params:
      link: imu
      rate_hz: 500

switches:
  start: {gpio_input: button_start}

lamps:
  ready: {gpio_output: lamp_ready}
```

## devices

The specifications of the actuators themselves, by name. Several [`actuators`](#actuators) can be of one device. Which part an actuator moves, and how, goes in [`actuator`](phy_model.md#actuator) in `phy_model.yaml`. Every key is required for a device that a part uses.

| Key | Description |
|---|---|
| `type` | `stepper`, `servo`, `esc` or `motor` |
| `params` | The settings of that type (tables below) |

`type: stepper` (stepper motor). Never loses steps by stalling, and keeps its position even when not energized

| `params` | Description |
|---|---|
| `steps_per_rev` | Full steps per revolution (200 for 1.8°) |

`type: servo` (PWM servo). Moves at a constant speed whatever the load, and keeps its position without a signal

| `params` | Description |
|---|---|
| `min_pulse_us`, `max_pulse_us` | Pulse widths for 0° and `max_angle_deg` [µs]. Outside this range the angle is that of the nearer end |
| `max_angle_deg` | Maximum angle [°] |
| `speed_dps` | Rotation speed [°/s] |

`type: esc` (brushless motor and ESC; the PWM sets the speed). Turns at the speed of the signal whatever the load, and stops without a signal

| `params` | Description |
|---|---|
| `min_pulse_us`, `max_pulse_us` | Pulse widths for stop and full speed [µs]. The speed is proportional in between; outside this range it is that of the nearer end |
| `max_rpm` | Maximum speed [rpm] |
| `time_constant_ms` | Time constant of the first-order lag with which the speed follows the signal [ms] |

`type: motor` (geared DC motor and driver; the PWM turns it in both directions). No signal is the same as the stop signal

| `params` | Description |
|---|---|
| `min_pulse_us`, `max_pulse_us` | Pulse widths for full speed in the reverse and the positive direction [µs]. It stops at the center. Proportional in between; outside this range the value is that of the nearer end |
| `max_rpm` | Maximum speed without load [rpm] |
| `stall_torque` | Torque at standstill with a full-speed signal [N·m]. The torque falls as the speed approaches the one the signal asks for, and is 0 there |

## nodes

What the applications have on their controllers. Each node has the sections below, all optional.

**All nodes the same**: write them once, as `"*"` (with the quotes: YAML needs them). This is for a single node, and for the copies that [`model.nodes`](phy_model.md#modelnodes) in `phy_model.yaml` makes.

```yaml
nodes:
  "*":
    actuators:
      arm_servo: {device: sg90, address: 0, port: 0}
```

Then leave `node` out of the actuators, sensors, outputs, switches and lamps:

- What is on a part is on the node of that part, for each of the copies.
- Each node has a switch or a lamp of its own. With `node`, there is one, on that node.
- A part of the machine as a whole (outside `model.nodes`) belongs to no node. What is on it says `node`, the number of the node that has it.

**Nodes that differ**: write each by its number, from 0, in the order that `run_nodes.sh` has them. Everything on them then says its `node`. The names count within the node, so two nodes may have the same ones.

```yaml
nodes:
  0:
    actuators:
      arm_servo: {device: sg90, address: 0, port: 0}
  1:
    actuators:
      belt_servo: {device: sg90, address: 0, port: 0}
```

A node that has only sensors needs no section: write it as `1: {}`. Nodes of another application can follow the copies of `model.nodes`: write them by their numbers next to `"*"`.

### actuators

The node's actuators by name (letters, digits, `_`, `-`). Use the names of the nodes in the devicetree, so that the two are easy to compare. An [`actuator`](phy_model.md#actuator) in `phy_model.yaml` refers to one by `name`; a name that is not here is an error, and an actuator that no part has gives a warning in the startup log.

| Key | Description |
|---|---|
| `device` | A name in [`devices`](#devices): what the actuator is |
| `address` | The controller that the actuator is on: a PWM controller (servo, ESC, DC motor) or a stepper controller |
| `port` | The PWM channel, or the place of the motor in the stepper controller, from 0 |

### gpio_inputs

The node's GPIO inputs by name (letters, digits, `_`, `-`): `address` is the GPIO controller and `port` the pin. Use the names of the nodes in the devicetree, so that the two are easy to compare. The inputs exist whatever is connected to them. A switch or a sensor refers to one by its name in `gpio_input`; a name that is not here is an error, and an input with nothing connected gives a warning in the startup log.

### gpio_outputs

The node's GPIO outputs by name, likewise, on the same controller as inputs or on another. A [lamp](#lamps) refers to one by its name in `gpio_output`. An output that acts on a part goes in [`outputs`](#outputs).

## sensors

The keys are the names of the sensors (letters, digits, `_`, `-`). The type decides what `params` takes and how the sensor reaches the application.

| Key | Description |
|---|---|
| `part` | Name of the part the sensor is on |
| `type` | The type of the sensor (tables below) |
| `params` | The settings that only this type takes. Left out for a type that has none |
| `node` | The Zephyr node that has the sensor, or the input it is connected to. Left out with [`"*"`](#nodes) |
| `gpio_input` | `contact` and `proximity`: the connected input, one of the node's [`gpio_inputs`](#gpio_inputs). It cannot be shared with another switch or sensor |
| `address` | The other types: the sensor, or for `hall` and `gpio_input` the GPIO controller. When `part` is a pattern (`*` and `?`) that matches several parts, a list in the order of the part names. A `part` that matches no part gives a warning in the startup log |
| `port` | `hall` and `gpio_input`: the pin. A list as for `address`; then `address` may be one for all |

`contact` and `proximity` detect items with the surface of the part, which needs a collision shape. They turn the GPIO input on and off, decided by the threshold alone. `part` is the name of one part.

| `type` | `params` | Default | Description |
|---|---|---|---|
| `contact` | `min_force` | Required | On when an item presses the part with at least this force [N] |
| `proximity` | `range` | Required | On when the distance between the surfaces of an item and the part is within this [m] |
| Both | `detects` | All kinds | List of the kinds of items to detect (names in `items` of `phy_model.yaml`) |
| | `hold_ms` | 0 | How long it stays on after the detection ends [ms]. Keeps short hits from being missed and chatter from being counted repeatedly |

The other types:

| `type` | `params` (all required) | Behavior |
|---|---|---|
| `imu` | `link`, `rate_hz` | Measures the part's motion: angular velocity and specific force (acceleration − gravity; 1 g upward at rest) |
| `optical_flow` | `link`, `rate_hz`, `max_range` | Measures the part's motion: the distance along the link's −z and the ground velocity along x and y |
| `magnetometer` | `link`, `rate_hz` | Measures the magnetic field at the part (`magnetic` in `world.mujoco` of `phy_model.yaml`) |
| `position` | `link`, `rate_hz` | Measures where the part is in the world, as cameras round the room would |
| `encoder` | `rate_hz`, `counts_per_rev`, `positive` | Measures the angle of the joint that turns the part, in counts. It starts from 0 when the Sim Frontend connects |
| `hall`, `gpio_input` | None | A dummy: ignores the part's position and takes the value set by the test API `POST /api/dummy_sensors/{node}/{device_id}/{channel}` (the node, the address and the port) |

| `params` | Description |
|---|---|
| `link` | Name of the sensor's link (a link fixed to the part). Values are measured in its frame (x, y, z) |
| `rate_hz` | Measurements per second. The physics rate (`1 / timestep`) must be a multiple of it |
| `max_range` | Measurable distance [m]. With nothing inside it, the sensor reports that it could not measure |
| `counts_per_rev` | Counts per revolution |
| `positive` | `increase` or `decrease`: whether the count goes up or down when the joint's value increases |

## outputs

Outputs that act on a part, by name, with `part`, `type`, `node`, `address` and `port` as for [sensors](#sensors). The only `type` is `gpio_output`, which records the value and does not move the part.

```yaml
outputs:
  valve:
    part: valve
    address: 1
    port: 3
    type: gpio_output
```

## switches

Push buttons operated in the browser, on only while pressed. The keys are the names of the switches (letters, digits, `_`, `-`).

| Key | Default | Description |
|---|---|---|
| `node` | Each node's own | The Zephyr node that has the connected input. Required when the [nodes](#nodes) are written by number |
| `gpio_input` | Required | The connected input, one of the node's [`gpio_inputs`](#gpio_inputs). It cannot be shared with another switch or sensor |

Their labels and keys are in the project's panel: see [Writing panel.js](panel.md).

## lamps

Lamps shown in the browser, lit while the GPIO output is active. The keys are the names of the lamps (letters, digits, `_`, `-`).

| Key | Default | Description |
|---|---|---|
| `node` | Each node's own | The Zephyr node that has the connected output. Required when the [nodes](#nodes) are written by number |
| `gpio_output` | Required | The connected output, one of the node's [`gpio_outputs`](#gpio_outputs) |

Their labels are in the project's panel: see [Writing panel.js](panel.md).

The viewer gets the state about 10 times a second, so keep a flash at 200 ms or longer.

## trace

Defaults for recording the items' motion ("Motion recording" in the viewer, `POST /api/trace`). They do not change the results of the physics.

| Key | Default | Description |
|---|---|---|
| `parts` | `[]` | List of patterns of the part names to analyze. Empty means all |
| `rate` | 100 | Recordings per second |
| `turn_deg` | 20 | Report motions that turn an item by at least this angle [°] |
| `lift` | None | Settings of the output on lifted items (`GET /api/trace/lifts`, "JSON for AI" in the viewer) |
| `lift.parts` | Required | List of patterns of the names of the parts that lift items |
| `lift.rise` | Required | Includes the items that rose by at least this height [m] |
| `lift.notes` | Empty | A description of the machine for the reader, included in the output as it is |

## display

| Key | Default | Description |
|---|---|---|
| `tolerance` | 0.00005 | How far the surfaces that the viewer draws may be from the exported meshes [m] (approximate). At startup the Backend makes meshes with fewer triangles for drawing; the physics, the magnets and the viewer's "Collision shapes" use the exported meshes. Larger is faster to draw but coarser; 0 draws the exported meshes |
| `labels` | The kinds' names | The names shown in the viewer, by kind of items (names in `items` of `phy_model.yaml`) |

```yaml
display:
  labels: {block: Block}
```
