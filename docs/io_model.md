# Writing io_model.yaml

The settings of a machine that do not bear on the physics: the inputs and outputs of the Sim Frontend besides the motors, what turns the inputs on and off and what the outputs light, the recording of the items' motion, and the display. How the physics treats the parts, and the motors, are in [`phy_model.yaml`](phy_model.md).

- It goes next to `phy_model.yaml` in the machine folder (`samples/<name>/machine/io_model.yaml`). It is optional: without it the machine has no sensors, buttons and so on.
- It is read by the Backend at startup. After a change, run `docker compose restart sim-backend`.
- Unknown keys, out-of-range values and duplicate keys are errors at startup.
- Units are SI unless the key's name has another (`_ms`, `_deg`).
- `device_id` is an integer from 0, unique in this file and `phy_model.yaml` together. Use the same number as in `device-ids` of the Sim Frontend's devicetree.
- The checks and the defaults are implemented in [`sim_backend/io_config.py`](../sim_backend/io_config.py).

## Overview

| Section | Contents |
|---|---|
| [`gpio_inputs`](#gpio_inputs) | The GPIO inputs that a switch or a sensor can turn on and off |
| [`gpio_outputs`](#gpio_outputs) | The GPIO outputs that a lamp can show |
| [`sensors`](#sensors) | Sensors: of items touching or near a part, and of the parts' motion |
| [`outputs`](#outputs) | GPIO outputs that act on the parts |
| [`switches`](#switches) | Switches operated from the browser |
| [`lamps`](#lamps) | Lamps shown in the browser |
| [`trace`](#trace) | Defaults for recording the items' motion |
| [`display`](#display) | The display in the viewer |

An example:

```yaml
gpio_inputs:
  button_start: 10
  stopper_sensor: 11
gpio_outputs:
  lamp_ready: 12

sensors:
  stopper:
    part: stopper_sensor
    gpio_input: stopper_sensor
    type: contact
    params:
      min_force: 0.2
  imu:
    part: body
    id: 2
    type: imu
    params:
      link: imu
      rate_hz: 500

switches:
  start: {label: Start, key: KeyS, gpio_input: button_start}

lamps:
  ready: {label: Ready, gpio_output: lamp_ready}
```

## gpio_inputs

The application's GPIO inputs: `device_id`s by name (letters, digits, `_`, `-`). Use the names of the nodes in the devicetree, so that the two are easy to compare. The inputs exist whatever is connected to them. A switch or a sensor refers to one by its name in `gpio_input`; a name that is not here is an error, and an input with nothing connected gives a warning in the startup log.

## gpio_outputs

The application's GPIO outputs: `device_id`s by name, likewise. A [lamp](#lamps) refers to one by its name in `gpio_output`. An output that acts on a part goes in [`outputs`](#outputs).

## sensors

The keys are the names of the sensors (letters, digits, `_`, `-`). The type decides what `params` takes and how the sensor reaches the application.

| Key | Description |
|---|---|
| `part` | Name of the part the sensor is on |
| `type` | The type of the sensor (tables below) |
| `params` | The settings that only this type takes. Left out for a type that has none |
| `gpio_input` | `contact` and `proximity`: the connected input, one of [`gpio_inputs`](#gpio_inputs). It cannot be shared with another switch or sensor |
| `model` | The other types: how the sensor is simulated. Can be left out: each type has only one so far (table below) |
| `id` | The other types: `device_id`; the sensor is a device itself. When `part` is a pattern (`*` and `?`) that matches several parts, a list in the order of the part names. A `part` that matches no part gives a warning in the startup log |

`contact` and `proximity` detect items with the surface of the part, which needs a collision shape. They turn the GPIO input on and off, decided by the threshold alone. `part` is the name of one part.

| `type` | `params` | Default | Description |
|---|---|---|---|
| `contact` | `min_force` | Required | On when an item presses the part with at least this force [N] |
| `proximity` | `range` | Required | On when the distance between the surfaces of an item and the part is within this [m] |
| Both | `detects` | All kinds | List of the kinds of items to detect (names in `items` of `phy_model.yaml`) |
| | `hold_ms` | 0 | How long it stays on after the detection ends [ms]. Keeps short hits from being missed and chatter from being counted repeatedly |

The other types:

| `type` | `model` | `params` (all required) | Behavior |
|---|---|---|---|
| `imu` | `ideal` | `link`, `rate_hz` | Measures the part's motion: angular velocity and specific force (acceleration − gravity; 1 g upward at rest) |
| `optical_flow` | `ideal` | `link`, `rate_hz`, `max_range` | Measures the part's motion: the distance along the link's −z and the ground velocity along x and y |
| `magnetometer` | `ideal` | `link`, `rate_hz` | Measures the magnetic field at the part (`magnetic` in `world.mujoco` of `phy_model.yaml`) |
| `encoder` | `ideal` | `rate_hz`, `counts_per_rev`, `positive` | Measures the angle of the joint that turns the part, in counts. It starts from 0 when the Sim Frontend connects |
| `hall`, `gpio_input` | `dummy` | None | Ignores the part's position and takes the value set by the test API `POST /api/dummy_sensors/{device_id}` |

| `params` | Description |
|---|---|
| `link` | Name of the sensor's link (a link fixed to the part). Values are measured in its frame (x, y, z) |
| `rate_hz` | Measurements per second. The physics rate (`1 / timestep`) must be a multiple of it |
| `max_range` | Measurable distance [m]. With nothing inside it, the sensor reports that it could not measure |
| `counts_per_rev` | Counts per revolution |
| `positive` | `increase` or `decrease`: whether the count goes up or down when the joint's value increases |

## outputs

Outputs that act on a part, by name, with `part`, `type`, `model` and `id` as for [sensors](#sensors). The only `type` is `gpio_output` and the only `model` is `dummy` (can be left out), which records the value and does not move the part.

```yaml
outputs:
  valve:
    part: valve
    id: 24
    type: gpio_output
```

## switches

Push buttons shown in the browser, on only while pressed. The keys are the names of the switches (letters, digits, `_`, `-`).

| Key | Default | Description |
|---|---|---|
| `gpio_input` | Required | The connected input, one of [`gpio_inputs`](#gpio_inputs). It cannot be shared with another switch or sensor |
| `label` | The name | The name shown in the viewer |
| `key` | None | The keyboard key that presses it ([KeyboardEvent.code](https://developer.mozilla.org/docs/Web/API/KeyboardEvent/code), e.g. `ArrowLeft`) |

## lamps

Lamps shown in the browser, lit while the GPIO output is active. The keys are the names of the lamps (letters, digits, `_`, `-`).

| Key | Default | Description |
|---|---|---|
| `gpio_output` | Required | The connected output, one of [`gpio_outputs`](#gpio_outputs) |
| `label` | The name | The name shown in the viewer |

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
