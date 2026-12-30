# Writing io_model.yaml

The settings of a machine that do not bear on the physics: the inputs and outputs of the Sim Frontend besides the motors, what turns the inputs on and off and what the outputs light, the recording of the items' motion, and the display. How the physics treats the parts, and the motors, are in [`phy_model.yaml`](phy_model.md).

- It goes next to `phy_model.yaml` in the machine folder (`samples/<name>/machine/io_model.yaml`). It is optional: without it the machine has no sensors, buttons and so on.
- It is read by the Backend at startup. After a change, run `docker compose restart sim-backend`.
- Unknown keys, out-of-range values and duplicate keys are errors at startup.
- `device_id` is an integer from 0, unique in this file and `phy_model.yaml` together. Use the same number as in `device-ids` of the Sim Frontend's devicetree.
- The checks and the defaults are implemented in [`sim_backend/io_config.py`](../sim_backend/io_config.py).

## Overview

| Section | Contents |
|---|---|
| [`gpio_inputs`](#gpio_inputs) | The GPIO inputs that a switch or a detector can turn on and off |
| [`gpio_outputs`](#gpio_outputs) | The GPIO outputs that a lamp can show |
| [`sensors`](#sensors) | Sensors of the parts |
| [`outputs`](#outputs) | GPIO outputs that act on the parts |
| [`switches`](#switches) | Switches operated from the browser |
| [`detectors`](#detectors) | Parts that detect items |
| [`lamps`](#lamps) | Lamps shown in the browser |
| [`trace`](#trace) | Defaults for recording the items' motion |
| [`display`](#display) | The display in the viewer |

An example:

```yaml
gpio_inputs: [10, 11]
gpio_outputs: [12]

sensors:
  body:
    - {id: 2, type: imu, model: ideal, link: imu, rate_hz: 500}

switches:
  start: {label: Start, key: KeyS, gpio_input: 10}

detectors:
  stopper: {part: stopper_sensor, type: contact, min_force: 0.2, gpio_input: 11}

lamps:
  ready: {label: Ready, gpio_output: 12}
```

## gpio_inputs

A list of `device_id`s: the application's GPIO inputs. They exist whatever is connected to them. A switch or a detector refers to one by its number in `gpio_input`; a number that is not in the list is an error, and an input with nothing connected gives a warning in the startup log.

## gpio_outputs

A list of `device_id`s: the application's GPIO outputs, likewise. A [lamp](#lamps) refers to one by its number in `gpio_output`. An output that acts on a part goes in [`outputs`](#outputs).

## sensors

The keys are patterns of part names (`*` and `?`), as in `parts` of `phy_model.yaml`; each has a list of sensors with `id`, `type` and `model`. When the pattern matches several parts, `id` is a list in the order of the part names. A pattern that matches no part gives a warning in the startup log.

| `type` | `model` | Behavior |
|---|---|---|
| `hall`, `gpio_input` | `dummy` | Ignores the part's position and takes the value set by the test API `POST /api/dummy_sensors/{device_id}` |
| `imu` | `ideal` | Measures the part's motion: angular velocity and specific force (acceleration − gravity; 1 g upward at rest) |
| `optical_flow` | `ideal` | Measures the part's motion: the distance along the link's −z and the ground velocity along x and y |
| `magnetometer` | `ideal` | Measures the magnetic field at the part (`magnetic` in `world.mujoco` of `phy_model.yaml`) |
| `encoder` | `ideal` | Measures the angle of the joint that turns the part, in counts. It starts from 0 when the Sim Frontend connects |

`imu`, `optical_flow`, `magnetometer` and `encoder` also take the following keys. Except for `encoder`, values are measured in the frame of the sensor's link (x, y, z).

| Key | Applies to | Description |
|---|---|---|
| `link` | All but `encoder` | Name of the sensor's link (a link fixed to the part) |
| `rate_hz` | All | Measurements per second. The physics rate (`1 / timestep`) must be a multiple of it |
| `max_range` | `optical_flow` | Measurable distance [m]. With nothing inside it, the sensor reports that it could not measure |
| `counts_per_rev` | `encoder` | Counts per revolution |
| `positive` | `encoder` | `increase` or `decrease`: whether the count goes up or down when the joint's value increases |

## outputs

Written as `sensors`. The only `type` is `gpio_output` and the only `model` is `dummy`, which records the value and does not move the part.

```yaml
outputs:
  valve:
    - {id: 24, type: gpio_output, model: dummy}
```

## switches

Push buttons shown in the browser, on only while pressed. The keys are the names of the switches (letters, digits, `_`, `-`).

| Key | Default | Description |
|---|---|---|
| `gpio_input` | Required | The connected input, one of [`gpio_inputs`](#gpio_inputs). It cannot be shared with another switch or detector |
| `label` | The name | The name shown in the viewer |
| `key` | None | The keyboard key that presses it ([KeyboardEvent.code](https://developer.mozilla.org/docs/Web/API/KeyboardEvent/code), e.g. `ArrowLeft`) |

## detectors

Parts that detect items by contact or distance. The keys are the names of the detectors (letters, digits, `_`, `-`).

| Key | Default | Description |
|---|---|---|
| `part` | Required | Name of the part whose surface detects (no patterns). It needs a collision shape |
| `type` | Required | `contact` (pressed) or `proximity` (close). Decided by the threshold alone |
| `min_force` | Required for `contact` | On when pressed with at least this force [N] |
| `range` | Required for `proximity` | On when the distance between the surfaces is within this [m] |
| `detects` | All kinds | List of the kinds of items to detect (names in `items` of `phy_model.yaml`) |
| `hold_ms` | 0 | How long it stays on after the detection ends [ms]. Keeps short hits from being missed and chatter from being counted repeatedly |
| `gpio_input` | Required | The connected input, one of [`gpio_inputs`](#gpio_inputs). It cannot be shared with another switch or detector |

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
