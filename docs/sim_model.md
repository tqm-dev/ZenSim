# Writing sim_model.yaml

The simulation settings of a machine, kept in its machine folder (`samples/<name>/machine/`). They say how the physics engine treats the parts of the URDF, which device moves which part, and what items the machine handles.

- It is read by the Backend (at startup) and by the build of the Zephyr application (which generates ranges of motion and servo values). After a change, run `docker compose restart sim-backend`. If you changed a device's values or how it is mounted, rebuild the application too.
- **Do not repeat what is in the URDF**: the kinds of the parts, the joints' ranges, speeds and mimic ratios, masses, shapes and dimensions.
- Unknown keys, out-of-range values and duplicate keys are errors at startup.
- Paths are relative to this file. Units are m, kg, s and N unless stated otherwise.
- The checks and the defaults are implemented in [`sim_backend/physics_config.py`](../sim_backend/physics_config.py).

## Overview

| Section | Required | Contents |
|---|---|---|
| [`model`](#model) | Yes | The machine's URDF, and the expansion of repeated units |
| [`world`](#world) | | Physics settings |
| [`devices`](#devices) | | Motor specifications, by name |
| [`parts`](#parts) | | Settings for each part and the devices connected to it. The defaults for all parts are in `parts.defaults` |
| [`switches`](#switches) | | Switches operated from the browser |
| [`sensors`](#sensors-top-level) | | Sensors that detect items |
| [`items`](#items) | | Items (objects moved by gravity and contact). The defaults for all kinds are in `items.defaults` |
| [`magnets`](#magnets) | Depends | The machine's magnets and the settings of the magnet calculation (required when an item has a magnet; not allowed otherwise) |
| [`trace`](#trace) | | Defaults for recording the items' motion |

A minimal example:

```yaml
model:
  urdf: urdf/machine.urdf

world:
  device_motion: simulated

devices:
  servo:
    type: servo
    min_pulse_us: 500
    max_pulse_us: 2500
    max_angle: 180
    speed_dps: 600
    signal_off: hold
    model: ideal

parts:
  arm:
    actuator: {device: servo, id: 0, angle_at_zero: 90, positive: increase}
```

## model

| Key | Default | Description |
|---|---|---|
| `urdf` | Required | The machine's URDF. The meshes are referenced from the URDF |
| `display_tolerance` | 0.00005 | How far the surfaces that the viewer draws may be from the exported meshes [m] (approximate). At startup the Backend makes meshes with fewer triangles for drawing; the physics, the magnets and the viewer's "Collision shapes" use the exported meshes. Larger is faster to draw but coarser; 0 draws the exported meshes |
| `expand` | None | For a design that places the same unit in several places: at startup, expands in memory the joints that only the first unit has to all units. Write all three of the following |
| `expand.template` | | The link name of the unit that has the joints (e.g. `unit_1`). It must match the form of `copies` |
| `expand.copies` | | The form of the units' link names, with `{n}` as the number (e.g. `"unit_{n}"`) |
| `expand.prefix` | | The prefix of the expanded part names (e.g. `"u{i}_"`). `{i}` is n − the n of `template`, so the parts of `template` get 0. The viewer groups the joints by this prefix |

## world

| Key | Default | Description |
|---|---|---|
| `gravity` | `[0, 0, -9.81]` | Gravity [m/s²] |
| `device_motion` | `realtime` | How time advances for the devices (table below; an `esc` runs on simulation time in every case) |
| `mujoco` | | MuJoCo settings ([table below](#worldmujoco)) |

`device_motion`:

| Value | Behavior | Use it when |
|---|---|---|
| `simulated` | Devices run on simulation time | The Backend also advances the nodes' time (the current setup with Renode nodes) |
| `speed_limited` | Limits the motion in one step to the device's speed. When the physics falls behind, the parts catch up later | The nodes run in real time |
| `realtime` | Places parts where the devices are in real time. When the physics falls behind, parts jump and knock the items away | The physics always keeps up with real time |

### world.mujoco

The names, meanings and defaults are the same as MuJoCo's (`threads` is the size of MuJoCo's thread pool). One physics step of the Backend is `timestep` seconds. The time of the nodes (Renode) advances by the same amount at each step.

| Key | Default | Description |
|---|---|---|
| `timestep` | 0.002 | Length of one physics step [s]. Shorter is more accurate but slower. While running, "Substeps" in the viewer can divide each step further |
| `threads` | 1 | Threads for parallel collision detection and for the forces of the [magnets](#magnets). 1 is not parallel, 0 is the number of CPUs |
| `solref` | `[0.02, 1]` | Contact [time constant (s), damping ratio]. A shorter time constant is stiffer (use at least twice MuJoCo's step). A damping ratio below 1 bounces well; above 1 it bounces less but penetrates more |
| `solimp` | `[0.9, 0.95, 0.001, 0.5, 2]` | Impedance of the contact constraint [value at zero penetration, value at the width and beyond, width (m), midpoint, power]. Closer to 1 is stiffer |
| `margin` | 0 | Distance at which contacts start to be detected [m] |
| `cone` | `pyramidal` | Shape of the friction cone: `pyramidal` or `elliptic` |
| `impratio` | 1 | Ratio of frictional to normal constraint impedance. Larger values slip less |
| `solver` | `Newton` | `Newton`, `CG` or `PGS` |
| `iterations` | 100 | Maximum solver iterations |
| `ls_iterations` | 50 | Maximum line-search iterations |
| `noslip_iterations` | 0 | Iterations of the no-slip post-processing. 0 turns it off |
| `magnetic` | `[0, -0.5, 0]` | Magnetic field [G], measured by the magnetometer (`magnetometer`) |

## devices

The specifications of the motors themselves, by name. Which part a motor moves, and how, goes in [`actuator` under `parts`](#actuator). Besides `type`, every key is required for a device that a part uses.

`type: stepper` (stepper motor)

| Key | Description |
|---|---|
| `steps_per_rev` | Full steps per revolution (200 for 1.8°) |
| `disabled` | Only `hold`: keeps its position even when not energized |
| `model` | Only `ideal`: never loses steps by stalling |

`type: servo` (PWM servo)

| Key | Description |
|---|---|
| `min_pulse_us`, `max_pulse_us` | Pulse widths for 0° and `max_angle` [µs]. Outside this range the angle is that of the nearer end |
| `max_angle` | Maximum angle [°] |
| `speed_dps` | Rotation speed [°/s] |
| `signal_off` | Only `hold`: keeps its position even without a signal |
| `model` | Only `ideal`: moves at a constant speed whatever the load |

`type: esc` (brushless motor and ESC; the PWM sets the speed)

| Key | Description |
|---|---|
| `min_pulse_us`, `max_pulse_us` | Pulse widths for stop and full speed [µs]. The speed is proportional in between; outside this range it is that of the nearer end |
| `max_rpm` | Maximum speed [rpm] |
| `time_constant_ms` | Time constant of the first-order lag with which the speed follows the signal [ms] |
| `signal_off` | Only `stop`: stops without a signal |
| `model` | Only `ideal`: turns at the speed of the signal whatever the load |

`type: motor` (geared DC motor and driver; the PWM turns it in both directions)

| Key | Description |
|---|---|
| `min_pulse_us`, `max_pulse_us` | Pulse widths for full speed in the reverse and the positive direction [µs]. It stops at the center. Proportional in between; outside this range the value is that of the nearer end |
| `max_rpm` | Maximum speed without load [rpm] |
| `stall_torque` | Torque at standstill with a full-speed signal [N·m]. The torque falls as the speed approaches the one the signal asks for, and is 0 there |
| `signal_off` | Only `stop`: no signal is the same as the stop signal |
| `model` | Only `ideal` |

## parts

The keys of `parts` are patterns of part names (`*` and `?`). A part is a movable link (including the links fixed below it) or a link of the ground. Only `defaults` is not a pattern: it holds the defaults for all parts.

- The matching patterns are applied from top to bottom, and for the same key **the later one wins**. A key found in none of them comes from `parts.defaults` (wherever it is written), and failing that from the defaults below.
- A pattern that matches no part gives a warning in the startup log.

### Kinds of parts

The kind follows from the URDF. Only `belt`, `dynamic` and `jointed` are written as `type`.

| Kind | How it is decided | Keys only for this kind |
|---|---|---|
| `fixed` | A part of the ground (no movable joint) | |
| `belt` | `type: belt` on a part of the ground | `joint`, `radius` |
| `kinematic` | A part moved by a joint (without `<mimic>` in the URDF). It is moved by position, so it passes through other parts | `actuator`, `propeller` |
| `mimic` | A part that follows another joint through `<mimic>` in the URDF | `propeller` |
| `dynamic` | `type: dynamic` on a part attached to the ground by a fixed joint. The joint is removed, and the part moves freely under gravity, contact and propeller forces | `linear_damping`, `angular_damping` |
| `jointed` | `type: jointed` on a part attached by a joint to a part of the ground, a `dynamic` part or another `jointed` part. It has mass and contacts, is held only by its joint, and is moved by forces (wheels, doors, passive rollers, ...) | `actuator`, `differential`, `propeller` |

### Common keys

All of these except `extend`, `sensors` and `outputs` can be written in `parts.defaults`.

| Key | Default | Description |
|---|---|---|
| `collision` | `mesh` | How the collision shape is made (table below) |
| `friction` | 0.5 | Friction coefficient. For a pair with an item, the larger value applies |
| `concavity` | 0.05 | How finely a concave shape is split into convex pieces (CoACD's threshold). Smaller is closer to the original, with more pieces. For `collision: mesh` |
| `simplify` | None | How far the collision shape may deviate from the original [m]. Reduces the vertices of each convex piece for speed. For any `collision` but `none` |
| `extend` | None | Direction and length by which to extend the collision shape, `[x, y, z]` [m] (in the part's frame). Closes narrow gaps that items cannot pass, so that a pushed item does not slip through. The appearance does not change. Mesh parts only |
| `sensors`, `outputs` | None | [Input and output devices](#sensors-and-outputs-of-a-part) |

`collision`:

| Value | Shape |
|---|---|
| `mesh` | For each connected shape: its convex hull if it is convex, otherwise convex pieces (CoACD) |
| `hull` | The convex hull of each connected shape (hollows are filled) |
| `none` | No collision |

`<box>`, `<cylinder>` and `<sphere>` in the URDF are used as they are, except with `none`. The result of the splitting is cached, so it takes time only the first time and after a change of the shape or these settings.

### Keys of belt

| Key | Description |
|---|---|
| `joint` | The rotating joint that drives the belt. When the pattern matches several parts, a list in the order of the part names |
| `radius` | Radius of the drive pulley [m]. Belt speed = rotation speed of the joint × `radius` |

The belt's shape does not move; only the velocity of its surface carries things.

### Keys of dynamic

| Key | Default | Description |
|---|---|---|
| `linear_damping`, `angular_damping` | 0, 0 | Damping of the linear and angular velocity [1/s] |

The pattern matches the link's name in the URDF. The initial position is the one in the URDF. Mass, center of mass and inertia combine the `<inertial>` of the links of the part and of the parts it carries on joints (propellers and so on, but not `jointed` ones). The carried parts remain `kinematic` or `mimic`, move by their joints and travel with the `dynamic` part. A `dynamic` part makes contact with the ground, moving parts and items. To put it back at its initial position, use "Reset to start" in the viewer or `POST /api/bodies/reset` (the joints of `jointed` parts are reset too).

### Keys of jointed

| Key | Default | Description |
|---|---|---|
| `differential` | None | Two parts driven through a differential gear, `[part, part]`. The rotation of this part (the input shaft) is the average of the two, and each gets half the torque. All three joints must be rotating joints without a range |

What is attached to the part decides how its joint moves:

- With an `actuator` of a `servo` or `stepper`, or `<mimic>` in the URDF: the joint is held at that value.
- With an `actuator` of a `motor`: it turns by torque.
- With none of these: it moves freely by contact and weight. A joint with a range stops at its ends.

The last two are moved by forces, so they do not accept targets from `/api/joints`. A jointed part makes no contact with the parts of its own group (the `dynamic` part that carries it and the parts on it; when attached to the ground, the parts of the ground and the `jointed` parts connected by joints). For friction with other parts, the larger `friction` applies.

### propeller

Makes a part that turns on a joint a propeller. It can be written on a `kinematic` or `mimic` part carried by a `dynamic` part, and on a `jointed` part. It does not matter what turns it (`esc`, `stepper`, `motor`, mimic, ...).

| Key | Description |
|---|---|
| `rpm` | The speed at which the next two values apply [rpm] |
| `thrust` | Thrust [N]. Acts along the joint's axis, proportional to the square of the speed |
| `torque` | Torque of the air drag [N·m]. Acts against the rotation, proportional to the square of the speed |
| `positive` | `increase` or `decrease`: whether rotation that increases or decreases the joint's value pushes in the positive direction of the axis. Turning the other way pushes the other way |

The forces act on the `dynamic` part that carries the propeller (for a `jointed` part, on the part itself). When a part matches several patterns, the keys are merged (so shared values can go in a `*` pattern and `positive` with each part).

### actuator

The device that moves a `kinematic` or `jointed` part. A part can have only one.

| Key | Applies to | Description |
|---|---|---|
| `device` | All | A name in `devices` |
| `id` | All | `device_id` (an integer from 0, unique in the whole file). Use the same number as in `device-ids` of the Sim Frontend's devicetree. When the pattern matches several parts, a list in the order of the part names |
| `gear` | Stepper, rotating joint | Motor revolutions per revolution of the joint |
| `lead_mm` | Stepper, linear joint | Travel of the joint per motor revolution [mm] |
| `positive` | Stepper, servo on the joint's axis, ESC, DC motor | `increase` or `decrease`: whether a step in the positive direction (for a servo a larger angle, for an ESC or DC motor its rotation) increases or decreases the joint's value |
| `angle_at_zero` | Servo on the joint's axis | The servo's angle at joint value 0 [°]. Written together with `positive`. Only for a rotating joint with a range |
| `angle_at_lower`, `angle_at_upper` | Servo through a linkage or the like | The servo's angles at the joint's lower and upper limits [°], proportional in between. Cannot be combined with `angle_at_zero` |

An ESC (on a `kinematic` part) and a DC motor (on a `jointed` part) go on a rotating joint without a range (`continuous`). For a servo, the whole range of motion must fit within the servo's 0 to `max_angle`.

### sensors and outputs of a part

These assign the Sim Frontend's input and output devices to a part. Both are lists whose elements have `id` (written as in `actuator`), `type` and `model`.

| Key | `type` | `model` | Behavior |
|---|---|---|---|
| `sensors` | `hall`, `gpio_input` | `dummy` | Ignores the part's position and takes the value set by the test API `POST /api/dummy_sensors/{device_id}` |
| `sensors` | `gpio_input` | `wired` | Follows the ON/OFF state of the connected switch (`switches`) or sensor (top-level `sensors`) |
| `sensors` | `imu` | `ideal` | Measures the part's motion: angular velocity and specific force (acceleration − gravity; 1 g upward at rest) |
| `sensors` | `optical_flow` | `ideal` | Measures the part's motion: the distance along the link's −z and the ground velocity along x and y |
| `sensors` | `magnetometer` | `ideal` | Measures the magnetic field at the part (`magnetic` in `world.mujoco`) |
| `sensors` | `encoder` | `ideal` | Measures the angle of the joint that turns the part, in counts. It starts from 0 when the Sim Frontend connects |
| `outputs` | `gpio_output` | `dummy` | Only records the value and does not move the part |

```yaml
parts:
  stopper_sensor:
    sensors:
      - {id: 21, type: gpio_input, model: wired}
```

`imu`, `optical_flow`, `magnetometer` and `encoder` also take the following keys. Except for `encoder`, values are measured in the frame of the sensor's link (x, y, z).

| Key | Applies to | Description |
|---|---|---|
| `link` | All but `encoder` | Name of the sensor's link (a link fixed to the part) |
| `rate_hz` | All | Measurements per second. The physics rate (`1 / timestep`) must be a multiple of it |
| `max_range` | `optical_flow` | Measurable distance [m]. With nothing inside it, the sensor reports that it could not measure |
| `counts_per_rev` | `encoder` | Counts per revolution |
| `positive` | `encoder` | `increase` or `decrease`: whether the count goes up or down when the joint's value increases |

## switches

Push buttons shown in the browser, on only while pressed. The keys are the names of the switches (letters, digits, `_`, `-`).

| Key | Default | Description |
|---|---|---|
| `gpio` | Required | The `id` of the connected `gpio_input` (`model: wired`). It cannot be shared with another switch or sensor |
| `label` | The name | The name shown in the viewer |
| `key` | None | The keyboard key that presses it ([KeyboardEvent.code](https://developer.mozilla.org/docs/Web/API/KeyboardEvent/code), e.g. `ArrowLeft`) |

## sensors (top level)

Sensors that detect items by contact or distance. The `sensors` inside `parts` are the Sim Frontend's input devices; these say what is detected and when, and `gpio` connects the two. The keys are the names of the sensors (letters, digits, `_`, `-`).

| Key | Default | Description |
|---|---|---|
| `part` | Required | Name of the part whose surface detects (no patterns). It needs a collision shape |
| `type` | Required | `contact` (pressed) or `proximity` (close). Decided by the threshold alone |
| `min_force` | Required for `contact` | On when pressed with at least this force [N] |
| `range` | Required for `proximity` | On when the distance between the surfaces is within this [m] |
| `detects` | All kinds | List of the kinds of items to detect (names in `items`) |
| `hold_ms` | 0 | How long it stays on after the detection ends [ms]. Keeps short hits from being missed and chatter from being counted repeatedly |
| `gpio` | Required | The `id` of the connected `gpio_input` (`model: wired`) |

## items

The items the machine handles. They move by gravity and contact, and are added with "Drop" in the viewer or `POST /api/items`. The keys are the names of the kinds (letters, digits, `_`, `-`). Only `defaults` is not a kind: it holds the defaults for all kinds (what a kind says itself wins).

`items.defaults` can hold `collision`, `round_radius`, `remove_below`, `friction`, `linear_damping` and `angular_damping`. `parts.defaults` does not apply to items.

```yaml
items:
  defaults:
    friction: 0.4
  block:
    urdf: urdf/block.urdf
    max: 10
    collision: box
    drop: {center: [0, 0, 0.2], grid: [2, 2], gap: 0.004, face: up}
```

| Key | Default | Description |
|---|---|---|
| `urdf` | Required | The item's URDF (one rigid body). Mass, center of mass and inertia come from it |
| `max` | Required | The most that can exist at the same time |
| `drop` | Required | Where they are dropped (table below) |
| `label` | The name | The name shown in the viewer |
| `collision` | `round_box` | The collision shape (table below) |
| `round_radius` | Required for `round_box` | Radius of the rounded corners [m] |
| `links` | None | `collision` for patterns of link names. `none` leaves out that link's shape (e.g. an embedded magnet) |
| `remove_below` | None | Removes an item whose center falls below this height [m]. Without it, items are never removed |
| `friction` | 0.5 | The same as for parts |
| `linear_damping`, `angular_damping` | 0, 0 | Damping of the linear and angular velocity [1/s] |
| `magnet` | None | The item's magnet (the magnet keys of [`magnets`](#magnets), and the magnet's link name `link`). `none` means there is a magnet but its force is not calculated |

`collision` of `items`:

| Value | Shape |
|---|---|
| `round_box` | The mesh's bounding box with rounded corners |
| `box` | The mesh's bounding box |
| `sphere` | A sphere. The mesh's points must lie on one sphere |
| `hull` | The convex hull of each connected shape of the mesh. Slow with many vertices |

`drop` (all required):

| Key | Description |
|---|---|
| `center` | Center of the first layer, `[x, y, z]` [m]. If there are items already, new ones are stacked above them |
| `grid` | Number of items per layer, `[nx, ny]` |
| `gap` | Gap between items [m] |
| `face` | Orientation: `up` (+Z up), `down` or `random` (which side is up is random too) |

## magnets

The magnetic force is approximated by the forces between point magnetic charges on the end faces. Positions, axes and dimensions come from the URDF's meshes. The reaction of the items on the machine is not calculated.

The force is calculated by a MuJoCo plugin, `zensim.magnets` ([magnets.cc](../sim_backend/physics/magnets_plugin/magnets.cc)), which is built into the Backend's image. Each magnet is a site of the MuJoCo model. The MJCF of `GET /api/mjcf` has the magnets too, so opening it needs the plugin: with g++ and MuJoCo installed, `sim_backend/physics/magnets_plugin/install.sh` adds it to the MuJoCo of `python`. `GET /api/mjcf?magnets=false` gives an MJCF without the magnetic force, for a MuJoCo without the plugin.

| Key | Description |
|---|---|
| `softening` | Added to the square of the distance between two points [m²]. Keeps the force from diverging when they are close |
| `max_force` | Upper limit of the force of one pair, as a multiple of the item's weight, or `none` (no limit) |
| `machine` | The machine's magnets: the magnet keys below for patterns of link names. `{}` if there are none |

All three are required. The magnet keys (shared by each magnet of `machine` and `items.<kind>.magnet`):

| Key | Description |
|---|---|
| `grade` | Grade: `N30`, `N33`, `N35`, `N38`, `N40`, `N42`, `N45`, `N48`, `N50` or `N52` |
| `north` | Direction of the north pole, `[x, y, z]`, along the magnet's axis. In world coordinates with all joints at 0 for the machine, and in the item's frame for an item |
| `range` | Distance within which the force is calculated [m] (between the magnets' centers). Between items, the larger one applies |
| `ring` | Cylindrical magnet: points per circle (3 or more) |
| `rings` | Cylindrical magnet: number of circles (default 1). With 2 or more they cover the whole end face, and the force at short distances is accurate |
| `grid` | Rectangular magnet: points per side of the end face (2 or more) |

Write only one of `ring` and `grid`, the one that fits the magnet's shape.

```yaml
magnets:
  softening: 2.0e-7
  max_force: none
  machine:
    "*_lifter_magnet": {grade: N35, north: [0, 0, 1], ring: 12, rings: 4, range: 0.04}
```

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
