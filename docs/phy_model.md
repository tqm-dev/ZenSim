# Writing phy_model.yaml

The physics settings of a machine, kept in its machine folder (`samples/<name>/machine/`). They say what the URDF cannot: how the physics engine treats the parts, which motor moves which part, and what items the machine handles.

What does not bear on the physics (sensors, GPIO, buttons, recording, display) goes in `io_model.yaml` next to it: see [Writing io_model.yaml](io_model.md).

- It is read by the Backend (at startup) and by the build of the Zephyr application (which generates ranges of motion and servo values). After a change, run `docker compose restart sim-backend`. If you changed a device's values or how it is mounted, rebuild the application too.
- **Do not repeat what is in the URDF**: the joints' ranges, speeds and mimic ratios, masses, shapes and dimensions. The exception is the parts' `type`, which is written and checked against the URDF.
- What a thing has whatever its type is written directly; **the settings that only its `type` takes go in `params`** (`devices`, `actuator` and `parts`).
- Unknown keys, out-of-range values and duplicate keys are errors at startup.
- Paths are relative to this file. Units are SI (m, kg, s, N, N·m) unless the key's name has another (`_deg`, `_mm`, `_us`, `_ms`, `_dps`, `rpm`). `world.mujoco` uses MuJoCo's.
- The checks and the defaults are implemented in [`sim_backend/physics_config.py`](../sim_backend/physics_config.py).

## Overview

| Section | Required | Contents |
|---|---|---|
| [`model`](#model) | Yes | The machine's URDF, and how many units there are of it |
| [`world`](#world) | | Physics settings |
| [`devices`](#devices) | | Motor specifications, by name |
| [`parts`](#parts) | | Settings for each part and the motor that moves it. The defaults for all parts are in `parts.defaults` |
| [`items`](#items) | | Items (objects moved by gravity and contact). The defaults for all kinds are in `items.defaults` |
| [`magnets`](#magnets) | Depends | The machine's magnets and the settings of the magnet calculation (required when an item has a magnet; not allowed otherwise) |

A minimal example:

```yaml
model:
  urdf: urdf/machine.urdf

world:
  device_motion: simulated

devices:
  servo:
    type: servo
    params:
      min_pulse_us: 500
      max_pulse_us: 2500
      max_angle_deg: 180
      speed_dps: 600

parts:
  base:
    type: fixed
  arm:
    type: kinematic
    actuator:
      device: servo
      id: 0
      positive: increase
      params:
        angle_at_zero_deg: 90
```

## model

| Key | Default | Description |
|---|---|---|
| `urdf` | Required | The machine's URDF. The meshes are referenced from the URDF |
| `units` | None | Several of the same unit, each run by a Zephyr node of its own ([below](#modelunits)) |
| `expand` | None | The same as `units` with `copies` (write `template`, `copies` and `prefix`), but the other settings are written for all the units: the patterns match the parts' names as they are, and `id` is a list with one for each unit |

### model.units

The settings in this file and in `io_model.yaml` are written **for the first unit only**, and hold for each. Write `template`, `prefix` and either `places` or `copies`.

| Key | Description |
|---|---|
| `template` | The link name of the unit. For `copies`, of the one that has the joints |
| `places` | For a design that has the unit once: where each unit stands [m], `[x, y, z]` from where the design has it, one for each unit. The headings are the same. The unit must be on the ground (`template` and all it carries is copied) |
| `copies` | For a design that has all the units, with the joints in the first only: the form of their link names, with `{n}` as the number (e.g. `"unit_{n}"`). Their number, places and headings come from the URDF |
| `prefix` | The prefix of the names of the units' parts (e.g. `"u{i}_"`), `{i}` from 0. The first unit's parts keep their names. The viewer groups the joints by it |

```yaml
model:
  urdf: urdf/drone/drone.urdf
  units:
    template: drone
    places:
      - [0, 0, 0]
      - [0, 1, 0]
    prefix: "u{i}_"
```

- **Parts**: a pattern in `parts` that matches a part of the first unit is for that of each unit. To change one of another unit only, add its own name (`u1_propeller_fr`).
- **Device ids**: write the first unit's, below 100. The next unit has them + 100, the one after it + 200 and so on. In the devicetree write the same ids, with `each-unit` in the `zen,sim-backend` node (`first-unit-only` for a device of the machine as a whole, which the first node has).
- **Sensors, GPIO, switches, lamps** (`io_model.yaml`): each unit has its own. The names of the others have the prefix (`u1_start`).
- **Nodes**: `run_nodes.sh units` in the application's `scripts/run_nodes.sh` starts as many as there are units. All run the same build: a change of the number needs no build, only a restart of `sim-backend` and `renode-sim`. Set `CONFIG_ZEN_SIM_FRONTEND_IPV4_FROM_MAC=y`, for each node to find its unit.
- **UDP**: when the nodes have a UDP port (`run_nodes.sh units <port>`), node 1 is at `127.0.0.1:5010` of this computer, node 2 at 5011 and so on, up to eight (`NODE_UDP_PORTS`, default `5010-5017`).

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

The specifications of the motors themselves, by name. Which part a motor moves, and how, goes in [`actuator` under `parts`](#actuator). Except for `model`, `disabled` and `signal_off`, every key is required for a device that a part uses.

| Key | Description |
|---|---|
| `type` | `stepper`, `servo`, `esc` or `motor` |
| `model` | Can be left out. Only `ideal` (what it leaves out is given with each type) |
| `params` | The settings of that type (tables below) |

`type: stepper` (stepper motor). `ideal`: never loses steps by stalling

| `params` | Description |
|---|---|
| `steps_per_rev` | Full steps per revolution (200 for 1.8°) |
| `disabled` | Can be left out. Only `hold`: keeps its position even when not energized |

`type: servo` (PWM servo). `ideal`: moves at a constant speed whatever the load

| `params` | Description |
|---|---|
| `min_pulse_us`, `max_pulse_us` | Pulse widths for 0° and `max_angle_deg` [µs]. Outside this range the angle is that of the nearer end |
| `max_angle_deg` | Maximum angle [°] |
| `speed_dps` | Rotation speed [°/s] |
| `signal_off` | Can be left out. Only `hold`: keeps its position even without a signal |

`type: esc` (brushless motor and ESC; the PWM sets the speed). `ideal`: turns at the speed of the signal whatever the load

| `params` | Description |
|---|---|
| `min_pulse_us`, `max_pulse_us` | Pulse widths for stop and full speed [µs]. The speed is proportional in between; outside this range it is that of the nearer end |
| `max_rpm` | Maximum speed [rpm] |
| `time_constant_ms` | Time constant of the first-order lag with which the speed follows the signal [ms] |
| `signal_off` | Can be left out. Only `stop`: stops without a signal |

`type: motor` (geared DC motor and driver; the PWM turns it in both directions)

| `params` | Description |
|---|---|
| `min_pulse_us`, `max_pulse_us` | Pulse widths for full speed in the reverse and the positive direction [µs]. It stops at the center. Proportional in between; outside this range the value is that of the nearer end |
| `max_rpm` | Maximum speed without load [rpm] |
| `stall_torque` | Torque at standstill with a full-speed signal [N·m]. The torque falls as the speed approaches the one the signal asks for, and is 0 there |
| `signal_off` | Can be left out. Only `stop`: no signal is the same as the stop signal |

## parts

The keys of `parts` are patterns of part names (`*` and `?`). A part is a movable link (including the links fixed below it) or a link of the ground. Only `defaults` is not a pattern: it holds the defaults for all parts.

- The matching patterns are applied from top to bottom, and for the same key **the later one wins**. A key found in none of them comes from `parts.defaults` (wherever it is written), and failing that from the defaults below.
- A pattern that matches no part gives a warning in the startup log.

### Kinds of parts

Every part has a `type`, written in a pattern that it matches; `params` goes in the same pattern as `type`. The startup stops with an error that lists every part

- without a `type`, or
- whose `type` does not match the joint that holds it in the URDF:

| In the URDF | `type` |
|---|---|
| No movable joint | `fixed`, `belt` or `dynamic` |
| A movable joint without `<mimic>` | `kinematic` or `jointed` |
| A movable joint with `<mimic>` | `mimic` or `jointed` |
| A `floating` joint | `dynamic` |

Different types for one part, from two patterns, are an error too. When you add a part to the design, or change its joint, change its `type` here as well.

| `type` | The part | `params` | Other keys of this type |
|---|---|---|---|
| `fixed` | A part of the ground (no movable joint) | | |
| `belt` | A part of the ground whose surface runs, driven by a joint | `joint`, `radius` | |
| `kinematic` | A part moved by a joint (without `<mimic>` in the URDF). It is moved by position, so it passes through other parts | | `actuator`, `propeller` |
| `mimic` | A part that follows another joint through `<mimic>` in the URDF | | `propeller` |
| `dynamic` | A part attached to the ground by a fixed joint. The joint is removed, and the part moves freely under gravity, contact and propeller forces | `linear_damping`, `angular_damping` | |
| `jointed` | A part attached by a joint to a part of the ground, a `dynamic` part or another `jointed` part. It has mass and contacts, is held only by its joint, and is moved by forces (wheels, doors, passive rollers, ...) | `differential` | `actuator`, `propeller` |

### Common keys

All of these except `extend` can be written in `parts.defaults`.

| Key | Default | Description |
|---|---|---|
| `collision` | `mesh` | How the collision shape is made (table below) |
| `friction` | 0.5 | Friction coefficient. For a pair with an item, the larger value applies |
| `concavity` | 0.05 | How finely a concave shape is split into convex pieces (CoACD's threshold). Smaller is closer to the original, with more pieces. For `collision: mesh` |
| `simplify` | None | How far the collision shape may deviate from the original [m]. Reduces the vertices of each convex piece for speed. For any `collision` but `none` |
| `extend` | None | Direction and length by which to extend the collision shape, `[x, y, z]` [m] (in the part's frame). Closes narrow gaps that items cannot pass, so that a pushed item does not slip through. The appearance does not change. Mesh parts only |

`collision`:

| Value | Shape |
|---|---|
| `mesh` | For each connected shape: its convex hull if it is convex, otherwise convex pieces (CoACD) |
| `hull` | The convex hull of each connected shape (hollows are filled) |
| `none` | No collision |

`<box>`, `<cylinder>` and `<sphere>` in the URDF are used as they are, except with `none`. The result of the splitting is cached, so it takes time only the first time and after a change of the shape or these settings.

### params of belt

| Key | Description |
|---|---|
| `joint` | The rotating joint that drives the belt. When the pattern matches several parts, a list in the order of the part names |
| `radius` | Radius of the drive pulley [m]. Belt speed = rotation speed of the joint × `radius` |

The belt's shape does not move; only the velocity of its surface carries things.

### params of dynamic

| Key | Default | Description |
|---|---|---|
| `linear_damping`, `angular_damping` | 0, 0 | Damping of the linear and angular velocity [1/s] |

The pattern matches the link's name in the URDF. The initial position is the one in the URDF. Mass, center of mass and inertia combine the `<inertial>` of the links of the part and of the parts it carries on joints (propellers and so on, but not `jointed` ones). The carried parts remain `kinematic` or `mimic`, move by their joints and travel with the `dynamic` part. A `dynamic` part makes contact with the ground, moving parts and items. To put it back at its initial position, use "Reset to start" in the viewer or `POST /api/bodies/reset` (the joints of `jointed` parts are reset too).

### params of jointed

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
| `rotation` | `ccw` or `cw`: which way the blades are made to turn, seen from the side the propeller pushes toward. Turning the other way pushes the other way. A `ccw` propeller pushes in the positive direction of the joint's axis when the joint's value increases. Which way the motor turns it is `positive` in `actuator` |

The forces act on the `dynamic` part that carries the propeller (for a `jointed` part, on the part itself). When a part matches several patterns, the keys are merged (so shared values can go in a `*` pattern and `rotation` with each part).

### actuator

The device that moves a `kinematic` or `jointed` part. A part can have only one.

| Key | Description |
|---|---|
| `device` | A name in `devices`. Its type decides what `params` takes |
| `id` | `device_id` (an integer from 0, unique in this file and `io_model.yaml` together). Use the same number as in `device-ids` of the Sim Frontend's devicetree. When the pattern matches several parts, a list in the order of the part names |
| `positive` | `increase` or `decrease`: whether a step in the positive direction (for a servo a larger angle, for an ESC or DC motor its rotation) increases or decreases the joint's value. Left out for a servo with `angle_at_lower_deg` and `angle_at_upper_deg` |
| `params` | What only that type of device takes (table below). None for an ESC and a DC motor |

| Device's type | `params` | Description |
|---|---|---|
| `stepper` | `gear` | On a rotating joint: motor revolutions per revolution of the joint |
| | `lead_mm` | On a linear joint: travel of the joint per motor revolution [mm] |
| `servo` | `angle_at_zero_deg` | On the joint's axis: the servo's angle at joint value 0 [°]. Written together with `positive`. Only for a rotating joint with a range |
| | `angle_at_lower_deg`, `angle_at_upper_deg` | Through a linkage or the like: the servo's angles at the joint's lower and upper limits [°], proportional in between. Cannot be combined with `angle_at_zero_deg` |

An ESC (on a `kinematic` part) and a DC motor (on a `jointed` part) go on a rotating joint without a range (`continuous`). For a servo, the whole range of motion must fit within the servo's 0 to `max_angle_deg`.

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
    "*_lifter_magnet":
      grade: N35
      north: [0, 0, 1]
      ring: 12
      rings: 4
      range: 0.04
```
