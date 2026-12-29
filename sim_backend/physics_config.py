# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 Takuma Hayashi
#
# This file is part of ZenSim.
#
# This program is free software: you can redistribute it and/or modify it under the terms of the GNU Affero
# General Public License as published by the Free Software Foundation; either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
# implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero General Public
# License for more details.
#
# You should have received a copy of the GNU Affero General Public License along with this program. If not, see
# <https://www.gnu.org/licenses/>.

"""The simulation's model (sim_model.yaml): how the physics world (MuJoCo) treats each part
of the URDF, and the devices (abstract_device) that move the parts.

A part is an object of the scene: a moving link (with the fixed links below it) or a
ground link. The file gives settings by part name pattern (fnmatch: * and ?); every
pattern that matches a part applies, in the file's order, a later one over an earlier
one, on top of `parts.defaults`. `defaults` is no pattern.

    world:
      gravity: [0, 0, -9.81]     # m/s2
      device_motion: realtime    # the devices' time, and how their parts move when the physics is
                                 # slower than real time (DEVICE_MOTIONS)
      mujoco:                    # MuJoCo's settings (MUJOCO, its defaults)
        timestep: 0.002          # s: the physics step
        solver: Newton           # Newton | CG | PGS
        cone: pyramidal          # pyramidal | elliptic friction cones
        impratio: 1              # friction to normal constraint stiffness
        iterations: 100
        ls_iterations: 50
        noslip_iterations: 0
        solref: [0.02, 1]        # contacts: time constant (s, at least twice the step), damping ratio
        solimp: [0.9, 0.95, 0.001, 0.5, 2]
        margin: 0.0              # m: contacts found this far apart
        magnetic: [0, -0.5, 0]   # G: the magnetic field, for the magnetometers
        threads: 1               # worker threads of MuJoCo's thread pool (collision detection,
                                 # in parallel; the constraint solver stays on one thread),
                                 # and how many threads work out the magnets' forces.
                                 # 1: no pool; 0: one per CPU (os.cpu_count())
    parts:
      defaults:                  # every part's, unless a pattern says otherwise (PART_DEFAULT_KEYS)
        collision: mesh          # see COLLISIONS
        friction: 0.5
      turntable:
        actuator: {...}          # a kinematic part (the URDF says so): placed by its joint's value

A part's type says which settings it takes (PART_TYPES, over the settings every part takes,
PART_COMMON_KEYS). The URDF gives it: what the URDF says is not written again here (fixed,
kinematic and mimic are not written; only belt, dynamic and jointed, which the URDF does not say,
are, as `type: belt`):
  fixed        a ground part (no moving joint)
  belt         a ground part whose surface a joint runs (MuJoCo's geom surfacevel). The part keeps
               its place and shape; its contacts carry
               what lies on it as a belt around pulleys would (the loop is the outline of the part's
               mesh across the joint's axis):
                 joint: the moving joint that drives it, or, for a pattern several parts match, a
                        list of them in the order of the parts' names (revolute or continuous)
                 radius: m, the belt's speed is the joint's turning rate × this (the drive
                         pulley's radius); the joint turning positive runs the loop the same way
                         round its axis
               Each convex piece of the part's collision gets the motion (a velocity and
               a turn about the joint's axis) that fits the loop's run over the piece best: a
               straight run's piece runs straight, a piece round a pulley turns about it.
  kinematic    a moving part whose joint has no URDF <mimic>: placed by its joint's value, which
               a device (actuator) or a target (POST /api/joints, at the URDF's <limit velocity>
               within MAX_LINEAR / MAX_ANGULAR) moves (no contact with the ground and the other
               moving parts stops it):
                 actuator (below)
  mimic        a moving part whose joint has a URDF <mimic> (it follows another joint, as a rack
               its pinion): its value is the leader's × multiplier + offset, within its own
               limits (linear: no backlash, no cam profile). No actuator, no target; its leader
               is a kinematic joint
  dynamic      a part of the machine that nothing holds: gravity, contacts and the thrust of the
               propellers on it move it. Its mass, centre of mass and inertia are the
               URDF's (the links of the part and of the parts on it). SolidCraft exports a component
               that is neither grounded nor joined as a fixed link: here it becomes a floating one.
               The parts on it (kinematic, mimic) go with it: their joints turn or slide them on it;
               their collision shapes stay as at the joints' 0:
                 linear_damping, angular_damping: 1/s (default 0): the speed lost per second to the
                        air, as a fraction of the speed
  jointed      a part on a ground part, a dynamic one or another jointed one that only its joint holds (a
               wheel, a flap, an idle roller): a body of its own, with a mass, whose contacts and weight
               turn or slide it and push what it is on. It does not touch the parts of its own assembly:
               those of the dynamic part that carries it, or the ground and the jointed parts it is
               linked with.
               With a servo or a stepper as its actuator, or a URDF <mimic>, the joint is held at its
               value whatever the load; with a motor, the motor's torque turns it; with neither it is
               free. A free one, or one with a motor, takes no target (a joint with limits stops there):
                 differential: [part, part]: it is the input of a differential gear whose outputs are
                        these two jointed parts: its joint is at the mean of theirs, and what turns it
                        is shared equally between them

Settings of every type:
  collision    mesh | hull | none (COLLISIONS). Primitive shapes (box, cylinder, sphere) stay as
               they are, whatever this says, unless none. MuJoCo collides convex shapes only:
               mesh takes each connected piece's hull when it is convex, else convex pieces from
               CoACD (concavity); the pieces are kept in $MESH_CACHE
  concavity    collision mesh: CoACD's threshold (relative to the piece's size; lower: closer to
               the shape, more pieces)
  extend       [x, y, z] m (the part's frame): the collision shape of a mesh also fills what its
               convex pieces sweep over along this vector: closes a gap too small for an item, so
               that an item pressed into the part is pushed back out of it sideways, not on
               through the gap
  simplify     m, how far the collision shape may move from the mesh (any collision but none): each
               convex piece is made of fewer vertices: only the farthest out in directions spread
               over the sphere, then more where the hull still comes inside the full one by more
               than this in a dense set of directions (a hull of thousands of vertices is slow)
  friction
  sensors, outputs (below, Devices)

Settings of types kinematic, mimic and jointed:
  propeller    {thrust, torque, rpm, positive}: the part, turned by its joint, is a propeller: at rpm it
               pushes with thrust (N) along the joint's axis, and the air holds it back with torque (N m);
               both go with the square of the speed. positive (increase / decrease): which way of turning
               pushes toward the axis' + direction (the other way pushes back). It pushes the dynamic part
               it is on, or, jointed, itself. The patterns a part matches add up their settings of it

Settings of type kinematic:
  actuator     the device that moves the part: a device of the top-level `devices` by name, and
               how it is fitted to the part's joint (MOUNT_KEYS by the device's type):
                 id: its device_id, or, for a pattern several parts match, a list of them
                     in the order of the parts' names; unique over the file
                 device: the name of a device under `devices`
                 stepper: gear (revolute / continuous joint: motor turns per joint turn) or
                 lead_mm (prismatic: mm per motor turn), positive (increase / decrease: what a
                 step in the positive direction does to the joint)
                 servo (its joint needs limits): where the joint is at which angle, one of:
                   angle_at_zero, positive (a revolute joint that turns with the servo's
                   shaft, such as a pinion on it: the servo's angle in degrees at the joint's
                   0, and whether it increases or decreases as the joint turns positive;
                   exact)
                   angle_at_lower, angle_at_upper (degrees: the servo's angle at the joint's
                   lower and upper limit; linear between)
                 motor (a jointed part whose joint is continuous): positive (increase / decrease:
                 which way the motor turns the joint forward)
                 esc (its joint is continuous): positive (increase / decrease: which way the motor
                 turns the joint)
               A part takes its actuator from one pattern only (two are an error, so that a
               device never changes hands unseen).

The devices (the top-level `devices`): what each motor is, whatever part it moves, by a name
the parts' actuators refer to; a type and the settings of that type (DEVICE_KEYS):
  stepper      steps_per_rev, disabled: hold, model: ideal
  servo        a hobby servo on a PWM signal: min_pulse_us, max_pulse_us (the pulse widths of the
               angles 0 and max_angle), max_angle (degrees), speed_dps (degrees per second),
               signal_off: hold (`off` alone is a boolean in YAML), model: ideal
  esc          a brushless motor with its speed controller, on a PWM signal: min_pulse_us,
               max_pulse_us (the pulse widths of 0 and max_rpm; linear between), max_rpm,
               time_constant_ms (the speed follows the signal as a first-order lag, whatever the
               load). signal_off: stop, model: ideal
  motor        a DC motor (with its gear) and its driver, on a PWM signal: min_pulse_us, max_pulse_us
               (the pulse widths of full speed backward and forward; standstill halfway, linear
               between), max_rpm (without a load), stall_torque (N m at standstill, at full signal:
               the torque falls linearly to 0 at the speed of the signal). signal_off: stop, model:
               ideal

Devices of a part (sensors and outputs: any type; actuator: kinematic, jointed):
  sensors      the sensors and the frontend's digital inputs (GPIO: a switch, a button) that
               watch the part, a list (SENSOR_KEYS); each has an id (or a list of them, as for
               an actuator), a type (hall, gpio_input) and a model:
                 dummy: the part is not watched: the sensor senses only what the backend's
                        test API (POST /api/dummy_sensors/{device_id}) says it does
                 wired: gpio_input only: on or off as what is wired to it does (a switch of
                        `switches` or a sensor of the top-level `sensors`, below)
               Also the sensors of the part's motion (MOTION_SENSORS; device_emulation/
               motion_sensors.py), model ideal (no noise, no bias), with link: the link of the part
               that is the sensor (where it is, and its x, y, z), and rate_hz: samples per second (a
               whole number of physics steps each):
                 imu:   the angular velocity and the specific force (at rest: 1 g up)
                 optical_flow: a range finder and flow camera that looks along the link's -z: the
                        distance to what is there, up to max_range (m), and its own velocity along
                        its x and y
                 magnetometer: the magnetic field (world.mujoco.magnetic)
               On a part that a joint turns, an encoder on the joint (model ideal), with rate_hz as
               above, counts_per_rev: the counts of a turn, and positive: increase or decrease: whether
               it counts up or down as the joint turns positive; it counts from the start of the
               frontend's session
  outputs      the frontend's digital outputs (GPIO) that act on the part, a list
               (OUTPUT_KEYS); each has an id (or a list of them), a type (gpio_output) and a model:
                 dummy: the backend keeps the output's level and moves nothing

Switches (the `switches` section, optional; switches.py): the push buttons a person operates in the
browser, by name; on while held down. A switch only knows which GPIO input it is wired to:

    switches:
      start:                     # the switch's name (the API's, [A-Za-z0-9_-])
        gpio: 20                 # the id of the gpio_input (model: wired) it turns on and off
        label: Start             # optional: the viewer's name for it (default: the name)
        key: KeyS                # optional: the keyboard key that holds it, a KeyboardEvent.code

Item sensors (the top-level `sensors` section, optional; sensors.py): parts of the
model that detect the items, by name. The part (a component of the design) is where the sensor is
and what shape it has; it needs a collision shape. Not the parts' own `sensors` lists, which are
the frontend's inputs; a sensor only knows which of those it is wired to:

    sensors:
      stopper:                   # the sensor's name ([A-Za-z0-9_-])
        part: stopper_sensor     # the part that senses
        type: contact            # contact: an item pushes the part; proximity: one is near it
        min_force: 0.2           # contact: N: pushed this hard or harder
        range: 0.005             # proximity: m: from the part's surface to the item's
        detects: [block]         # optional: the kinds of items it detects (default: all)
        hold_ms: 20              # optional (default 0): stays on this long after the last detection
        gpio: 21                 # the id of the gpio_input (model: wired) it turns on and off

The model (the `model` section, required): the machine's URDF, as SolidCraft exports it, and
the placements of a repeated unit to expand (expand_units.py):

    model:
      urdf: urdf/machine.urdf    # relative to this file; its meshes next to it
      display_tolerance: 0.00005 # m, optional: how far the drawn meshes may be from the exported
                                 # ones (display_meshes.py); 0: draw the exported ones
      expand:                    # optional: a unit placed several times, joints in the first only
        template: unit_1         # the link whose subtree has the joints
        copies: unit_{n}         # the links of the template and its copies; {n} a number
        prefix: u{i}_            # the names of copy n's parts: i = n - the template's n

Trace (the `trace` section, optional): the defaults of a recording of the items' motion
(item_trace.py, POST /api/trace). It changes nothing in the simulation:

    trace:
      parts: ["u*_guide"]        # the parts watched for what turns the items (name patterns; [] all)
      rate: 100                  # samples per second
      turn_deg: 20               # a turn of this much or more is reported
      lift:                      # optional, for GET /api/trace/lifts: the items the machine lifted
        parts: ["u*_lifter"]     # the parts that lift them
        rise: 0.03               # m: up by this much is lifted
        notes: "..."             # optional: what a reader of it should know of the machine

Items (the `items` section, optional): what the machine handles (workpieces: coins,
balls, blocks), dynamic bodies that gravity and contacts move, by kind. Each kind is a model of its
own (a URDF of one rigid part, items.py), copied as many times as are dropped (POST /api/items),
up to `max`:

    items:
      defaults:                  # optional: every kind's, unless the kind says otherwise
        friction: 0.4            # (ITEM_DEFAULT_KEYS). No kind can have this name
      block:                     # the kind's name (the API's, [A-Za-z0-9_-])
        label: Block             # optional: the viewer's name for it
        urdf: urdf/block.urdf    # relative to this file
        max: 100
        collision: round_box     # ITEM_COLLISIONS
        round_radius: 0.0005     # m: round_box's rounded edges (the item's own)
        remove_below: 0.0        # m: an item whose centre falls below this is taken away
        friction: 0.4
        linear_damping: 0.05
        angular_damping: 0.15
        links:                   # by link name pattern: collision of that link's shapes
          BlockMagnet: {collision: none}
        magnet:                  # optional: the item's own magnet (magnets.py, the magnets
          link: BlockMagnet      # section), or none: it has one, whose force is not computed
          grade: N35             # N30 ... N52 (remanence: magnets.GRADES)
          north: [0, 0, -1]      # its N end (the item's frame), along its axis
          ring: 6                # a cylinder's charge points on a ring of each end face
          range: 0.01875         # m: two items whose magnets are this near act (the larger range
                                 # of two kinds)
        drop:                    # where POST /api/items drops them
          center: [0, 0, 0.17]   # m: the middle of the first layer
          grid: [3, 3]           # items per layer
          gap: 0.004             # m between them, besides their size
          face: random           # random | up | down (the item's face is its +Z)

Magnets (the `magnets` section, with an item that has a magnet; magnets.py): magnets that
are links of the URDFs, cylinders (`ring`) or rectangular blocks (`grid`), in the charge model of the reference implementation:

    magnets:
      softening: 1.76e-7         # m^2 added to the squared distance of two charge points
      max_force: 8               # one pair's force at most this x the item's weight, or none: no limit
      machine:                   # by link name pattern (may be empty)
        "u*_lifter_magnet": {grade: N52, north: [0, 0, -1], ring: 8, range: 0.030,
                                  rings: 4}   # optional: rings of points on each face (1: the reference's)
        "other_magnet": {grade: N35, north: [0, 0, 1], range: 0.030,
                         grid: 7}   # a block, not a cylinder: grid x grid points on each end face
"""

import fnmatch
import math
import re
from pathlib import Path

import yaml


class _UniqueKeyLoader(yaml.SafeLoader):
    """yaml.safe_load, but a key twice in one mapping is an error: PyYAML would keep the
    later one and drop the earlier settings without a word."""

    def construct_mapping(self, node, deep=False):
        seen = set()
        for key_node, _ in node.value:
            key = self.construct_object(key_node, deep=deep)
            if key in seen:
                raise yaml.constructor.ConstructorError(
                    None, None, f"key {key!r} given twice in one mapping", key_node.start_mark)
            seen.add(key)
        return super().construct_mapping(node, deep)

COLLISIONS = {
    "mesh": "each connected piece of a mesh: its hull when convex, else convex pieces (CoACD, concavity)",
    "hull": "the convex hull of each connected piece of a mesh (fills its hollows)",
    "none": "no collision",
}
# The settings every part takes, and those of each part type on top of them (PART_TYPES)
PART_COMMON_KEYS = {"type", "collision", "simplify", "extend", "friction", "concavity", "sensors", "outputs"}
PART_TYPES = {
    "fixed": set(),                     # a ground part (no moving joint)
    "belt": {"joint", "radius"},        # a ground part whose surface a joint runs
    "kinematic": {"actuator", "propeller"},   # a part placed by its own joint's value
    "mimic": {"propeller"},             # a part whose joint follows another (URDF <mimic>)
    "dynamic": {"linear_damping", "angular_damping"},   # a part that nothing holds
    "jointed": {"actuator", "differential", "propeller"},   # a part that only its joint holds
}
WRITTEN_TYPES = ("belt", "dynamic", "jointed")     # the types the URDF does not give (the others are not written)
# A device of the top-level `devices` (what the device is, whatever it moves), by its type
DEVICE_KEYS = {
    "stepper": {"type", "steps_per_rev", "disabled", "model"},
    "servo": {"type", "min_pulse_us", "max_pulse_us", "max_angle", "speed_dps", "signal_off", "model"},
    "esc": {"type", "min_pulse_us", "max_pulse_us", "max_rpm", "time_constant_ms", "signal_off", "model"},
    "motor": {"type", "min_pulse_us", "max_pulse_us", "max_rpm", "stall_torque", "signal_off", "model"},
}
# A part's actuator: which device (by name) and how it is fitted to the part's joint
MOUNT_KEYS = {
    "stepper": {"id", "device", "gear", "lead_mm", "positive"},
    "servo": {"id", "device", "angle_at_zero", "positive", "angle_at_lower", "angle_at_upper"},
    "esc": {"id", "device", "positive"},
    "motor": {"id", "device", "positive"},
}
# The two together, as an actuator is checked (`device`: its type)
ACTUATOR_KEYS = {k: (DEVICE_KEYS[k] - {"type"}) | MOUNT_KEYS[k] for k in DEVICE_KEYS}
ACTUATOR_TYPES = tuple(ACTUATOR_KEYS)
SENSOR_KEYS = {"id", "type", "model"}
MOTION_SENSORS = {"imu": {"link", "rate_hz"},   # the sensors of a part's motion, and what each needs
                  "optical_flow": {"link", "rate_hz", "max_range"},
                  "magnetometer": {"link", "rate_hz"}}
PROPELLER = ("thrust", "torque", "rpm", "positive")  # a part's propeller: what it needs
ENCODER = {"rate_hz", "counts_per_rev", "positive"}  # the sensor of a joint's angle, and what it needs
SWITCH_KEYS = {"gpio", "label", "key"}
DETECTOR_KEYS = {"part", "type", "detects", "hold_ms", "gpio"}      # the top-level `sensors`
DETECTOR_TYPES = {"contact": "min_force", "proximity": "range"}     # and what each type needs
SENSOR_TYPES = ("hall", "gpio_input", "encoder", *MOTION_SENSORS)     # pressure is planned (sim_frontend_api.yaml)
SENSOR_MODELS = {"hall": ("dummy",), "gpio_input": ("dummy", "wired"), "encoder": ("ideal",), **{k: ("ideal",) for k in MOTION_SENSORS}}
OUTPUT_KEYS = {"id", "type", "model"}
OUTPUT_TYPES = ("gpio_output",)
OUTPUT_MODELS = ("dummy",)
PART_DEFAULT_KEYS = {"collision", "simplify", "friction", "concavity"}  # parts.defaults
SECTIONS = ("model", "world", "devices", "switches", "sensors", "parts", "items", "magnets", "trace")
MODEL_KEYS = {"urdf", "expand", "display_tolerance"}
DISPLAY_TOLERANCE = 0.00005  # m
ITEM_KEYS = {"label", "urdf", "max", "magnet", "collision", "round_radius", "remove_below", "friction",
             "linear_damping", "angular_damping", "links", "drop"}
# items.defaults: what is not a kind's own (its model, how many, where it drops, its magnet)
ITEM_DEFAULT_KEYS = ITEM_KEYS - {"label", "urdf", "max", "magnet", "links", "drop"}
ITEM_COLLISIONS = {
    "round_box": "one box around the item's meshes, its edges rounded by round_radius (the meshes must lie "
                 "within it): the shape of a block with rounded edges, and far cheaper than its hull",
    "box": "one box around the item's meshes, sharp edges",
    "sphere": "a true sphere, for a ball (the meshes' points must lie on one)",
    "hull": "the convex hull of each connected piece of each mesh (many vertices: slow)",
    "none": "no collision (for a link: its shapes left out)",
}
MAGNET_KEYS = {"softening", "max_force", "machine"}
MAGNET_GRADES = ("N30", "N33", "N35", "N38", "N40", "N42", "N45", "N48", "N50", "N52")   # magnets.GRADES
ITEM_LINK_KEYS = {"collision"}
ITEM_KIND = re.compile(r"[A-Za-z0-9_-]+$")
DROP_KEYS = {"center", "grid", "gap", "face"}
DROP_FACES = ("random", "up", "down")
ITEM_DEFAULTS = {"label": None, "collision": "round_box", "round_radius": 0.0, "remove_below": None, "friction": 0.5,
                 "linear_damping": 0.0, "angular_damping": 0.0, "links": {},
                 "magnet": None}
# the trace of the items' motion (item_trace.py), with its defaults
TRACE = {"parts": [], "rate": 100.0, "turn_deg": 20.0, "lift": None}
TRACE_LIFT = {"parts", "rise", "notes"}
WORLD = {"gravity": [0.0, 0.0, -9.81], "device_motion": "realtime"}
# MuJoCo's own settings (world.mujoco), with its defaults
MUJOCO = {"timestep": 0.002, "solver": "Newton", "cone": "pyramidal", "iterations": 100, "ls_iterations": 50,
          "impratio": 1.0, "noslip_iterations": 0, "margin": 0.0, "threads": 1,
          "solref": [0.02, 1.0], "solimp": [0.9, 0.95, 0.001, 0.5, 2.0], "magnetic": [0.0, -0.5, 0.0]}
MUJOCO_COUNTS = ("iterations", "ls_iterations", "noslip_iterations", "threads")
MUJOCO_CHOICES = {"solver": ("Newton", "CG", "PGS"), "cone": ("pyramidal", "elliptic")}
DEVICE_MOTIONS = {
    # realtime, speed_limited: the frontend runs in real time; a physics step takes longer than its tick when there is
    # much to compute (many items), and then the simulation falls behind real time.
    "realtime": "each step puts the part where the device is in real time: when the physics falls "
                "behind, a part moves in one step what the device made in the real time the step took "
                "(the part goes too fast for the physics: it kicks the items it touches)",
    "speed_limited": "in one step a part moves at most the device's speed (a stepper's at its last pulse "
                     "interval, a servo's speed_dps) times the step's time: when the physics falls behind, "
                     "the part falls behind the frontend and catches up later (it keeps moving after the "
                     "frontend has stopped it)",
    # The frontend takes its time from the simulation (renode_clock.py): both fall behind real time together
    "simulated": "the devices run in simulated time, as the frontend does; a part moves at most the device's "
                 "speed times the step's time, so a message that comes late does not make it jump",
}
DEFAULTS = {"collision": "mesh", "simplify": None, "friction": 0.5, "concavity": 0.05, "extend": None}


class ConfigError(ValueError):
    pass


def _number(where, key, v, positive=False):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or (positive and v <= 0):
        raise ConfigError(f"{where}: {key} must be a {'positive ' if positive else ''}number, not {v!r}")
    return float(v)


def _check(where, settings, allowed):
    if not isinstance(settings, dict):
        raise ConfigError(f"{where}: expected a mapping of settings, not {settings!r}")
    unknown = set(settings) - allowed
    if unknown:
        raise ConfigError(f"{where}: unknown setting {', '.join(sorted(unknown))} (allowed: {', '.join(sorted(allowed))})")
    out = {}
    for key, v in settings.items():
        if key == "collision":
            if v not in COLLISIONS:
                raise ConfigError(f"{where}: collision must be one of {', '.join(COLLISIONS)}, not {v!r}")
        elif key == "friction":
            v = _number(where, key, v)
        elif key in ("linear_damping", "angular_damping"):
            v = _number(where, key, v)
            if v < 0:
                raise ConfigError(f"{where}: {key} must not be negative")
        elif key in ("simplify", "concavity", "radius"):
            if v is not None:
                v = _number(where, key, v, positive=True)
        elif key == "extend":
            if v is not None:
                if not isinstance(v, list) or len(v) != 3:
                    raise ConfigError(f"{where}: extend must be [x, y, z] in m, not {v!r}")
                v = [_number(where, "extend", x) for x in v]
                if not any(v):
                    raise ConfigError(f"{where}: extend must not be zero (leave it out instead)")
        elif key == "actuator":
            if not isinstance(v, dict):
                raise ConfigError(f"{where}: actuator must be a mapping of settings, not {v!r}")
        elif key == "propeller":
            if not isinstance(v, dict) or set(v) - set(PROPELLER):
                raise ConfigError(f"{where}: propeller must be a mapping of {', '.join(PROPELLER)}, not {v!r}")
        elif key == "differential":
            if not isinstance(v, list) or len(v) != 2 or not all(isinstance(x, str) for x in v) or v[0] == v[1]:
                raise ConfigError(f"{where}: differential must be a list of two parts, not {v!r}")
        elif key in ("sensors", "outputs"):
            if not isinstance(v, list) or not all(isinstance(x, dict) for x in v):
                raise ConfigError(f"{where}: {key} must be a list of mappings of settings, not {v!r}")
        out[key] = v
    return out


def _part_rule(where, settings):
    """One entry of `parts`, checked: a type only where the URDF cannot give it (WRITTEN_TYPES),
    and only the settings of the types it may be for (the parts it matches are checked later)."""
    if not isinstance(settings, dict):
        raise ConfigError(f"{where}: expected a mapping of settings, not {settings!r}")
    t = settings.get("type")
    if t is None:
        return _check(where, settings, PART_COMMON_KEYS - {"type"} | PART_TYPES["kinematic"])
    if t not in WRITTEN_TYPES:
        raise ConfigError(f"{where}: type {t!r}: only {' | '.join(WRITTEN_TYPES)} is written; fixed, kinematic "
                          "and mimic come from the URDF (a moving joint, a <mimic>)")
    out = _check(f"{where} (type {t})", settings, PART_COMMON_KEYS | PART_TYPES[t])
    missing = sorted(k for k in ("joint", "radius") if t == "belt" and k not in out)
    if missing:
        raise ConfigError(f"{where} (type {t}): give {', '.join(missing)}")
    return out


def read_yaml(path):
    """The sections of a sim_model.yaml (a mapping), each key once."""
    path = Path(path)
    try:
        data = yaml.load(path.read_text(encoding="utf-8"), Loader=_UniqueKeyLoader) or {}
    except (OSError, yaml.YAMLError) as e:
        raise ConfigError(f"{path}: {e}") from None
    if not isinstance(data, dict):
        raise ConfigError(f"{path}: expected a mapping at the top")
    unknown = set(data) - set(SECTIONS)
    if unknown:
        raise ConfigError(f"{path}: unknown section {', '.join(sorted(map(str, unknown)))} ({', '.join(SECTIONS)})")
    return data


def free_parts(path, data, robot):
    """Make the parts that sim_model.yaml calls `type: dynamic` free in the URDF `robot` (in place):
    the fixed joint that holds each to the ground becomes a floating one."""
    parts = data.get("parts")
    patterns = [str(p) for p, s in (parts.items() if isinstance(parts, dict) else ())
                if isinstance(s, dict) and s.get("type") == "dynamic"]
    if not patterns:
        return
    joints = {j.find("child").get("link"): j for j in robot.findall("joint")}

    def held_by(link):
        """The first link above that moves, or None."""
        while link in joints:
            if joints[link].get("type") != "fixed":
                return link
            link = joints[link].find("parent").get("link")
        return None

    free = [link.get("name") for link in robot.findall("link")
            if any(fnmatch.fnmatchcase(link.get("name"), p) for p in patterns)]
    for link in free:
        where = f"{path}: part {link} (type dynamic)"
        if link not in joints:
            raise ConfigError(f"{where}: is the root of the URDF")
        if (by := held_by(link)) is not None:
            raise ConfigError(f"{where}: it is held by {by}, which moves already")
        joints[link].set("type", "floating")


def model_settings(path, data):
    """The `model` section of a sim_model.yaml (read_yaml), checked: {urdf (its path), expand
    (expand_units.settings, or None), display_tolerance (m)}."""
    import expand_units

    path = Path(path)
    where = f"{path}: model"
    m = data.get("model")
    if not isinstance(m, dict) or "urdf" not in m or set(m) - MODEL_KEYS:
        raise ConfigError(f"{where}: give urdf (the machine's URDF, relative to this file) and, for a unit "
                          "placed several times, expand; display_tolerance is optional")
    urdf = (path.parent / str(m["urdf"])).resolve()
    if not urdf.is_file():
        raise ConfigError(f"{where}: urdf {m['urdf']} not found ({urdf})")
    expand = None
    if m.get("expand") is not None:
        try:
            expand = expand_units.settings(f"{where}.expand", m["expand"])
        except expand_units.ExpandError as e:
            raise ConfigError(str(e)) from None
    tolerance = _number(where, "display_tolerance", m.get("display_tolerance", DISPLAY_TOLERANCE))
    if not 0 <= tolerance < float("inf"):
        raise ConfigError(f"{where}: display_tolerance must be 0 (draw the exported meshes) or more, not {tolerance!r}")
    return {"urdf": urdf, "expand": expand, "display_tolerance": tolerance}


class PhysicsConfig:
    """sim_model.yaml resolved against a model: `parts` {object id: settings}, `world`,
    the actuators, sensors, outputs, `items`, `magnets` and `warnings`. `data`: the file's
    sections (read_yaml) when they are read already."""

    def __init__(self, path, model, scene, data=None):
        self.path = Path(path)
        if data is None:
            data = read_yaml(self.path)

        self.world = self._world(data.get("world") or {})

        rules, part_defaults = self._section(data, "parts", "part name patterns")
        defaults = {**DEFAULTS, **_check(f"{self.path}: parts.defaults", part_defaults, PART_DEFAULT_KEYS)}
        rules = {str(p): _part_rule(f"{self.path}: parts.{p}", s) for p, s in rules.items()}
        actuator_rules = {p: s.pop("actuator") for p, s in rules.items() if "actuator" in s}
        sensor_rules = {p: s.pop("sensors") for p, s in rules.items() if "sensors" in s}
        output_rules = {p: s.pop("outputs") for p, s in rules.items() if "outputs" in s}
        surface_rules = {p: {"type": s["type"], "joint": s.pop("joint"), "radius": s.pop("radius")}
                         for p, s in rules.items() if s.get("type") == "belt"}

        objects = {o["id"]: o for o in scene["objects"]}
        self.warnings = [f"parts.{p}: matches no part" for p in rules
                         if not any(fnmatch.fnmatchcase(oid, p) for oid in objects)]
        self.parts = {}
        for oid, obj in objects.items():
            s = dict(defaults)
            belts, frees, jointed = [], [], []
            for pattern, settings in rules.items():
                if fnmatch.fnmatchcase(oid, pattern):
                    propeller = {**s.get("propeller", {}), **settings.get("propeller", {})}
                    s.update(settings)
                    if propeller:
                        s["propeller"] = propeller
                    if settings.get("type") == "belt":
                        belts.append(pattern)
                    elif settings.get("type") == "dynamic":
                        frees.append(pattern)
                    elif settings.get("type") == "jointed":
                        jointed.append(pattern)
            joint = model.by_child.get(oid) if obj["dynamic"] else None
            where = f"{self.path}: part {oid}"
            if s["simplify"] is not None and s["collision"] == "none":
                raise ConfigError(f"{where}: simplify is for collision mesh or hull, not none")
            if s["extend"] is not None and (s["collision"] == "none" or any(
                    "mesh" not in c["geometry"] for c in obj["collisions"])):
                raise ConfigError(f"{where}: extend is for a part whose collision shapes are meshes (and not none)")
            # The type comes from the URDF (a moving joint, a <mimic>); the WRITTEN_TYPES are written
            if jointed and (joint is None or joint.free):
                raise ConfigError(f"{where}: type jointed ({', '.join(jointed)}) is for a part that a joint holds")
            if joint is not None and joint.free:
                if belts:
                    raise ConfigError(f"{where}: type belt ({', '.join(belts)}) is for a ground part")
                s = {"linear_damping": 0.0, "angular_damping": 0.0, **s, "type": "dynamic", "body": "dynamic"}
            elif frees:
                raise ConfigError(f"{where}: type dynamic ({', '.join(frees)}) is for a part no joint moves")
            elif joint is None:  # a ground part
                s["type"] = "belt" if belts else "fixed"
                s["body"] = "fixed"
            else:
                if belts:
                    raise ConfigError(f"{where}: type belt ({', '.join(belts)}) is for a ground part; "
                                      f"this one moves with its joint {joint.name}")
                s["joint"] = joint.name
                if joint.mimic:
                    leader = joint.mimic[0]
                    if leader not in model.by_name:
                        raise ConfigError(f"{where}: its joint {joint.name} follows {leader} (URDF mimic), "
                                          "which is no moving joint of the model")
                s["type"] = "jointed" if jointed else "mimic" if joint.mimic else "kinematic"
                # carried: it goes with the dynamic part it is on
                s["carrier"] = model.carrier_of(oid)
                s["body"] = "jointed" if jointed else "carried" if s["carrier"] else "kinematic"
                if jointed:
                    s["differential"] = s.get("differential")
            self.parts[oid] = s
        self.devices = self._devices(data.get("devices") or {})
        self.actuators = self._actuators(actuator_rules, model)
        self._jointed(model)
        self._propellers(model)
        used = {a["definition"] for a in self.actuators.values()}
        self.warnings += [f"devices.{n}: no part's actuator uses it" for n in self.devices if n not in used]
        self.surfaces = self._surfaces(surface_rules, model)
        self.sensors = self._listed(sensor_rules, "sensors", _sensor)
        self._motion_sensors(model)
        self.switches = self._switches(data.get("switches") or {})
        self.outputs = self._listed(output_rules, "outputs", _output)
        kinds = (("an actuator", self.actuators), ("a sensor", self.sensors), ("an output", self.outputs))
        for n, (what, ids) in enumerate(kinds):
            for other, other_ids in kinds[n + 1:]:
                both = sorted(set(ids) & set(other_ids))
                if both:
                    raise ConfigError(f"{self.path}: device {', '.join(map(str, both))} is both {what} and {other}")
        items, item_defaults = self._section(data, "items", "the kinds' names")
        if unknown := set(item_defaults) - ITEM_DEFAULT_KEYS:
            raise ConfigError(f"{self.path}: items.defaults: unknown setting {', '.join(sorted(map(str, unknown)))} "
                              f"(allowed: {', '.join(sorted(ITEM_DEFAULT_KEYS))})")
        self.items = {str(k): self._item(str(k), {**item_defaults, **v} if isinstance(v, dict) else v)
                      for k, v in items.items()}
        self.detectors = self._detectors(data.get("sensors") or {})
        wired = {s["gpio"] for s in (*self.switches.values(), *self.detectors.values())}
        self.warnings += [f"device {d}: a wired gpio_input with nothing wired to it" for d, s in self.sensors.items()
                          if s["model"] == "wired" and d not in wired]
        self.magnets = None
        magnetic = [k for k, it in self.items.items() if isinstance(it["magnet"], dict)]
        if magnetic:
            if data.get("magnets") is None:
                raise ConfigError(f"{self.path}: the magnets of items {', '.join(magnetic)} need the magnets section")
            self.magnets = self._magnets(data["magnets"])
        elif data.get("magnets") is not None:
            raise ConfigError(f"{self.path}: the magnets section is for items with a magnet (items.<kind>.magnet)")
        self.trace = self._trace(data.get("trace") or {}, objects)

    def _section(self, data, name, keys):
        """(settings by name, defaults) of the section `name`: its `defaults` apart from the rest."""
        section = data.get(name) or {}
        if not isinstance(section, dict):
            raise ConfigError(f"{self.path}: {name} must map {keys} to settings")
        defaults = section.get("defaults") or {}
        if not isinstance(defaults, dict):
            raise ConfigError(f"{self.path}: {name}.defaults: expected a mapping of settings, not {defaults!r}")
        return {k: v for k, v in section.items() if k != "defaults"}, defaults

    def _world(self, world):
        """The `world` section, checked."""
        where = f"{self.path}: world"
        allowed = set(WORLD) | {"mujoco"}
        if not isinstance(world, dict) or set(world) - allowed:
            raise ConfigError(f"{where} takes {', '.join(sorted(allowed))}")
        out = dict(WORLD)
        if "gravity" in world:
            g = world["gravity"]
            if not isinstance(g, list) or len(g) != 3:
                raise ConfigError(f"{where}.gravity must be [x, y, z]")
            out["gravity"] = [_number("world", "gravity", v) for v in g]
        if "device_motion" in world:
            if world["device_motion"] not in DEVICE_MOTIONS:
                raise ConfigError(f"{where}.device_motion must be one of {', '.join(DEVICE_MOTIONS)}, "
                                  f"not {world['device_motion']!r}")
            out["device_motion"] = world["device_motion"]

        def whole(w, key, v):
            least = 0 if key in ("noslip_iterations", "threads") else 1
            if isinstance(v, bool) or not isinstance(v, int) or v < least:
                raise ConfigError(f"{w}.{key} must be a whole number of {least} or more, not {v!r}")
            return v

        given = world.get("mujoco") or {}
        w = f"{where}.mujoco"
        if not isinstance(given, dict) or set(given) - set(MUJOCO):
            raise ConfigError(f"{w} takes {', '.join(MUJOCO)}")
        out["mujoco"] = e = dict(MUJOCO)
        for key, v in given.items():
            if key in MUJOCO_COUNTS:
                e[key] = whole(w, key, v)
            elif key in MUJOCO_CHOICES:
                if v not in MUJOCO_CHOICES[key]:
                    raise ConfigError(f"{w}.{key} must be one of {', '.join(MUJOCO_CHOICES[key])}, not {v!r}")
                e[key] = v
            elif isinstance(MUJOCO[key], list):
                n = len(MUJOCO[key])
                if not isinstance(v, list) or len(v) != n:
                    raise ConfigError(f"{w}.{key} must be a list of {n} numbers")
                e[key] = [_number(w, key, x) for x in v]
            elif key == "margin":
                e[key] = _number(w, key, v)
                if e[key] < 0:
                    raise ConfigError(f"{w}.margin must not be negative")
            else:
                e[key] = _number(w, key, v, positive=True)
        return out

    def _magnets(self, m):
        """The `magnets` section, checked (the links are found when the magnets are built)."""
        where = f"{self.path}: magnets"
        if not isinstance(m, dict) or set(m) != MAGNET_KEYS:
            raise ConfigError(f"{where}: takes {', '.join(sorted(MAGNET_KEYS))}, all of them (machine may be {{}})")
        out = {"softening": _number(where, "softening", m["softening"], positive=True),
               "max_force": math.inf if m["max_force"] == "none"   # no limit
               else _number(where, "max_force", m["max_force"], positive=True)}

        machine = m["machine"] or {}
        if not isinstance(machine, dict):
            raise ConfigError(f"{where}.machine: map link name patterns to the magnets' settings")
        out["machine"] = {str(p): _magnet(f"{where}.machine.{p}", ms, MAGNET_SETTINGS) for p, ms in machine.items()}
        return out

    def _item(self, kind, t):
        """One kind of `items`, checked (the URDF only found, not read: items.py reads it)."""
        where = f"{self.path}: items.{kind}"
        if not ITEM_KIND.match(kind):
            raise ConfigError(f"{where}: a kind's name is letters, digits, _ and -")
        if not isinstance(t, dict):
            raise ConfigError(f"{where}: expected a mapping of settings, not {t!r}")
        unknown = set(t) - ITEM_KEYS
        if unknown:
            raise ConfigError(f"{where}: unknown setting {', '.join(sorted(map(str, unknown)))} "
                              f"(allowed: {', '.join(sorted(ITEM_KEYS))})")
        for key in ("urdf", "max", "drop"):
            if key not in t:
                raise ConfigError(f"{where}: {key} is required")
        out = dict(ITEM_DEFAULTS)
        out["label"] = str(t["label"]) if t.get("label") is not None else kind
        out.update(_check(where, {k: t[k] for k in ("friction",) if k in t}, PART_DEFAULT_KEYS))
        if "collision" in t:
            out["collision"] = _item_collision(where, t["collision"])
        if out["collision"] == "none":
            raise ConfigError(f"{where}: collision none is for links (links): an item needs a collision shape")
        if "round_radius" in t:
            out["round_radius"] = _number(where, "round_radius", t["round_radius"])
            if out["round_radius"] < 0:
                raise ConfigError(f"{where}: round_radius must not be negative")
        if out["collision"] == "round_box" and "round_radius" not in t:
            raise ConfigError(f"{where}: collision round_box needs round_radius (m)")
        if "remove_below" in t:
            out["remove_below"] = _number(where, "remove_below", t["remove_below"])
        urdf = (self.path.parent / str(t["urdf"])).resolve()
        if not urdf.is_file():
            raise ConfigError(f"{where}: urdf {t['urdf']} not found ({urdf})")
        out["urdf"] = urdf
        n = t["max"]
        if isinstance(n, bool) or not isinstance(n, int) or n <= 0:
            raise ConfigError(f"{where}: max must be a positive integer, not {n!r}")
        out["max"] = n
        if "magnet" in t:
            if t["magnet"] == "none":
                out["magnet"] = "none"
            elif isinstance(t["magnet"], dict):
                out["magnet"] = _magnet(f"{where}.magnet", t["magnet"], MAGNET_SETTINGS | {"link"})
                out["magnet"]["link"] = str(t["magnet"]["link"])
            else:
                raise ConfigError(f"{where}: magnet must be the item's magnet ({', '.join(sorted(MAGNET_SETTINGS | {'link'}))}) "
                                  f"or none, not {t['magnet']!r}")
        for key in ("linear_damping", "angular_damping"):
            if key in t:
                out[key] = _number(where, key, t[key])
                if out[key] < 0:
                    raise ConfigError(f"{where}: {key} must not be negative")
        links = t.get("links") or {}
        if not isinstance(links, dict):
            raise ConfigError(f"{where}: links must map link name patterns to settings")
        out["links"] = {}
        for p, ls in links.items():
            ls = ls or {}
            if not isinstance(ls, dict) or set(ls) - ITEM_LINK_KEYS:
                raise ConfigError(f"{where}.links.{p}: takes {', '.join(sorted(ITEM_LINK_KEYS))}")
            out["links"][str(p)] = {k: _item_collision(f"{where}.links.{p}", v) for k, v in ls.items()}
        out["drop"] = _drop(f"{where}.drop", t["drop"])
        return out

    def _devices(self, defs):
        """{name: device} from the top-level `devices`: each a type (stepper | servo) and the settings
        of that type (DEVICE_KEYS), checked when an actuator uses it."""
        if not isinstance(defs, dict):
            raise ConfigError(f"{self.path}: devices must map device names to settings")
        out = {}
        for name, d in defs.items():
            where = f"{self.path}: devices.{name}"
            if not isinstance(d, dict) or d.get("type") not in DEVICE_KEYS:
                raise ConfigError(f"{where}: give type ({' | '.join(DEVICE_KEYS)}) and the settings of that type")
            unknown = set(d) - DEVICE_KEYS[d["type"]]
            if unknown:
                raise ConfigError(f"{where}: unknown setting {', '.join(sorted(map(str, unknown)))} for a "
                                  f"{d['type']} (allowed: {', '.join(sorted(DEVICE_KEYS[d['type']]))}; how it is "
                                  "fitted to a part goes in the part's actuator)")
            out[str(name)] = dict(d)
        return out

    def _actuators(self, rules, model):
        """{device_id: actuator} from the parts' `actuator` settings, checked against the parts:
        each refers to a device of `devices` by name (device) and gives how it is fitted."""
        out, owner = {}, {}
        for pattern, a in rules.items():
            matched = sorted(oid for oid in self.parts if fnmatch.fnmatchcase(oid, pattern))
            if not matched:
                continue  # warned about already
            where = f"{self.path}: parts.{pattern}.actuator"
            name = a.get("device")
            if name not in self.devices:
                raise ConfigError(f"{where}: device must name a device of devices "
                                  f"({', '.join(self.devices) or 'none given'}), not {name!r}")
            d = self.devices[name]
            unknown = set(a) - MOUNT_KEYS[d["type"]]
            if unknown:
                raise ConfigError(f"{where}: unknown setting {', '.join(sorted(map(str, unknown)))} for an actuator "
                                  f"of a {d['type']} (allowed: {', '.join(sorted(MOUNT_KEYS[d['type']]))}; what the "
                                  f"device is goes in devices.{name})")
            ids = a.get("id")
            if isinstance(ids, list):
                if len(ids) != len(matched):
                    raise ConfigError(f"{where}: {len(ids)} ids for {len(matched)} parts ({', '.join(matched)})")
            elif len(matched) == 1:
                ids = [ids]
            else:
                raise ConfigError(f"{where}: the pattern matches {len(matched)} parts ({', '.join(matched)}): "
                                  "give a list of ids, one per part in this order")
            for oid, did in zip(matched, ids):
                s = self.parts[oid]
                if oid in owner:
                    raise ConfigError(f"{where}: part {oid} has an actuator from parts.{owner[oid]} already")
                owner[oid] = pattern
                if s["type"] not in ("kinematic", "jointed"):
                    raise ConfigError(f"{where}: part {oid} is {s['type']}: an actuator moves a kinematic or a "
                                      "jointed part")
                if {"motor": "jointed", "esc": "kinematic"}.get(d["type"], s["type"]) != s["type"]:
                    raise ConfigError(f"{where}: part {oid} is {s['type']}: a {d['type']} does not move it")
                joint = model.by_name[s["joint"]]
                merged = {**{k: v for k, v in d.items() if k != "type"}, **a, "id": did, "device": d["type"]}
                spec = _actuator(f"{where} ({oid}, devices.{name})", merged, joint)
                if spec["id"] in out:
                    raise ConfigError(f"{where}: device {spec['id']} is the actuator of {out[spec['id']]['part']} already")
                out[spec["id"]] = {**spec, "part": oid, "definition": name}
        return dict(sorted(out.items()))

    def _jointed(self, model):
        """The jointed parts, checked now that their actuators are known. Each gets `on` (the part its joint
        is on) and `held` (its joint is held at a value: a servo's, a stepper's, or its leader's)."""
        drives = {a["part"]: a["type"] for a in self.actuators.values()}
        for oid, s in self.parts.items():
            if s["body"] not in ("jointed", "carried", "kinematic"):
                continue
            where = f"{self.path}: part {oid}"
            on = model.object_of(model.by_child[oid].parent)[0]
            if s["body"] != "jointed":
                if self.parts[on]["body"] == "jointed":
                    raise ConfigError(f"{where}: is on {on}, which is jointed: it must be of type jointed too")
                continue
            if self.parts[on]["body"] not in ("fixed", "dynamic", "jointed"):
                raise ConfigError(f"{where} (type jointed): is on {on}, a {self.parts[on]['type']} part: it must be "
                                  "on a ground part, a dynamic or a jointed one")
            s["on"] = on
            s["held"] = s["joint"] in model.by_name and (
                model.by_name[s["joint"]].mimic is not None or drives.get(oid) in ("servo", "stepper"))
        for oid, s in self.parts.items():
            if s["body"] != "jointed":
                continue
            where = f"{self.path}: part {oid} (type jointed)"
            mimic = model.by_name[s["joint"]].mimic
            if mimic and (leader := self.parts[model.by_name[mimic[0]].child])["body"] == "jointed" \
                    and not leader["held"]:
                raise ConfigError(f"{where}: its joint follows {mimic[0]}, which nothing holds at a value")
            if s["differential"] is None:
                continue
            if s["held"]:
                raise ConfigError(f"{where}: differential is for a part turned by a motor, or by nothing")
            for other in s["differential"]:
                o = self.parts.get(other)
                if o is None or o["body"] != "jointed" or o["held"] or o["carrier"] != s["carrier"] \
                        or other == oid or other in drives:
                    raise ConfigError(f"{where}: differential: {other!r} must be a jointed part on the same dynamic "
                                      "part (or on the ground, as this one), with no actuator")

    def _propellers(self, model):
        """The parts' `propeller` settings, checked: each gets `axis` (its joint's, in the part's frame) and `speed`
        (its joint's at `rpm`, rad/s, signed by `positive`); None for a part without one."""
        for oid, s in self.parts.items():
            p = s.get("propeller")
            if p is None:
                continue
            where = f"{self.path}: part {oid}: propeller"
            joint = model.by_name.get(s.get("joint"))
            if joint is None or joint.type == "prismatic" or s["body"] not in ("carried", "jointed"):
                raise ConfigError(f"{where}: is for a part that a joint turns, on a dynamic part or of type jointed")
            if missing := [k for k in PROPELLER if k not in p]:
                raise ConfigError(f"{where}: give {', '.join(missing)}")
            if p["positive"] not in ("increase", "decrease"):
                raise ConfigError(f"{where}: positive must be increase or decrease, not {p['positive']!r}")
            thrust, torque = (_number(where, k, p[k]) for k in ("thrust", "torque"))
            if thrust < 0 or torque < 0:
                raise ConfigError(f"{where}: thrust and torque must not be negative")
            speed = _number(where, "rpm", p["rpm"], positive=True) * 2 * math.pi / 60
            s["propeller"] = {"thrust": thrust, "torque": torque, "axis": list(joint.axis),
                              "speed": speed if p["positive"] == "increase" else -speed}

    def _surfaces(self, rules, model):
        """{object id: {type, joint, radius}} from the parts' `surface` settings."""
        out = {}
        for pattern, a in rules.items():
            matched = sorted(oid for oid in self.parts if fnmatch.fnmatchcase(oid, pattern))
            if not matched:
                continue  # warned about already
            where = f"{self.path}: parts.{pattern} (type {a['type']})"
            radius = a["radius"]
            joints = a["joint"]
            if isinstance(joints, list):
                if len(joints) != len(matched):
                    raise ConfigError(f"{where}: {len(joints)} joints for {len(matched)} parts ({', '.join(matched)})")
            elif len(matched) == 1:
                joints = [joints]
            else:
                raise ConfigError(f"{where}: the pattern matches {len(matched)} parts ({', '.join(matched)}): "
                                  "give a list of joints, one per part in this order")
            for oid, name in zip(matched, joints):
                s = self.parts[oid]
                if oid in out:
                    raise ConfigError(f"{where}: part {oid} has a surface already")
                if s["body"] != "fixed":
                    raise ConfigError(f"{where}: part {oid} moves (its joint {s['joint']}): a surface is for a "
                                      "ground part")
                if s["collision"] == "none":
                    raise ConfigError(f"{where}: part {oid} has collision none: nothing to carry with")
                joint = model.by_name.get(name)
                if joint is None or joint.type not in ("revolute", "continuous"):
                    raise ConfigError(f"{where} ({oid}): joint must be a revolute or continuous joint of the "
                                      f"model, not {name!r}")
                out[oid] = {"type": a["type"], "joint": name, "radius": radius}
        return out

    def _listed(self, rules, key, check):
        """{device_id: device} from the parts' `sensors` or `outputs` settings (`key`), each
        checked by `check`."""
        out = {}
        for pattern, listed in rules.items():
            matched = sorted(oid for oid in self.parts if fnmatch.fnmatchcase(oid, pattern))
            if not matched:
                continue  # warned about already
            for n, a in enumerate(listed):
                where = f"{self.path}: parts.{pattern}.{key}[{n}]"
                ids = a.get("id")
                if isinstance(ids, list):
                    if len(ids) != len(matched):
                        raise ConfigError(f"{where}: {len(ids)} ids for {len(matched)} parts ({', '.join(matched)})")
                elif len(matched) == 1:
                    ids = [ids]
                else:
                    raise ConfigError(f"{where}: the pattern matches {len(matched)} parts ({', '.join(matched)}): "
                                      "give a list of ids, one per part in this order")
                for oid, did in zip(matched, ids):
                    spec = check(f"{where} ({oid})", {**a, "id": did})
                    if spec["id"] in out:
                        raise ConfigError(f"{where}: device {spec['id']} is in {key} of {out[spec['id']]['part']} already")
                    out[spec["id"]] = {**spec, "part": oid}
        return dict(sorted(out.items()))

    def _motion_sensors(self, model):
        """The motion sensors (MOTION_SENSORS) and encoders of the parts' `sensors`, checked against the parts: each gets `every`,
        the physics steps between two samples."""
        dt = self.world["mujoco"]["timestep"]
        links = {el.get("name") for el in model.root.findall("link")}
        for did, a in self.sensors.items():
            if a["type"] not in MOTION_SENSORS and a["type"] != "encoder":
                continue
            where = f"{self.path}: part {a['part']}: sensor {did} ({a['type']})"
            if a["type"] == "encoder":
                a["joint"] = self.parts[a["part"]].get("joint")
                if a["joint"] is None or model.by_name[a["joint"]].type == "prismatic":
                    raise ConfigError(f"{where}: is for a part that a joint turns")
                self._every(where, a, dt)
                continue
            if a["link"] not in links or model.object_of(a["link"])[0] != a["part"]:
                raise ConfigError(f"{where}: link must be a link fixed to the part, not {a['link']!r}")
            self._every(where, a, dt)

    def _every(self, where, a, dt):
        """The physics steps between two samples of a sensor, from its rate_hz."""
        every = 1 / (a["rate_hz"] * dt)
        a["every"] = round(every)
        if a["every"] < 1 or abs(every - a["every"]) > 1e-6 * every:
            raise ConfigError(f"{where}: rate_hz must be the physics rate ({1 / dt:g} Hz: world.mujoco.timestep) "
                              f"divided by a whole number, not {a['rate_hz']:g}")

    def _switches(self, listed):
        """{name: {"gpio", "label", "key"}} of the `switches` section, checked: each on a wired GPIO
        input of its own."""
        if not isinstance(listed, dict):
            raise ConfigError(f"{self.path}: switches must map the switches' names to their settings")
        out = {}
        for name, a in listed.items():
            where = f"{self.path}: switches.{name}"
            if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", name):
                raise ConfigError(f"{where}: a switch's name must be of A-Z, a-z, 0-9, _ and -")
            if not isinstance(a, dict) or "gpio" not in a:
                raise ConfigError(f"{where}: give the gpio it is wired to")
            if unknown := set(a) - SWITCH_KEYS:
                raise ConfigError(f"{where}: unknown setting {', '.join(sorted(map(str, unknown)))} "
                                  f"(allowed: {', '.join(sorted(SWITCH_KEYS))})")
            for key in ("label", "key"):
                if key in a and (not isinstance(a[key], str) or not a[key]):
                    raise ConfigError(f"{where}: {key} must be a text, not {a[key]!r}")
            gpio = self._wired(where, a["gpio"])
            for other, o in out.items():
                if o["gpio"] == gpio or (o["key"] and o["key"] == a.get("key")):
                    raise ConfigError(f"{where}: has the same {'gpio' if o['gpio'] == gpio else 'key'} as {other}")
            out[name] = {"gpio": gpio, "label": a.get("label", name), "key": a.get("key")}
        return out

    def _wired(self, where, gpio):
        """The id of a GPIO input something can be wired to, checked."""
        sensor = self.sensors.get(gpio) if isinstance(gpio, int) and not isinstance(gpio, bool) else None
        if sensor is None or sensor["model"] != "wired":
            raise ConfigError(f"{where}: gpio must be the id of a gpio_input with model wired, not {gpio!r}")
        return gpio

    def _detectors(self, listed):
        """{name: {"part", "type", "detects", "hold" (s), "gpio", "min_force" or "range"}} of the
        top-level `sensors` section, checked."""
        if not isinstance(listed, dict):
            raise ConfigError(f"{self.path}: sensors must map the sensors' names to their settings")
        out = {}
        taken = {s["gpio"]: f"switches.{n}" for n, s in self.switches.items()}
        for name, a in listed.items():
            where = f"{self.path}: sensors.{name}"
            if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", name):
                raise ConfigError(f"{where}: a sensor's name must be of A-Z, a-z, 0-9, _ and -")
            kind = a.get("type") if isinstance(a, dict) else None
            if not isinstance(kind, str) or kind not in DETECTOR_TYPES:
                raise ConfigError(f"{where}: type must be {' or '.join(DETECTOR_TYPES)}, not {kind!r}")
            limit = DETECTOR_TYPES[kind]
            allowed = DETECTOR_KEYS | {limit}
            if unknown := set(a) - allowed:
                raise ConfigError(f"{where}: unknown setting {', '.join(sorted(map(str, unknown)))} "
                                  f"(allowed for {kind}: {', '.join(sorted(allowed))})")
            if missing := {"part", "gpio", limit} - set(a):
                raise ConfigError(f"{where} (type {kind}): give {', '.join(sorted(missing))}")
            part = a["part"]
            if not isinstance(part, str) or part not in self.parts:
                raise ConfigError(f"{where}: no part {part!r} in the model")
            if self.parts[part]["collision"] == "none":
                raise ConfigError(f"{where}: part {part} has collision none: a sensor senses with its collision shape")
            detects = a.get("detects", list(self.items))
            if not isinstance(detects, list) or not detects or any(
                    not isinstance(k, str) or k not in self.items for k in detects):
                raise ConfigError(f"{where}: detects must be a list of kinds of items "
                                  f"({', '.join(self.items) or 'there are none'}), not {detects!r}")
            hold = _number(where, "hold_ms", a.get("hold_ms", 0))
            if hold < 0:
                raise ConfigError(f"{where}: hold_ms must not be negative")
            gpio = self._wired(where, a["gpio"])
            if gpio in taken:
                raise ConfigError(f"{where}: has the same gpio as {taken[gpio]}")
            taken[gpio] = f"sensors.{name}"
            out[name] = {"part": part, "type": kind, "detects": detects, "hold": hold / 1000, "gpio": gpio,
                         limit: _number(where, limit, a[limit], positive=True)}
        return out

    def _trace(self, t, objects):
        """The trace section: the defaults of a recording (item_trace.py)."""
        where = f"{self.path}: trace"
        if not isinstance(t, dict) or set(t) - set(TRACE):
            raise ConfigError(f"{where}: takes {', '.join(TRACE)}")
        out = {**TRACE, **t}
        if not isinstance(out["parts"], list) or not all(isinstance(p, str) for p in out["parts"]):
            raise ConfigError(f"{where}: parts must be a list of part name patterns")
        for key in ("rate", "turn_deg"):
            out[key] = _number(where, key, out[key], positive=True)
        lift = out["lift"]
        if lift is not None:
            if not isinstance(lift, dict) or not {"parts", "rise"} <= set(lift) <= TRACE_LIFT:
                raise ConfigError(f"{where}.lift: takes parts, rise and notes (optional)")
            if not isinstance(lift["parts"], list) or not lift["parts"] \
                    or not all(isinstance(p, str) for p in lift["parts"]):
                raise ConfigError(f"{where}.lift: parts must be a list of part name patterns")
            if not isinstance(lift.get("notes", ""), str):
                raise ConfigError(f"{where}.lift: notes must be text")
            out["lift"] = {"notes": "", **lift, "rise": _number(f"{where}.lift", "rise", lift["rise"], positive=True)}
        self.warnings += [f"trace: {p} matches no part" for p in out["parts"] + (lift["parts"] if lift else [])
                          if not any(fnmatch.fnmatchcase(oid, p) for oid in objects)]
        return out

    def summary(self):
        kinds = {}
        for oid, s in self.parts.items():
            kinds.setdefault(s["type"], []).append(oid)
        return "; ".join([f"{k} {len(v)}" for k, v in kinds.items()]
                         + [f"items {k} up to {it['max']} (dynamic)" for k, it in self.items.items()]
                         + [f"devices {len(self.actuators)} actuators, {len(self.sensors)} sensors, "
                            f"{len(self.outputs)} outputs"])


def _item_collision(where, v):
    if v not in ITEM_COLLISIONS:
        raise ConfigError(f"{where}: collision must be one of {', '.join(ITEM_COLLISIONS)}, not {v!r}")
    return v


MAGNET_SETTINGS = {"grade", "north", "range"}  # and ring (with rings, optional) or grid


def _magnet(where, ms, keys):
    """A magnet's settings (a machine's or an item's), checked: a cylinder's have ring (and rings),
    a block's grid."""
    if not isinstance(ms, dict) or ("ring" in ms) == ("grid" in ms):
        raise ConfigError(f"{where}: give ring (a cylinder) or grid (a rectangular block), one of them")
    points = {"grid"} if "grid" in ms else {"ring"}
    if set(ms) - ({"rings"} if "ring" in ms else set()) != keys | points:
        raise ConfigError(f"{where}: takes {', '.join(sorted(keys | points))}, all of them"
                          + (", and rings (optional)" if "ring" in ms else ""))
    if ms["grade"] not in MAGNET_GRADES:
        raise ConfigError(f"{where}: grade must be one of {', '.join(MAGNET_GRADES)}, not {ms['grade']!r}")
    n = ms["north"]
    if not isinstance(n, list) or len(n) != 3:
        raise ConfigError(f"{where}: north must be [x, y, z]")
    n = [_number(where, "north", v) for v in n]
    if math.hypot(*n) == 0:
        raise ConfigError(f"{where}: north must not be [0, 0, 0]")

    def count(key, least, value):
        if isinstance(value, bool) or not isinstance(value, int) or value < least:
            raise ConfigError(f"{where}: {key} must be an integer of {least} or more, not {value!r}")
        return value

    shape = ({"grid": count("grid", 2, ms["grid"])} if "grid" in ms else
             {"ring": count("ring", 3, ms["ring"]), "rings": count("rings", 1, ms.get("rings", 1))})
    return {**ms, "north": n, **shape, "range": _number(where, "range", ms["range"], positive=True)}


def _drop(where, d):
    """Where POST /api/items drops the items: checked."""
    if not isinstance(d, dict):
        raise ConfigError(f"{where}: expected a mapping of settings, not {d!r}")
    unknown = set(d) - DROP_KEYS
    missing = DROP_KEYS - set(d)
    if unknown or missing:
        raise ConfigError(f"{where}: give exactly {', '.join(sorted(DROP_KEYS))}")
    c = d["center"]
    if not isinstance(c, list) or len(c) != 3:
        raise ConfigError(f"{where}: center must be [x, y, z] (m)")
    g = d["grid"]
    if (not isinstance(g, list) or len(g) != 2
            or any(isinstance(v, bool) or not isinstance(v, int) or v <= 0 for v in g)):
        raise ConfigError(f"{where}: grid must be [nx, ny], positive integers")
    gap = _number(where, "gap", d["gap"])
    if gap < 0:
        raise ConfigError(f"{where}: gap must not be negative")
    if d["face"] not in DROP_FACES:
        raise ConfigError(f"{where}: face must be one of {', '.join(DROP_FACES)}, not {d['face']!r}")
    return {"center": [_number(where, "center", v) for v in c], "grid": list(g), "gap": gap, "face": d["face"]}


def _actuator(where, a, joint):
    """One part's actuator, checked against its joint: the settings, plus `joint` and `limits`
    ((lower, upper), or None for a continuous joint); a stepper also `per_step` (the joint's
    travel for one full step: m or rad, signed by `positive`)."""
    if "type" in a:
        raise ConfigError(f"{where}: the kind of device is device ({' | '.join(ACTUATOR_TYPES)}), not type "
                          "(a part's type is the part's)")
    kind = a.get("device")
    if kind not in ACTUATOR_TYPES:
        raise ConfigError(f"{where}: device must be {' or '.join(ACTUATOR_TYPES)}, not {kind!r}")
    unknown = set(a) - ACTUATOR_KEYS[kind]
    if unknown:
        raise ConfigError(f"{where}: unknown setting {', '.join(sorted(map(str, unknown)))} for a {kind} "
                          f"(allowed: {', '.join(sorted(ACTUATOR_KEYS[kind]))})")
    did = a.get("id")
    if isinstance(did, bool) or not isinstance(did, int) or did < 0:
        raise ConfigError(f"{where}: id must be a device_id, an integer from 0, not {did!r}")
    # The checked actuator keeps its kind as `type` (as the devices' API names it)
    a = {**{k: v for k, v in a.items() if k != "device"}, "type": kind}
    return {"stepper": _stepper, "servo": _servo, "esc": _esc, "motor": _motor}[kind](where, a, joint)


def _stepper(where, a, joint):
    if joint.mimic or joint.type not in ("revolute", "continuous", "prismatic"):
        raise ConfigError(f"{where}: its joint {joint.name} ({joint.type}) cannot be driven by a stepper")
    for key in ("steps_per_rev", "positive", "disabled", "model"):
        if key not in a:
            raise ConfigError(f"{where}: {key} is required")
    spr = a["steps_per_rev"]
    if isinstance(spr, bool) or not isinstance(spr, int) or spr <= 0:
        raise ConfigError(f"{where}: steps_per_rev must be a positive integer, not {spr!r}")
    choices = {"positive": ("increase", "decrease"), "disabled": ("hold",), "model": ("ideal",)}
    for key, allowed in choices.items():
        if a[key] not in allowed:
            raise ConfigError(f"{where}: {key} must be {' or '.join(allowed)}, not {a[key]!r}")
    if joint.type == "prismatic":
        if "gear" in a or "lead_mm" not in a:
            raise ConfigError(f"{where}: its joint {joint.name} is prismatic: give lead_mm (mm per motor turn), not gear")
        per_step = _number(where, "lead_mm", a["lead_mm"], positive=True) / 1000 / spr
    else:
        if "lead_mm" in a or "gear" not in a:
            raise ConfigError(f"{where}: its joint {joint.name} turns: give gear (motor turns per joint turn), not lead_mm")
        per_step = 2 * math.pi / (_number(where, "gear", a["gear"], positive=True) * spr)
    if a["positive"] == "decrease":
        per_step = -per_step
    limits = None if joint.type == "continuous" else (joint.lower, joint.upper)
    return {**a, "joint": joint.name, "per_step": per_step, "limits": limits}


def _servo(where, a, joint):
    if joint.mimic or joint.type not in ("revolute", "prismatic"):
        raise ConfigError(f"{where}: its joint {joint.name} ({joint.type}) cannot be driven by a servo: "
                          "a revolute or prismatic joint with limits can")
    for key in ACTUATOR_KEYS["servo"] - {"id", "device", "angle_at_lower", "angle_at_upper", "angle_at_zero", "positive"}:
        if key not in a:
            raise ConfigError(f"{where}: {key} is required")
    for key in ("min_pulse_us", "max_pulse_us", "max_angle", "speed_dps"):
        _number(where, key, a[key], positive=True)
    if a["min_pulse_us"] >= a["max_pulse_us"]:
        raise ConfigError(f"{where}: min_pulse_us must be below max_pulse_us")
    shaft = {"angle_at_zero", "positive"} & set(a)
    linear = {"angle_at_lower", "angle_at_upper"} & set(a)
    if shaft and linear or not (shaft or linear):
        raise ConfigError(f"{where}: give angle_at_zero and positive (a joint on the servo's shaft) "
                          "or angle_at_lower and angle_at_upper, not both")
    a = dict(a)
    if shaft:
        if len(shaft) < 2:
            raise ConfigError(f"{where}: angle_at_zero and positive go together")
        if joint.type != "revolute":
            raise ConfigError(f"{where}: angle_at_zero is for a revolute joint on the servo's shaft, "
                              f"not {joint.name} ({joint.type}): give angle_at_lower and angle_at_upper")
        if a["positive"] not in ("increase", "decrease"):
            raise ConfigError(f"{where}: positive must be increase or decrease, not {a['positive']!r}")
        zero, sign = _number(where, "angle_at_zero", a["angle_at_zero"]), 1 if a["positive"] == "increase" else -1
        a["angle_at_lower"] = zero + sign * math.degrees(joint.lower)
        a["angle_at_upper"] = zero + sign * math.degrees(joint.upper)
        a["shaft"] = True
    else:
        if len(linear) < 2:
            raise ConfigError(f"{where}: angle_at_lower and angle_at_upper go together")
        a["shaft"] = False
    for key in ("angle_at_lower", "angle_at_upper"):
        v = _number(where, key, a[key])
        if not -1e-9 <= v <= a["max_angle"] + 1e-9:
            raise ConfigError(f"{where}: {key} must be within 0 and max_angle ({a['max_angle']}), not {v}"
                              + (" (from angle_at_zero and the joint's limits)" if a["shaft"] else ""))
    if a["angle_at_lower"] == a["angle_at_upper"]:
        raise ConfigError(f"{where}: angle_at_lower and angle_at_upper must differ")
    for key, allowed in {"signal_off": ("hold",), "model": ("ideal",)}.items():
        if a[key] not in allowed:
            raise ConfigError(f"{where}: {key} must be {' or '.join(allowed)}, not {a[key]!r}")
    if joint.lower >= joint.upper:
        raise ConfigError(f"{where}: its joint {joint.name} has no range ({joint.lower} to {joint.upper})")
    return {**a, "joint": joint.name, "limits": (joint.lower, joint.upper)}


def _esc(where, a, joint):
    """`speed`: the joint's speed at max_rpm (rad/s, signed by `positive`)."""
    if joint.mimic or joint.type != "continuous":
        raise ConfigError(f"{where}: its joint {joint.name} ({joint.type}) cannot be driven by an esc: "
                          "a continuous joint can")
    for key in ACTUATOR_KEYS["esc"] - {"id", "device"}:
        if key not in a:
            raise ConfigError(f"{where}: {key} is required")
    a = dict(a)
    for key in ("min_pulse_us", "max_pulse_us", "max_rpm", "time_constant_ms"):
        a[key] = _number(where, key, a[key], positive=True)
    if a["min_pulse_us"] >= a["max_pulse_us"]:
        raise ConfigError(f"{where}: min_pulse_us must be below max_pulse_us")
    for key, allowed in {"positive": ("increase", "decrease"), "signal_off": ("stop",), "model": ("ideal",)}.items():
        if a[key] not in allowed:
            raise ConfigError(f"{where}: {key} must be {' or '.join(allowed)}, not {a[key]!r}")
    speed = a["max_rpm"] * 2 * math.pi / 60
    return {**a, "joint": joint.name, "limits": None, "speed": speed if a["positive"] == "increase" else -speed}


def _motor(where, a, joint):
    """`speed`: the joint's speed at max_rpm (rad/s, signed by `positive`)."""
    if joint.mimic or joint.type != "continuous":
        raise ConfigError(f"{where}: its joint {joint.name} ({joint.type}) cannot be driven by a motor: "
                          "a continuous joint can")
    for key in ACTUATOR_KEYS["motor"] - {"id", "device"}:
        if key not in a:
            raise ConfigError(f"{where}: {key} is required")
    a = dict(a)
    for key in ("max_pulse_us", "max_rpm", "stall_torque"):
        a[key] = _number(where, key, a[key], positive=True)
    a["min_pulse_us"] = _number(where, "min_pulse_us", a["min_pulse_us"])
    if not 0 <= a["min_pulse_us"] < a["max_pulse_us"]:
        raise ConfigError(f"{where}: min_pulse_us must be from 0 to below max_pulse_us")
    for key, allowed in {"positive": ("increase", "decrease"), "signal_off": ("stop",), "model": ("ideal",)}.items():
        if a[key] not in allowed:
            raise ConfigError(f"{where}: {key} must be {' or '.join(allowed)}, not {a[key]!r}")
    speed = a["max_rpm"] * 2 * math.pi / 60
    return {**a, "joint": joint.name, "limits": None, "speed": speed if a["positive"] == "increase" else -speed}


def _sensor(where, a):
    """One part's sensor: the settings, checked."""
    kind = a.get("type")
    if kind not in SENSOR_TYPES:
        raise ConfigError(f"{where}: type must be {' or '.join(SENSOR_TYPES)}, not {kind!r} (pressure is not implemented yet)")
    if a.get("model") not in SENSOR_MODELS[kind]:
        raise ConfigError(f"{where}: model must be {' or '.join(SENSOR_MODELS[kind])}, not {a.get('model')!r}")
    needs = ENCODER if kind == "encoder" else MOTION_SENSORS.get(kind, set())
    unknown = set(a) - SENSOR_KEYS - needs
    if unknown:
        raise ConfigError(f"{where}: unknown setting {', '.join(sorted(unknown))} for a sensor of type {kind} "
                          f"(allowed: {', '.join(sorted(SENSOR_KEYS | needs))})")
    if missing := needs - set(a):
        raise ConfigError(f"{where} (type {kind}): give {', '.join(sorted(missing))}")
    a = {**a, **{k: _number(where, k, a[k], positive=True) for k in needs - {"link", "positive"}}}
    if kind == "encoder" and a["positive"] not in ("increase", "decrease"):
        raise ConfigError(f"{where}: positive must be increase or decrease, not {a['positive']!r}")
    if kind == "encoder" and (a["counts_per_rev"] % 1 or a["counts_per_rev"] > 1 << 24):
        raise ConfigError(f"{where}: counts_per_rev must be a whole number up to {1 << 24}, not {a['counts_per_rev']:g}")
    did = a["id"]
    if isinstance(did, bool) or not isinstance(did, int) or did < 0:
        raise ConfigError(f"{where}: id must be a device_id, an integer from 0, not {did!r}")
    return dict(a)


def _output(where, a):
    """One part's output: the settings, checked."""
    kind = a.get("type")
    if kind not in OUTPUT_TYPES:
        raise ConfigError(f"{where}: type must be {' or '.join(OUTPUT_TYPES)}, not {kind!r}")
    unknown = set(a) - OUTPUT_KEYS
    if unknown:
        raise ConfigError(f"{where}: unknown setting {', '.join(sorted(unknown))} (allowed: {', '.join(sorted(OUTPUT_KEYS))})")
    did = a["id"]
    if isinstance(did, bool) or not isinstance(did, int) or did < 0:
        raise ConfigError(f"{where}: id must be a device_id, an integer from 0, not {did!r}")
    if a.get("model") not in OUTPUT_MODELS:
        raise ConfigError(f"{where}: model must be {' or '.join(OUTPUT_MODELS)}, not {a.get('model')!r}")
    return dict(a)
