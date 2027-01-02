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

"""The devices of a machine (io_model.yaml, next to its phy_model.yaml, optional): what its actuators are, what each
Zephyr node has on its controllers, and what the machine's sensors, switches and lamps are wired to; and the recording
of the items' motion and the display. How the physics treats the parts, and which actuator moves which part and how,
are phy_model.yaml's (physics_config.py).

Each Zephyr node has peripherals of its own. An address is one of them, a controller or a sensor, and a port is which
one on that controller (the device_id and the channel of the interface, device_emulation/address.py): both count within
the node. So what is on a device is on one of a node: by the name that the node's section gives it, or by its
address. Units are as in phy_model.yaml: SI unless a key's name has another (_ms, _deg).

    devices:                     # what the actuators are, by name (below)
      sg90:
        type: servo
        params: {min_pulse_us: 500, max_pulse_us: 2500, max_angle_deg: 180, speed_dps: 600}
    nodes:
      "*":                       # all the nodes (below)
        actuators:               # the node's actuators, by name ([A-Za-z0-9_-]): which of devices each is, the address of
          arm_servo: {device: sg90, address: 0, port: 0}   # the PWM controller (servo, esc, motor) or the stepper
                                 # controller, and the port (the channel, the motor). A part's actuator names one (phy_model.yaml)
        gpio_inputs:             # its digital inputs (GPIO) that a switch or a sensor can turn on and off, by
          button_start: {address: 1, port: 0}     # name: the address of the GPIO controller and the port (the
          stopper_sensor: {address: 1, port: 1}   # pin). The node has them whatever is wired to them
        gpio_outputs:            # its digital outputs (GPIO) that a lamp can show, likewise
          lamp_ready: {address: 1, port: 2}
    sensors:                     # the machine's sensors, by name ([A-Za-z0-9_-])
      stopper:
        part: stopper_sensor     # the part it is on
        gpio_input: stopper_sensor   # what it is wired to
        type: contact
        params: {min_force: 0.2} # what only this type takes (SENSOR_PARAMS)
      imu:
        part: body
        address: 2
        type: imu
        params: {link: imu, rate_hz: 500}
    outputs:                     # the nodes' outputs that act on the parts, by name
      valve: {part: valve, address: 1, port: 3, type: gpio_output}

"*" stands for all the nodes when they are the same: the only one, or those that have a copy each of one part of the
machine and run one build (phy_model.yaml's model.nodes). Then what is on a node says no node: a sensor, an output or
an actuator is on the node of the part it is on, and a switch or a lamp is there for each node. Only what is on a part of
the machine as a whole (on none of model.nodes) gives node: the number of the node that has it, from 0. (A switch or a
lamp may too: then it is there once.) Further nodes, of another application, are written by their numbers next to "*".

When the nodes differ, each is written by its number, from 0, and all that is on one gives node:

    nodes:
      0:
        actuators: {arm_servo: {device: sg90, address: 0, port: 0}}
      1:
        actuators: {belt_servo: {device: sg90, address: 0, port: 0}}

The devices (the top-level `devices`): what each actuator is, whatever part it moves, by a name
the actuators refer to; a type, and in params the settings of that type (DEVICE_PARAMS):
  stepper      steps_per_rev. Not enabled, it holds its position too
  servo        a hobby servo on a PWM signal: min_pulse_us, max_pulse_us (the pulse widths of the
               angles 0 and max_angle_deg), max_angle_deg (degrees), speed_dps (degrees per second).
               Without a signal it holds its position
  esc          a brushless motor with its speed controller, on a PWM signal: min_pulse_us,
               max_pulse_us (the pulse widths of 0 and max_rpm; linear between), max_rpm,
               time_constant_ms (the speed follows the signal as a first-order lag, whatever the
               load). Without a signal it stops
  motor        a DC motor (with its gear) and its driver, on a PWM signal: min_pulse_us, max_pulse_us
               (the pulse widths of full speed backward and forward; standstill halfway, linear
               between), max_rpm (without a load), stall_torque (N m at standstill, at full signal:
               the torque falls linearly to 0 at the speed of the signal). Without a
               signal: as at standstill

Sensors of the items (ITEM_SENSORS; device_emulation/sensors.py): on or off, so one only knows which GPIO input it
is wired to: gpio_input, which of the node's gpio_inputs it turns on and off. The part (a component of the design) is where
the sensor is and what shape it has; it needs a collision shape. params:
  contact      an item pushes the part: min_force: N: pushed this hard or harder
  proximity    an item is near the part: range: m: from the part's surface to the item's
  both, optional: detects: the kinds of items it detects (default: all); hold_ms (default 0): it stays on this
               long after the last detection

Sensors that a node has itself: each has the address (or, when part is a pattern
(fnmatch: * and ?) that several parts match, a list of them in the order of the parts' names). params:
  hall, gpio_input   on a pin of a GPIO controller, so with a port too (one or a list, as address). Dummies, no
               params: the part is not watched: the sensor senses only what the backend's
               test API (POST /api/dummy_sensors/{node}/{device_id}/{channel}) says it does
  imu, optical_flow, magnetometer, position (MOTION_SENSORS; device_emulation/motion_sensors.py): the part's motion,
               ideal (no noise, no bias), with link: the link of the part that is the sensor (where it
               is, and its x, y, z), and rate_hz: samples per second (a whole number of physics steps each):
                 imu:   the angular velocity and the specific force (at rest: 1 g up)
                 optical_flow: a range finder and flow camera that looks along the link's -z: the
                        distance to what is there, up to max_range (m), and its own velocity along
                        its x and y
                 magnetometer: the magnetic field (phy_model.yaml world.mujoco.magnetic)
                 position: where the link is in the world, as from cameras round the room
  encoder      on a part that a joint turns, ideal, with rate_hz as above, counts_per_rev: the counts of
               a turn, and positive: increase or decrease: whether it counts up or down as the joint turns
               positive; it counts from the start of the frontend's session

Outputs: each has a part, an address and a port (or lists of them) as above, and a type:
  gpio_output  the backend keeps the output's level and moves nothing

Switches (switches.py): the push buttons a person operates in the browser, by name; on while held down. A
switch only knows which GPIO input it is wired to:

    switches:
      start:                     # the switch's name (the API's, [A-Za-z0-9_-])
        gpio_input: button_start # which of the node's gpio_inputs it turns on and off

How it looks, and its key, are in the project's panel (panel.js next to this file, docs/panel.md).

Lamps (device_emulation/lamps.py): shown in the browser, by name; lit while the GPIO output is active. A lamp
only knows which GPIO output it is wired to:

    lamps:
      ready:                     # the lamp's name ([A-Za-z0-9_-])
        gpio_output: lamp_ready  # which of the node's gpio_outputs lights it

How it looks is in the project's panel too.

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

Display (the viewer):

    display:
      tolerance: 0.00005         # m: how far the drawn meshes may be from the exported ones
                                 # (display_meshes.py); 0: draw the exported ones
      labels: {block: Block}     # the viewer's names for the kinds of items (default: the kind)
"""

import fnmatch
import re
from pathlib import Path

from device_emulation import address
from device_emulation.address import Address
from expand_nodes import ExpandError
from physics_config import DEVICE_KEYS, DEVICE_PARAMS, ConfigError, ZephyrNodes, _number, read_yaml, unfold

FILE = "io_model.yaml"
SECTIONS = ("devices", "nodes", "sensors", "outputs", "switches", "lamps", "trace", "display")
NODE_SECTIONS = ("actuators", "gpio_inputs", "gpio_outputs")     # what each of `nodes` has
GONE = {**{k: f"is now part of nodes: nodes: {{\"*\": {{{k}: ...}}}}" for k in NODE_SECTIONS},
        "address_offset": "is gone: each node has addresses of its own",
        "detectors": "is now part of sensors: the same names, with what only the type takes (min_force, range, "
                     "detects, hold_ms) in params"}
SENSOR_KEYS = {"part", "type", "node", "address"}     # a sensor that the frontend has (one on a GPIO pin has a port too), and what
                                         # its params need, by its type
MOTION_SENSORS = {"imu": {"link", "rate_hz"},   # those of a part's motion
                  "optical_flow": {"link", "rate_hz", "max_range"},
                  "magnetometer": {"link", "rate_hz"},
                  "position": {"link", "rate_hz"}}
SENSOR_PARAMS = {"hall": set(), "gpio_input": set(), **MOTION_SENSORS,     # pressure is planned (sim_frontend_api.yaml)
                 "encoder": {"rate_hz", "counts_per_rev", "positive"}}     # that of a joint's angle
ITEM_SENSOR_KEYS = {"part", "type", "node", "gpio_input"}     # a sensor of the items, and its params
ITEM_SENSORS = {"contact": "min_force", "proximity": "range"}     # what each type needs
ITEM_SENSOR_OPTIONS = {"detects", "hold_ms"}                      # and what both may have
SWITCH_KEYS = {"node", "gpio_input"}
LAMP_KEYS = {"node", "gpio_output"}
IN_PANEL = {"label", "key"}     # of a switch or a lamp: now in the project's panel
OUTPUT_KEYS = {"part", "type", "node", "address", "port"}
OUTPUT_TYPES = ("gpio_output",)
# the trace of the items' motion (item_trace.py), with its defaults
TRACE = {"parts": [], "rate": 100.0, "turn_deg": 20.0, "lift": None}
TRACE_LIFT = {"parts", "rise", "notes"}
DISPLAY = {"tolerance": 0.00005, "labels": {}}   # m; {kind of items: name}


def read(path):
    """The sections of the io_model.yaml at `path`; none when there is no such file."""
    return read_yaml(path, SECTIONS, GONE) if Path(path).exists() else {}


def nodes(path, data, machine):
    """The ZephyrNodes, with {section of NODE_SECTIONS: what is written there} of each, checked: those of the `nodes`
    section of `data` (read(path)). "*" stands for the nodes of model.nodes (`machine`: the machine's expand_nodes.Nodes),
    or for the only one."""
    listed, where = data.get("nodes") or {"*": {}}, f"{path}: nodes"
    if not isinstance(listed, dict):
        raise ConfigError(f'{where}: must map "*" (all the nodes) or the nodes\' numbers to what they have, not {listed!r}')
    out, same = {}, machine.count if "*" in listed else 0
    for number, sections in listed.items():
        if number != "*":
            if isinstance(number, bool) or not isinstance(number, int) or number < 0:
                raise ConfigError(f'{where}: {number!r} must be "*", or the number of a node, from 0')
            if number < machine.count and machine.count > 1:
                raise ConfigError(f"{where}.{number}: the nodes 0 to {machine.count - 1} are the same (phy_model.yaml model.nodes): "
                                  'write them as "*"')
            if same and machine.count == 1:
                raise ConfigError(f'{where}.{number}: "*" is for nodes that are all the same: write each by its number')
        sections = sections or {}
        if not isinstance(sections, dict) or set(sections) - set(NODE_SECTIONS):
            raise ConfigError(f"{where}.{number}: takes {', '.join(NODE_SECTIONS)}")
        out.update({n: sections for n in range(same)} if number == "*" else {number: sections})
    if list(listed) == [0]:
        raise ConfigError(f'{where}.0: write the only node as "*", and leave node out of what is on it')
    if machine.count > 1 and not same:
        raise ConfigError(f'{where}: write the nodes of phy_model.yaml\'s model.nodes as "*"')
    return ZephyrNodes(out, same)


def actuators(path, data, zephyr_nodes):
    """{(node, name): {"at": Address, "device": its name in `devices`, "spec": that device, unfolded}} of the nodes'
    `actuators`, checked. A device's values are checked when a part's actuator uses it."""
    devices = _devices(path, data.get("devices") or {})
    out = {}
    for node, sections in zephyr_nodes.items():
        where = f"{path}: nodes.{zephyr_nodes.key(node)}.actuators"
        for at, a in _channels(where, node, sections.get("actuators") or {}, "controller", device="sg90").items():
            if not isinstance(a["device"], str) or a["device"] not in devices:
                raise ConfigError(f"{where}.{a['name']}: device must name one of devices "
                                  f"({', '.join(devices) or 'there are none'}), not {a['device']!r}")
            out[node, a["name"]] = {"at": at, "device": a["device"], "spec": devices[a["device"]]}
    return out


def _devices(path, defs):
    """{name: device} of the `devices` section: each a type and the settings of that type (DEVICE_PARAMS), unfolded."""
    if not isinstance(defs, dict):
        raise ConfigError(f"{path}: devices must map device names to settings")
    out = {}
    for name, d in defs.items():
        where = f"{path}: devices.{name}"
        if not isinstance(d, dict) or d.get("type") not in DEVICE_PARAMS:
            raise ConfigError(f"{where}: give type ({' | '.join(DEVICE_PARAMS)}) and in params the settings of that type")
        out[str(name)] = unfold(where, d, DEVICE_KEYS, DEVICE_PARAMS[d["type"]], f"a device of type {d['type']}",
                                "; how it is fitted to a part goes in the part's actuator, in phy_model.yaml")
    return out


class IoConfig:
    """io_model.yaml resolved against a machine: `sensors` ({Address: sensor}: those that the frontend has, and the
    GPIO inputs), `item_sensors` ({name: sensor}: those of the items), `outputs` ({Address: output}: the parts' and
    the GPIO outputs), `switches`, `lamps`, `trace`, `display` and `warnings`. Settings are unfolded
    (physics_config.unfold). `path`: the file, `data`: its sections (read()); `config`: the machine's
    PhysicsConfig, which has the parts' actuators; `zephyr_nodes`: nodes()."""

    def __init__(self, path, data, config, model, zephyr_nodes):
        self.path = Path(path)
        self.nodes, self.zephyr_nodes = config.nodes, zephyr_nodes
        data = self._each_node(data)
        self.parts, self.items, self.actuators = config.parts, config.items, config.actuators
        self.timestep = config.world["mujoco"]["timestep"]
        written = [n for n in zephyr_nodes if n == 0 or n >= zephyr_nodes.same]     # those of "*" once
        self.warnings = [f"nodes.{zephyr_nodes.key(n)}.actuators: no part's actuator (phy_model.yaml) names {name}"
                         for (n, name), m in config.io_actuators.items() if n in written and m["at"] not in self.actuators]
        used = {m["device"] for m in config.io_actuators.values()}
        self.warnings += [f"devices: no actuator is {n}" for n in data.get("devices") or {} if str(n) not in used]
        actuators = {**{m["at"]: m["spec"] for m in config.io_actuators.values()}, **self.actuators}
        sensors = self._by_name(data, "sensors")
        items = {n: a for n, a in sensors.items() if a.get("type") in ITEM_SENSORS}
        listed = self._devices("sensors", {n: a for n, a in sensors.items() if n not in items}, _sensor)
        self._motion_sensors(listed, model)
        gpio = self._gpio("gpio_inputs", "gpio_input")
        gpio_out = self._gpio("gpio_outputs", "gpio_output")
        acting = self._devices("outputs", self._by_name(data, "outputs"), _output)
        kinds = (("in actuators", actuators), ("in gpio_inputs", gpio), ("in sensors", listed),
                 ("in gpio_outputs", gpio_out), ("in outputs", acting))
        for n, (what, ids) in enumerate(kinds):
            for other, other_ids in kinds[n + 1:]:
                if both := sorted(set(ids) & set(other_ids)):
                    raise ConfigError(f"{self.path}: {', '.join(at.as_written() for at in both)} is both {what} and {other}")
        self._controllers({at: a["type"] for _, ats in kinds for at, a in ats.items()})
        self.sensors = dict(sorted({**listed, **gpio}.items()))
        self.outputs = dict(sorted({**acting, **gpio_out}.items()))
        # {(node, name): Address}
        self.gpio_inputs, self.gpio_outputs = ({(at.node, d["name"]): at for at, d in ids.items()} for ids in (gpio, gpio_out))
        self.switches = self._switches(data.get("switches") or {})
        self.item_sensors = self._item_sensors(items)
        self.lamps = self._lamps(data.get("lamps") or {})
        wired = {s["gpio_input"] for s in (*self.switches.values(), *self.item_sensors.values())}
        lit = {s["gpio_output"] for s in self.lamps.values()}
        for key, ids, on in (("gpio_inputs", self.gpio_inputs, wired), ("gpio_outputs", self.gpio_outputs, lit)):
            self.warnings += [f"nodes.{zephyr_nodes.key(n)}.{key}: nothing is wired to {name}" for (n, name), at in ids.items()
                              if n in written and at not in on]
        self.trace = self._trace(data.get("trace") or {}, self.parts)
        self.display = self._display(data.get("display") or {})

    def _each_node(self, data):
        """The file's sections, with what is wired to the GPIO of each of the nodes written as "*" (it gives no node) written
        out for each: a switch or a lamp, and a sensor of the items on a part that each has. (_devices() does it for the
        devices of the parts.) What is written wrong is left as it is, for the checks."""
        out = {**data}
        for key in ("switches", "lamps", "sensors"):
            listed = data.get(key)
            if not isinstance(listed, dict):
                continue
            out[key] = {}
            for name, a in listed.items():
                if not isinstance(name, str) or not isinstance(a, dict) or "node" in a \
                        or key == "sensors" and a.get("type") not in ITEM_SENSORS:
                    out[key][name] = a
                    continue
                for i in range(self.zephyr_nodes.same):
                    own = {**a, "node": i}
                    if key == "sensors":
                        part = a.get("part")
                        if self.nodes.count > 1 and (i, part) not in self.nodes.names:
                            continue
                        own["part"] = self.nodes.names.get((i, part), part)
                    out[key][self.nodes.rename(name, i)] = own
                if name not in out[key]:     # on no part that the nodes have, or the nodes are not "*"
                    out[key][name] = a
        return out

    def _gpio(self, key, kind):
        """{Address: channel} of the nodes' sections `key` (`gpio_inputs` or `gpio_outputs`), checked."""
        # wired: an input is on and off as the switch or the sensor wired to it says (devices.GpioInput), and an
        # output lights the lamp wired to it (devices.GpioOutput)
        return {at: {**a, "type": kind, "wired": True, "part": None}
                for node, sections in self.zephyr_nodes.items()
                for at, a in _channels(f"{self.path}: nodes.{self.zephyr_nodes.key(node)}.{key}", node, sections.get(key) or {}, "GPIO controller").items()}

    def _by_name(self, data, key):
        """{name: settings} of the section `key` (`sensors` or `outputs`)."""
        listed = data.get(key) or {}
        if not isinstance(listed, dict):
            raise ConfigError(f"{self.path}: {key} must map the {key}' names to their settings")
        for name, a in listed.items():
            where = f"{self.path}: {key}.{name}"
            if isinstance(a, list):
                raise ConfigError(f"{where}: {key} are now written by name, not in a list for each part: "
                                  f"<name>: {{part: {name}, type: ..., ...}}")
            if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", name):
                raise ConfigError(f"{where}: a name must be of A-Z, a-z, 0-9, _ and -")
            if not isinstance(a, dict):
                raise ConfigError(f"{where}: expected a mapping of settings, not {a!r}")
            if not isinstance(a.get("type"), str):
                raise ConfigError(f"{where}: give its type")
        return listed

    def _devices(self, key, listed, check):
        """{Address: settings} of those of the section `key` that the frontend has ({name: settings}), each checked by
        `check`: one for each part that its `part` (a name pattern) matches."""
        out = {}
        for name, a in listed.items():
            where = f"{self.path}: {key}.{name}"
            a = check(where, a)
            pattern = a.get("part")
            channels = address.CONTROLLERS.get(a["type"]) is not None   # else a sensor, which is a device itself
            if not isinstance(pattern, str):
                raise ConfigError(f"{where}: part must be the name of a part, or a pattern, not {pattern!r}")
            if not any(self.nodes.matches(oid, pattern) for oid in self.parts):
                self.warnings.append(f"{key}.{name}: {pattern} matches no part")
                continue
            node = self.zephyr_nodes.of(where, a)
            try:
                fitted = self.nodes.addresses(where, self.parts, pattern, node, a.pop("address", None), a.pop("port", None))
            except ExpandError as e:
                raise ConfigError(str(e)) from None
            for oid, (node, did, channel) in fitted:
                if channels and channel is None:
                    raise ConfigError(f"{where}: give port too, the pin on the GPIO controller")
                at = _address(where, node, did, channel) if channels else _address(where, node, did)
                if at in out:
                    raise ConfigError(f"{where}: {at.as_written()} is that of {key}.{out[at]['name']} already")
                out[at] = {**a, "node": node, "id": did, **({"channel": channel} if channels else {}), "part": oid, "name": name}
        return dict(sorted(out.items()))

    def _controllers(self, types):
        """Each device is one thing: a controller of one type, or a sensor. `types`: {Address: type}."""
        devices = {}
        for at, kind in types.items():
            device = address.CONTROLLERS.get(kind, kind)
            other, first = devices.setdefault((at.node, at.device_id), (device, at))
            if other != device:
                raise ConfigError(f"{self.path}: node {at.node} address {at.device_id} is a {other} ({first.as_written()}: {types[first]}), so {at.as_written()} cannot "
                                  f"be a {kind}: give it an address of its own")

    def _motion_sensors(self, sensors, model):
        """The motion sensors (MOTION_SENSORS) and encoders among `sensors`, checked against the parts: each gets
        `every`, the physics steps between two samples."""
        dt = self.timestep
        links = {el.get("name") for el in model.root.findall("link")}
        for did, a in sensors.items():
            if a["type"] not in MOTION_SENSORS and a["type"] != "encoder":
                continue
            where = f"{self.path}: sensors.{a['name']} (type {a['type']})"
            if a["type"] == "encoder":
                a["joint"] = self.parts[a["part"]].get("joint")
                if a["joint"] is None or model.by_name[a["joint"]].type == "prismatic":
                    raise ConfigError(f"{where}: is for a part that a joint turns")
                self._every(where, a, dt)
                continue
            a["link"] = self.nodes.beside(a["link"], a["part"])
            if a["link"] not in links or model.object_of(a["link"])[0] != a["part"]:
                raise ConfigError(f"{where}: link must be a link fixed to the part, not {a['link']!r}")
            self._every(where, a, dt)

    def _every(self, where, a, dt):
        """The physics steps between two samples of a sensor, from its rate_hz."""
        every = 1 / (a["rate_hz"] * dt)
        a["every"] = round(every)
        if a["every"] < 1 or abs(every - a["every"]) > 1e-6 * every:
            raise ConfigError(f"{where}: rate_hz must be the physics rate ({1 / dt:g} Hz: phy_model.yaml world.mujoco.timestep) "
                              f"divided by a whole number, not {a['rate_hz']:g}")

    def _switches(self, listed):
        """{name: {"gpio_input": Address}} of the `switches` section, checked: each on a GPIO input
        of its own."""
        if not isinstance(listed, dict):
            raise ConfigError(f"{self.path}: switches must map the switches' names to their settings")
        out = {}
        for name, a in listed.items():
            where = f"{self.path}: switches.{name}"
            if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", name):
                raise ConfigError(f"{where}: a switch's name must be of A-Z, a-z, 0-9, _ and -")
            _renamed(where, a)
            if not isinstance(a, dict) or "gpio_input" not in a:
                raise ConfigError(f"{where}: give the gpio_input it is wired to")
            _in_panel(where, a)
            if unknown := set(a) - SWITCH_KEYS:
                raise ConfigError(f"{where}: unknown setting {', '.join(sorted(map(str, unknown)))} "
                                  f"(allowed: {', '.join(sorted(SWITCH_KEYS))})")
            gpio = self._wired(where, a, "gpio_input", self.gpio_inputs)
            for other, o in out.items():
                if o["gpio_input"] == gpio:
                    raise ConfigError(f"{where}: has the same gpio_input as {other}")
            out[name] = {"gpio_input": gpio}
        return out

    def _lamps(self, listed):
        """{name: {"gpio_output": Address}} of the `lamps` section, checked."""
        if not isinstance(listed, dict):
            raise ConfigError(f"{self.path}: lamps must map the lamps' names to their settings")
        out = {}
        for name, a in listed.items():
            where = f"{self.path}: lamps.{name}"
            if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", name):
                raise ConfigError(f"{where}: a lamp's name must be of A-Z, a-z, 0-9, _ and -")
            if not isinstance(a, dict) or "gpio_output" not in a:
                raise ConfigError(f"{where}: give the gpio_output it is wired to")
            _in_panel(where, a)
            if unknown := set(a) - LAMP_KEYS:
                raise ConfigError(f"{where}: unknown setting {', '.join(sorted(map(str, unknown)))} "
                                  f"(allowed: {', '.join(sorted(LAMP_KEYS))})")
            out[name] = {"gpio_output": self._wired(where, a, "gpio_output", self.gpio_outputs)}
        return out

    def _wired(self, where, a, key, ids):
        """The Address of the GPIO input or output (`key`) that `a` is wired to: of its node, named there. `ids`: {(node,
        name): Address}."""
        node, name = self.zephyr_nodes.of(where, a), a[key]
        if node is None:     # _each_node() has written out the others
            raise ConfigError(f"{where}: part {a['part']} is of the machine as a whole, not of each node (model.nodes): give "
                              "node, the number of the Zephyr node that has the input")
        ids = {m: at for (n, m), at in ids.items() if n == node}
        if not isinstance(name, str) or name not in ids:
            raise ConfigError(f"{where}: {key} must name one of the {key}s of nodes.{self.zephyr_nodes.key(node)} "
                              f"({', '.join(ids) or 'there are none'}), not {name!r}")
        return ids[name]

    def _item_sensors(self, listed):
        """{name: {"part", "type", "detects", "hold" (s), "gpio_input", "min_force" or "range"}} of the sensors
        of the items among `sensors`, checked."""
        out = {}
        taken = {s["gpio_input"]: f"switches.{n}" for n, s in self.switches.items()}
        for name, a in listed.items():
            kind = a["type"]
            where = f"{self.path}: sensors.{name} (type {kind})"
            _renamed(where, a)
            limit = ITEM_SENSORS[kind]
            a = unfold(where, a, ITEM_SENSOR_KEYS, ITEM_SENSOR_OPTIONS | {limit}, f"a {kind} sensor")
            if missing := ITEM_SENSOR_KEYS - {"node"} - set(a):
                raise ConfigError(f"{where}: give {', '.join(sorted(missing))}")
            if limit not in a:
                raise ConfigError(f"{where}: params: give {limit}")
            part = a["part"]
            if not isinstance(part, str) or part not in self.parts:
                raise ConfigError(f"{where}: no part {part!r} in the model")
            if self.parts[part]["collision"] == "none":
                raise ConfigError(f"{where}: part {part} has collision none: it senses with its collision shape")
            detects = a.get("detects", list(self.items))
            if not isinstance(detects, list) or not detects or any(
                    not isinstance(k, str) or k not in self.items for k in detects):
                raise ConfigError(f"{where}: detects must be a list of kinds of items "
                                  f"({', '.join(self.items) or 'there are none'}), not {detects!r}")
            hold = _number(where, "hold_ms", a.get("hold_ms", 0))
            if hold < 0:
                raise ConfigError(f"{where}: hold_ms must not be negative")
            gpio = self._wired(where, a, "gpio_input", self.gpio_inputs)
            if gpio in taken:
                raise ConfigError(f"{where}: has the same gpio_input as {taken[gpio]}")
            taken[gpio] = f"sensors.{name}"
            out[name] = {"part": part, "type": kind, "detects": detects, "hold": hold / 1000, "gpio_input": gpio,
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
        for t in (out, out["lift"]):
            if t:
                t["parts"] = self.nodes.spread(t["parts"], objects)
        self.warnings += [f"trace: {p} matches no part" for p in out["parts"] + (lift["parts"] if lift else [])
                          if not any(fnmatch.fnmatchcase(oid, p) for oid in objects)]
        return out

    def _display(self, d):
        """{"tolerance" (m), "labels" {kind of items: the viewer's name}} of the `display` section, checked."""
        where = f"{self.path}: display"
        if not isinstance(d, dict) or set(d) - set(DISPLAY):
            raise ConfigError(f"{where}: takes {', '.join(DISPLAY)}")
        tolerance = _number(where, "tolerance", d.get("tolerance", DISPLAY["tolerance"]))
        if not 0 <= tolerance < float("inf"):
            raise ConfigError(f"{where}: tolerance must be 0 (draw the exported meshes) or more, not {tolerance!r}")
        labels = d.get("labels") or {}
        if not isinstance(labels, dict):
            raise ConfigError(f"{where}.labels: must map kinds of items to their names")
        if unknown := [k for k in labels if k not in self.items]:
            raise ConfigError(f"{where}.labels: no kind of items {', '.join(map(str, unknown))} "
                              f"({', '.join(self.items) or 'there are none'})")
        return {"tolerance": tolerance, "labels": {k: str(labels.get(k) or k) for k in self.items}}


def _renamed(where, a):
    if isinstance(a, dict) and "gpio" in a:
        raise ConfigError(f"{where}: gpio is now gpio_input")


def _in_panel(where, a):
    if moved := sorted(IN_PANEL & set(a)):
        raise ConfigError(f"{where}: {' and '.join(moved)} now go in the project's panel, panel.js (docs/panel.md)")


def _channels(where, node, listed, controller, **more):
    """{Address: {"node", "id", "channel", "name"}} of a section of a node that gives names to the ports of the frontend's controllers,
    checked. `controller`: what its addresses are of; `more`: {another setting that each needs: an example of it}."""
    example = "{" + "".join(f"{k}: {v}, " for k, v in more.items()) + "address: 1, port: 0}"
    if not isinstance(listed, dict):
        raise ConfigError(f"{where}: must map names to addresses and ports, as <name>: {example}, not {listed!r}")
    out = {}
    for name, a in listed.items():
        if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", name):
            raise ConfigError(f"{where}.{name}: a name must be of A-Z, a-z, 0-9, _ and -")
        if not isinstance(a, dict) or set(a) != {"address", "port", *more}:
            raise ConfigError(f"{where}.{name}: give {''.join(f'{k}, ' for k in more)}the {controller}'s address and "
                              f"the port on it, as {example}, not {a!r}")
        at = _address(f"{where}.{name}", node, a["address"], a["port"])
        if at in out:
            raise ConfigError(f"{where}.{name}: {at.as_written()} is that of {out[at]['name']} already")
        out[at] = {**{k: a[k] for k in more}, "node": node, "id": at.device_id, "channel": at.channel, "name": name}
    return dict(sorted(out.items()))


def _address(where, node, did, channel=None):
    """The Address of a channel, or (without one) of a device that has none, checked."""
    if wrong := address.check(did, 0 if channel is None else channel):
        raise ConfigError(f"{where}: {wrong}")
    return Address(node, did) if channel is None else Address(node, did, channel)


def _sensor(where, a):
    """A sensor that the frontend has: its settings, checked and unfolded."""
    kind = a["type"]
    if kind not in SENSOR_PARAMS:
        raise ConfigError(f"{where}: type must be {' or '.join((*ITEM_SENSORS, *SENSOR_PARAMS))}, not {kind!r} "
                          "(pressure is not implemented yet)")
    where = f"{where} (type {kind})"
    needs = SENSOR_PARAMS[kind]
    on_pin = kind in address.CONTROLLERS
    a = unfold(where, a, SENSOR_KEYS | ({"port"} if on_pin else set()), needs, f"a sensor of type {kind}")
    if missing := needs - set(a):
        raise ConfigError(f"{where}: params: give {', '.join(sorted(missing))}")
    a = {**a, **{k: _number(where, k, a[k], positive=True) for k in needs - {"link", "positive"}}}
    if kind == "encoder" and a["positive"] not in ("increase", "decrease"):
        raise ConfigError(f"{where}: positive must be increase or decrease, not {a['positive']!r}")
    if kind == "encoder" and (a["counts_per_rev"] % 1 or a["counts_per_rev"] > 1 << 24):
        raise ConfigError(f"{where}: counts_per_rev must be a whole number up to {1 << 24}, not {a['counts_per_rev']:g}")
    return a


def _output(where, a):
    """An output that acts on a part: its settings, checked."""
    kind = a["type"]
    if kind not in OUTPUT_TYPES:
        raise ConfigError(f"{where}: type must be {' or '.join(OUTPUT_TYPES)}, not {kind!r}")
    return unfold(where, a, OUTPUT_KEYS, set(), f"an output of type {kind}")
