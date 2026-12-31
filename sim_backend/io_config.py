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

"""What of a machine does not bear on the physics (io_model.yaml, next to its phy_model.yaml, optional): the
frontend's inputs and outputs besides the motors, what turns the inputs on and off, the recording of the
items' motion and the display. How the physics treats the parts, and the motors that move them, are
phy_model.yaml's (physics_config.py).

The device ids here and those of phy_model.yaml's actuators are one numbering: each is one device. Units are as in
phy_model.yaml: SI unless a key's name has another (_ms, _deg).

    gpio_inputs:                 # the frontend's digital inputs (GPIO) that a switch or a sensor can turn on and
      button_start: 20           # off: the device_id by name ([A-Za-z0-9_-]). The frontend has them whatever is
      stopper_sensor: 21         # wired to them
    gpio_outputs: {lamp_ready: 22}   # the frontend's digital outputs (GPIO) that a lamp can show, likewise
    sensors:                     # the machine's sensors, by name ([A-Za-z0-9_-])
      stopper:
        part: stopper_sensor     # the part it is on
        type: contact
        params: {min_force: 0.2} # what only this type takes (SENSOR_PARAMS)
        gpio_input: stopper_sensor
      imu:
        part: body
        type: imu
        params: {link: imu, rate_hz: 500}
        id: 2
    outputs:                     # the frontend's outputs that act on the parts, by name
      valve: {part: valve, type: gpio_output, id: 3}

Sensors of the items (ITEM_SENSORS; device_emulation/sensors.py): on or off, so one only knows which GPIO input it
is wired to, gpio_input: which of gpio_inputs it turns on and off. The part (a component of the design) is where
the sensor is and what shape it has; it needs a collision shape. params:
  contact      an item pushes the part: min_force: N: pushed this hard or harder
  proximity    an item is near the part: range: m: from the part's surface to the item's
  both, optional: detects: the kinds of items it detects (default: all); hold_ms (default 0): it stays on this
               long after the last detection

Sensors that are devices of the frontend themselves: each has an id and may give its model (default,
and only, what is said here), id: a device_id (or, when part is a pattern
(fnmatch: * and ?) that several parts match, a list of them in the order of the parts' names). params:
  hall, gpio_input   model dummy, no params: the part is not watched: the sensor senses only what the backend's
               test API (POST /api/dummy_sensors/{device_id}) says it does
  imu, optical_flow, magnetometer, position (MOTION_SENSORS; device_emulation/motion_sensors.py): the part's motion,
               model ideal (no noise, no bias), with link: the link of the part that is the sensor (where it
               is, and its x, y, z), and rate_hz: samples per second (a whole number of physics steps each):
                 imu:   the angular velocity and the specific force (at rest: 1 g up)
                 optical_flow: a range finder and flow camera that looks along the link's -z: the
                        distance to what is there, up to max_range (m), and its own velocity along
                        its x and y
                 magnetometer: the magnetic field (phy_model.yaml world.mujoco.magnetic)
                 position: where the link is in the world, as from cameras round the room
  encoder      on a part that a joint turns, model ideal, with rate_hz as above, counts_per_rev: the counts of
               a turn, and positive: increase or decrease: whether it counts up or down as the joint turns
               positive; it counts from the start of the frontend's session

Outputs: each has a part, an id (or a list of them) as above, a type (gpio_output) and a model:
  dummy        the backend keeps the output's level and moves nothing

Switches (switches.py): the push buttons a person operates in the browser, by name; on while held down. A
switch only knows which GPIO input it is wired to:

    switches:
      start:                     # the switch's name (the API's, [A-Za-z0-9_-])
        gpio_input: button_start # which of gpio_inputs it turns on and off

How it looks, and its key, are in the project's panel (panel.js next to this file, docs/panel.md).

Lamps (device_emulation/lamps.py): shown in the browser, by name; lit while the GPIO output is active. A lamp
only knows which GPIO output it is wired to:

    lamps:
      ready:                     # the lamp's name ([A-Za-z0-9_-])
        gpio_output: lamp_ready  # which of gpio_outputs lights it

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

from expand_units import ExpandError
from physics_config import ConfigError, _number, read_yaml, unfold

FILE = "io_model.yaml"
SECTIONS = ("gpio_inputs", "gpio_outputs", "sensors", "outputs", "switches", "lamps", "trace", "display")
GONE = {"detectors": "is now part of sensors: the same names, with what only the type takes (min_force, range, "
                     "detects, hold_ms) in params"}
SENSOR_KEYS = {"part", "type", "model", "id"}     # a sensor that is a device, and what its params need, by its type
MOTION_SENSORS = {"imu": {"link", "rate_hz"},   # those of a part's motion
                  "optical_flow": {"link", "rate_hz", "max_range"},
                  "magnetometer": {"link", "rate_hz"},
                  "position": {"link", "rate_hz"}}
SENSOR_PARAMS = {"hall": set(), "gpio_input": set(), **MOTION_SENSORS,     # pressure is planned (sim_frontend_api.yaml)
                 "encoder": {"rate_hz", "counts_per_rev", "positive"}}     # that of a joint's angle
ITEM_SENSOR_KEYS = {"part", "type", "gpio_input"}     # a sensor of the items, and its params
ITEM_SENSORS = {"contact": "min_force", "proximity": "range"}     # what each type needs
ITEM_SENSOR_OPTIONS = {"detects", "hold_ms"}                      # and what both may have
SWITCH_KEYS = {"gpio_input"}
LAMP_KEYS = {"gpio_output"}
IN_PANEL = {"label", "key"}     # of a switch or a lamp: now in the project's panel
# The models of each type; the first is that of one that does not say
SENSOR_MODELS = {"hall": ("dummy",), "gpio_input": ("dummy",), "encoder": ("ideal",), **{k: ("ideal",) for k in MOTION_SENSORS}}
OUTPUT_KEYS = {"part", "type", "model", "id"}
OUTPUT_TYPES = ("gpio_output",)
OUTPUT_MODELS = ("dummy",)
# the trace of the items' motion (item_trace.py), with its defaults
TRACE = {"parts": [], "rate": 100.0, "turn_deg": 20.0, "lift": None}
TRACE_LIFT = {"parts", "rise", "notes"}
DISPLAY = {"tolerance": 0.00005, "labels": {}}   # m; {kind of items: name}


class IoConfig:
    """io_model.yaml resolved against a machine: `sensors` ({device_id: sensor}: those that are devices, and the
    GPIO inputs), `item_sensors` ({name: sensor}: those of the items), `outputs` ({device_id: output}: the parts' and
    the GPIO outputs), `switches`, `lamps`, `trace`, `display` and `warnings`. Settings are unfolded
    (physics_config.unfold). `path`: the file, which may be missing (then there are none); `config`: the machine's
    PhysicsConfig."""

    def __init__(self, path, config, model):
        self.path = Path(path)
        self.units = config.units
        data = self._each_unit(read_yaml(self.path, SECTIONS, GONE) if self.path.exists() else {})
        self.parts, self.items, self.actuators = config.parts, config.items, config.actuators
        self.timestep = config.world["mujoco"]["timestep"]
        self.warnings = []
        sensors = self._by_name(data, "sensors")
        items = {n: a for n, a in sensors.items() if a.get("type") in ITEM_SENSORS}
        listed = self._devices("sensors", {n: a for n, a in sensors.items() if n not in items}, _sensor)
        self._motion_sensors(listed, model)
        gpio = self._gpio(data, "gpio_inputs", "gpio_input")
        gpio_out = self._gpio(data, "gpio_outputs", "gpio_output")
        acting = self._devices("outputs", self._by_name(data, "outputs"), _output)
        kinds = (("an actuator (phy_model.yaml)", self.actuators), ("in gpio_inputs", gpio), ("in sensors", listed),
                 ("in gpio_outputs", gpio_out), ("in outputs", acting))
        for n, (what, ids) in enumerate(kinds):
            for other, other_ids in kinds[n + 1:]:
                if both := sorted(set(ids) & set(other_ids)):
                    raise ConfigError(f"{self.path}: device {', '.join(map(str, both))} is both {what} and {other}")
        self.sensors = dict(sorted({**listed, **gpio}.items()))
        self.outputs = dict(sorted({**acting, **gpio_out}.items()))
        self.gpio_inputs, self.gpio_outputs = ({d["name"]: did for did, d in ids.items()} for ids in (gpio, gpio_out))
        self.switches = self._switches(data.get("switches") or {})
        self.item_sensors = self._item_sensors(items)
        self.lamps = self._lamps(data.get("lamps") or {})
        wired = {s["gpio_input"] for s in (*self.switches.values(), *self.item_sensors.values())}
        self.warnings += [f"gpio_inputs: nothing is wired to {n}" for n, d in self.gpio_inputs.items() if d not in wired]
        lit = {s["gpio_output"] for s in self.lamps.values()}
        self.warnings += [f"gpio_outputs: nothing is wired to {n}" for n, d in self.gpio_outputs.items() if d not in lit]
        self.trace = self._trace(data.get("trace") or {}, self.parts)
        self.display = self._display(data.get("display") or {})

    def _each_unit(self, data):
        """The file's sections, with those by name that are written for the first unit written out for each of the others
        (model.units): each has GPIO inputs and outputs of its own, and what is wired to them. (_devices() does it for the
        devices of the parts.) What is written wrong is left as it is, for the checks."""
        if not self.units.each or self.units.count == 1:
            return data

        def section(key):
            return data[key] if isinstance(data.get(key), dict) else {}

        out = {**data}
        for unit in range(1, self.units.count):
            def own(name):
                return self.units.rename(name, unit) if isinstance(name, str) else name

            for key in ("gpio_inputs", "gpio_outputs"):
                if section(key):
                    try:
                        out[key] = {**out[key], **{own(n): self.units.device_id(f"{self.path}: {key}.{n}", did, unit)
                                                   for n, did in section(key).items()}}
                    except ExpandError as e:
                        raise ConfigError(str(e)) from None
            for key, gpio in (("switches", "gpio_input"), ("lamps", "gpio_output"), ("sensors", "gpio_input")):
                wired = {n: a for n, a in section(key).items() if isinstance(a, dict) and gpio in a}
                if key == "sensors":  # of the items; one on a part of the machine as a whole is there once
                    wired = {n: {**a, "part": self.units.names[unit, a["part"]]} for n, a in wired.items()
                             if a.get("type") in ITEM_SENSORS and (unit, a.get("part")) in self.units.names}
                if wired:
                    out[key] = {**out[key], **{own(n): {**a, gpio: own(a[gpio])} for n, a in wired.items()}}
        return out

    def _gpio(self, data, key, kind):
        """{device_id: device} of the section `key` (`gpio_inputs` or `gpio_outputs`), checked."""
        ids = data.get(key) or {}
        where = f"{self.path}: {key}"
        if not isinstance(ids, dict):
            raise ConfigError(f"{where}: must map names to device ids, as {{button_start: 20}}, not {ids!r}")
        out = {}
        # wired: an input is on and off as the switch or the sensor wired to it says (devices.GpioInput), and an
        # output lights the lamp wired to it (devices.GpioOutput)
        for name, did in ids.items():
            if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", name):
                raise ConfigError(f"{where}.{name}: a name must be of A-Z, a-z, 0-9, _ and -")
            _device_id(f"{where}.{name}", did)
            if did in out:
                raise ConfigError(f"{where}.{name}: device {did} is that of {out[did]['name']} already")
            out[did] = {"id": did, "type": kind, "model": "wired", "part": None, "name": name}
        return dict(sorted(out.items()))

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
        """{device_id: device} of those of the section `key` that are devices ({name: settings}), each checked by
        `check`: one for each part that its `part` (a name pattern) matches."""
        out = {}
        for name, a in listed.items():
            where = f"{self.path}: {key}.{name}"
            a = check(where, a)
            pattern, ids = a.get("part"), a.get("id")
            if not isinstance(pattern, str):
                raise ConfigError(f"{where}: part must be the name of a part, or a pattern, not {pattern!r}")
            if not any(self.units.matches(oid, pattern) for oid in self.parts):
                self.warnings.append(f"{key}.{name}: {pattern} matches no part")
                continue
            try:
                fitted = self.units.device_ids(where, self.parts, pattern, ids)
            except ExpandError as e:
                raise ConfigError(str(e)) from None
            for oid, did in fitted:
                _device_id(where, did)
                if did in out:
                    raise ConfigError(f"{where}: device {did} is that of {key}.{out[did]['name']} already")
                out[did] = {**a, "id": did, "part": oid, "name": name}
        return dict(sorted(out.items()))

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
            a["link"] = self.units.beside(a["link"], a["part"])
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
        """{name: {"gpio_input"}} of the `switches` section, checked: each on a GPIO input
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
        """{name: {"gpio_output"}} of the `lamps` section, checked."""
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
        """The id of the GPIO input or output (`key`) that `a` is wired to: named there, one of `ids` {name: id}."""
        name = a[key]
        if not isinstance(name, str) or name not in ids:
            raise ConfigError(f"{where}: {key} must name one of {key}s "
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
            if missing := ITEM_SENSOR_KEYS - set(a):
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
                t["parts"] = self.units.spread(t["parts"], objects)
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


def _device_id(where, did):
    if isinstance(did, bool) or not isinstance(did, int) or did < 0:
        raise ConfigError(f"{where}: id must be a device_id, an integer from 0, not {did!r}")


def _sensor(where, a):
    """A sensor that is a device: its settings, checked and unfolded."""
    kind = a["type"]
    if kind not in SENSOR_PARAMS:
        raise ConfigError(f"{where}: type must be {' or '.join((*ITEM_SENSORS, *SENSOR_PARAMS))}, not {kind!r} "
                          "(pressure is not implemented yet)")
    where = f"{where} (type {kind})"
    needs = SENSOR_PARAMS[kind]
    a = unfold(where, a, SENSOR_KEYS, needs, f"a sensor of type {kind}")
    if kind == "gpio_input" and a.get("model") == "wired":
        raise ConfigError(f"{where}: a gpio_input that a switch or a sensor turns on goes in gpio_inputs")
    a = {"model": SENSOR_MODELS[kind][0], **a}
    if a["model"] not in SENSOR_MODELS[kind]:
        raise ConfigError(f"{where}: model must be {' or '.join(SENSOR_MODELS[kind])}, not {a['model']!r}")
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
    a = {"model": OUTPUT_MODELS[0], **unfold(where, a, OUTPUT_KEYS, set(), f"an output of type {kind}")}
    if a["model"] not in OUTPUT_MODELS:
        raise ConfigError(f"{where}: model must be {' or '.join(OUTPUT_MODELS)}, not {a['model']!r}")
    return a
