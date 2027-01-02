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

"""The peripherals of the Zephyr nodes, as the Sim Frontend I/F has them (sim_frontend_api.yaml): their sessions,
their inputs and the messages back.

Each node (on Renode) has peripherals of its own, and the backend emulates a set of them for each (`Node`): controllers
(GPIO, PWM, stepper), with what is connected to them on their channels, and motion sensors. A node connects to the
backend's WebSocket and starts its session: it says which node it is and which of its devices it runs. The session
lasts as long as the connection, and what the connection says is about that node's devices only: device ids count
within the node. `DeviceHub` has the nodes, and is where the rest of the backend gets at them, by Address (node, device
and channel: address.py): the physics moves and reads the parts that are on them.

While a session holds a device, what is on it moves its part (`drive`, called by the simulation each tick) and the part
takes no targets. The classes below are what is on one channel, or a motion sensor:
a stepper is enabled or not, steps in a direction, with a microstep resolution, by step pulses
(their running count and their current interval); a servo takes the pulse width and period of
its PWM signal, and so do an ESC (the speed controller of a brushless motor) and a DC motor's driver;
what pins a driver board has is the frontend's business. What the actuators are, and which
device of which node is which actuator, sensor and output, is io_model.yaml's; which part an actuator moves, and how, phy_model.yaml's.

Sensors: a hall sensor or a GPIO input is active or not and counts its changes (`edges`); the
frontend gets a hall sensor's as a hall message, a GPIO input's as a gpio_input message. A dummy one
senses what the backend's test API sets (`set_dummy`); each change goes to the session that
holds the sensor as a message, and a session starts with the current value of each of its
sensors. A wired GPIO input is on or off as the backend's part it is wired to says
(`set_gpio`; what that is, the hub does not know). A motion sensor (an imu, an optical_flow, a magnetometer, a
position, an encoder: motion_sensors.py) samples at its rate: each sample goes to the session that holds it (`sample`).

Outputs: a GPIO output is active or not, as the frontend says. The hub only keeps it.

Messages to a frontend go through the session's `outbox` (a function that takes a message, a
dict, and must not block: the connection's handler sends them in order).

Threads: the requests (FastAPI's thread pool and event loop) and the simulation thread share
the hub under its lock. The simulation thread calls `drive` with the simulation's lock held;
the hub never takes that lock.
"""

import math
import secrets
import threading

from device_emulation.address import CONTROLLERS, place

WRAP = 1 << 32  # step counts wrap at 2^32


class DeviceError(Exception):
    """A refused request or message: `status` is the HTTP status of a request."""

    def __init__(self, status, detail):
        super().__init__(detail)
        self.status = status
        self.detail = detail


def place_of(spec):
    return place(spec["id"], spec.get("channel", -1))


def ids(spec):
    """What a message and a state say of whose they are, on their node."""
    return {"device_id": spec["id"], **({"channel": spec["channel"]} if "channel" in spec else {})}


class Stepper:
    """A stepper of an actuator (physics_config._actuator): its inputs and its position, in
    full steps from where the part was when the session started.

    The position is exact at each message (the pulses since the last one, with the settings
    they were made with) and, between messages, runs on at the pulse interval. A message
    that changes the direction, the microstep resolution or the enable while pulses run
    carries the count up to the change (sim_frontend_api.yaml)."""

    type = "stepper"
    message = "stepper"

    def __init__(self, spec):
        self.spec = spec
        self.reset()

    def reset(self):
        self.enabled = False
        self.direction = "positive"
        self.microstep = 1
        self.count = 0
        self.interval_ns = 0
        self.steps = 0.0      # full steps at the last count (pulses with the motor enabled)
        self.since = 0.0      # when the last count was given
        self.lost = 0.0       # full steps lost at the joint's limits (the part stops there), signed
        self.lost_total = 0.0  # the same, every loss counted (for checking)
        self.origin = None    # the joint's value when the session started (set by `drive`)
        self.value = None     # the joint's value the device gave at the last tick
        self.top_speed = 0.0  # speed(): the joint's speed at the last pulse interval

    def _running(self):
        return self.enabled and self.interval_ns > 0

    def raw_steps(self, now):
        """Full steps from the counts, and between messages from the pulse interval."""
        steps = self.steps
        if self._running():
            pulses = (now - self.since) * 1e9 / self.interval_ns
            steps += (1 if self.direction == "positive" else -1) * pulses / self.microstep
        return steps

    def apply(self, inputs, now):
        """Take a message's inputs (sim_frontend_api.yaml StepperInputs, as a dict)."""
        changes = {k for k in ("enabled", "direction", "microstep")
                   if k in inputs and inputs[k] != getattr(self, k)}
        if changes and self.interval_ns > 0 and "step" not in inputs:
            raise DeviceError(422, f"{place_of(self.spec)}: {', '.join(sorted(changes))} changed while "
                                   "pulses run: give step.count up to the change in the same message")
        if "step" in inputs:
            count, interval = inputs["step"]["count"], inputs["step"]["interval_ns"]
            if self.enabled:  # the pulses since the last count, made with the settings before this message
                pulses = (count - self.count) % WRAP
                self.steps += (1 if self.direction == "positive" else -1) * pulses / self.microstep
                self._stop_at_limits()
            self.count, self.interval_ns, self.since = count, interval, now
        for key in ("enabled", "direction", "microstep"):
            if key in inputs:
                setattr(self, key, inputs[key])

    def _stop_at_limits(self):
        """At a limit the part stops and the steps past it are lost: counted from the exact
        steps only (between messages the steps run on at the pulse interval, past what the
        frontend may have made)."""
        limits = self.spec["limits"]
        if limits is None or self.origin is None:
            return
        per = self.spec["per_step"]
        q = self.origin + (self.steps + self.lost) * per
        clamped = min(max(q, limits[0]), limits[1])
        if clamped != q:
            self.lost += (clamped - q) / per
            self.lost_total += abs(clamped - q) / abs(per)

    def position(self, now):
        """The joint's value the device gives now (None before the session's first tick)."""
        if self.origin is None:
            return None
        q = self.origin + (self.raw_steps(now) + self.lost) * self.spec["per_step"]
        limits = self.spec["limits"]
        return q if limits is None else min(max(q, limits[0]), limits[1])

    def speed(self):
        """The joint's speed at the last pulse interval the frontend gave while running
        (units of the joint per second; 0 before any)."""
        if self._running():
            self.top_speed = abs(self.spec["per_step"]) * 1e9 / self.interval_ns / self.microstep
        return self.top_speed

    def joint_value(self, now, current):
        """Where the device puts its part's joint now; `current` is the joint's value (the
        origin when the session has just started). The part stops at its limits."""
        if self.origin is None:
            self.origin = current
        self.value = self.position(now)
        return self.value

    def state(self, now):
        return {
            "type": "stepper",
            **ids(self.spec),
            "stepper": {"enabled": self.enabled, "direction": self.direction, "microstep": self.microstep,
                        "step": {"count": self.count, "interval_ns": self.interval_ns}},
            "position_steps": round(self.raw_steps(now) + self.lost, 6),
            "lost_steps": round(self.lost_total, 6),
            "part": self.spec["part"],
            "joint": self.spec["joint"],
            "joint_value": self.position(now),
        }


class Servo:
    """A hobby servo of an actuator (physics_config._servo): the pulse width of its signal sets
    the angle it turns to, at its speed; the angle sets its joint (linear between the angles
    at the joint's limits). Absolute: the joint's value does not depend on the session, and
    before the first signal of a session the servo holds where the part is."""

    type = "servo"
    message = "pwm"

    def __init__(self, spec):
        self.spec = spec
        self.reset()

    def reset(self):
        self.period_ns = 0
        self.pulse_ns = 0     # 0: no signal (the servo holds, off: hold)
        self.angle = None     # degrees: where the servo is (from the part, at the first tick)
        self.since = None     # when `angle` was
        self.value = None

    # angle (degrees) <-> joint value
    def _joint(self, angle):
        s = self.spec
        (lower, upper), a0, a1 = s["limits"], s["angle_at_lower_deg"], s["angle_at_upper_deg"]
        q = lower + (angle - a0) / (a1 - a0) * (upper - lower)
        return min(max(q, lower), upper)

    def _angle(self, q):
        s = self.spec
        (lower, upper), a0, a1 = s["limits"], s["angle_at_lower_deg"], s["angle_at_upper_deg"]
        return a0 + (q - lower) / (upper - lower) * (a1 - a0)

    def target(self):
        """The angle the signal asks for (degrees), or None without a signal."""
        s = self.spec
        if self.pulse_ns <= 0:
            return None
        lo, hi = s["min_pulse_us"] * 1000, s["max_pulse_us"] * 1000
        pulse = min(max(self.pulse_ns, lo), hi)
        return (pulse - lo) / (hi - lo) * s["max_angle_deg"]

    def _advance(self, now):
        """Turn toward the target at the servo's speed, up to `now`."""
        if self.angle is None:
            return
        target = self.target()
        if target is not None and self.since is not None:
            step = self.spec["speed_dps"] * max(now - self.since, 0.0)
            self.angle = min(max(target, self.angle - step), self.angle + step)
        self.since = now

    def apply(self, inputs, now):
        """Take a pwm message's inputs (period_ns, pulse_ns)."""
        if inputs["pulse_ns"] > inputs["period_ns"]:
            raise DeviceError(422, f"{place_of(self.spec)}: pulse_ns is longer than period_ns")
        self._advance(now)
        self.period_ns, self.pulse_ns = inputs["period_ns"], inputs["pulse_ns"]

    def speed(self):
        """The joint's speed when the servo turns (units of the joint per second)."""
        s = self.spec
        (lower, upper), a0, a1 = s["limits"], s["angle_at_lower_deg"], s["angle_at_upper_deg"]
        return s["speed_dps"] * abs((upper - lower) / (a1 - a0))

    def joint_value(self, now, current):
        if self.angle is None:
            lower, upper = self.spec["limits"]
            self.angle = self._angle(min(max(current, lower), upper))
            self.since = now
        self._advance(now)
        self.value = self._joint(self.angle)
        return self.value

    def state(self, now):
        target = self.target()
        return {
            "type": "servo",
            **ids(self.spec),
            "pwm": {"period_ns": self.period_ns, "pulse_ns": self.pulse_ns},
            "target_angle": None if target is None else round(target, 6),
            "angle": None if self.angle is None else round(self.angle, 6),
            "part": self.spec["part"],
            "joint": self.spec["joint"],
            "joint_value": self.value,
        }


class Esc:
    """A brushless motor with its speed controller (physics_config._esc): the pulse width of its signal
    sets the speed, which it follows as a first-order lag whatever the load. Without a session, or a
    signal, it stops: only its device turns the joint (it takes no targets)."""

    type = "esc"
    message = "pwm"

    def __init__(self, spec):
        self.spec = spec
        self.speed = 0.0  # of the joint, rad/s
        self.reset()

    def reset(self):
        """A new session, or none any more: no signal."""
        self.period_ns = self.pulse_ns = 0

    def target(self):
        """The part of the full speed the signal asks for."""
        lo, hi = self.spec["min_pulse_us"] * 1000, self.spec["max_pulse_us"] * 1000
        return min(max((self.pulse_ns - lo) / (hi - lo), 0.0), 1.0) if self.pulse_ns > 0 else 0.0

    def apply(self, inputs, now):
        if inputs["pulse_ns"] > inputs["period_ns"]:
            raise DeviceError(422, f"{place_of(self.spec)}: pulse_ns is longer than period_ns")
        self.period_ns, self.pulse_ns = inputs["period_ns"], inputs["pulse_ns"]

    def turn(self, q, dt):
        """The joint's value a step of `dt` (simulated time) after `q`."""
        goal = self.target() * self.spec["speed"]
        self.speed = goal + (self.speed - goal) * math.exp(-dt * 1000 / self.spec["time_constant_ms"])
        return q + self.speed * dt

    def state(self, now):
        return {
            "type": "esc",
            **ids(self.spec),
            "pwm": {"period_ns": self.period_ns, "pulse_ns": self.pulse_ns},
            "throttle": round(self.target(), 6),
            "rpm": round(self.speed * 30 / math.pi, 3),
            "part": self.spec["part"],
            "joint": self.spec["joint"],
            "joint_value": None,
        }


class Motor:
    """A DC motor (with its gear) and its driver (physics_config._motor): the pulse width of its signal sets
    the speed it turns to, backward or forward, and the load what it reaches: its torque falls linearly
    from the stall torque to 0 at that speed. The physics turns its joint. Without a session, or a
    signal, it brakes: only its device turns the joint (it takes no targets)."""

    type = "motor"
    message = "pwm"

    def __init__(self, spec):
        self.spec = spec
        self.reset()

    def reset(self):
        """A new session, or none any more: no signal."""
        self.period_ns = self.pulse_ns = 0

    def target(self):
        """The part of the full speed the signal asks for, -1 to 1."""
        lo, hi = self.spec["min_pulse_us"] * 1000, self.spec["max_pulse_us"] * 1000
        return min(max(2 * (self.pulse_ns - lo) / (hi - lo) - 1, -1.0), 1.0) if self.pulse_ns > 0 else 0.0

    def apply(self, inputs, now):
        if inputs["pulse_ns"] > inputs["period_ns"]:
            raise DeviceError(422, f"{place_of(self.spec)}: pulse_ns is longer than period_ns")
        self.period_ns, self.pulse_ns = inputs["period_ns"], inputs["pulse_ns"]

    def torque(self):
        """N m on the joint at standstill; the physics takes off what the speed costs (physics_mujoco.py)."""
        return math.copysign(self.spec["stall_torque"], self.spec["speed"]) * self.target()

    def state(self, now):
        return {
            "type": "motor",
            **ids(self.spec),
            "pwm": {"period_ns": self.period_ns, "pulse_ns": self.pulse_ns},
            "throttle": round(self.target(), 6),
            "target_rpm": round(self.target() * self.spec["speed"] * 30 / math.pi, 3),
            "part": self.spec["part"],
            "joint": self.spec["joint"],
            "joint_value": None,
        }


class MotionSensor:
    """A sensor of a part's motion: keeps its last sample."""

    def __init__(self, spec):
        self.spec = spec
        self.type = spec["type"]  # the kind of device, and the message that gives the frontend a sample
        self.values = {}
        self.reset()

    def reset(self):
        """A new session: the samples count from 0."""
        self.count = 0

    def sample(self, values):
        self.values = values
        self.count += 1

    def message(self):
        return {"type": self.type, **ids(self.spec), "count": self.count % (1 << 31), **self.values}

    def state(self, now):
        return self.message()


class Encoder(MotionSensor):
    """An encoder on a joint: its counts start from 0 with the session, and wrap as 32-bit ones."""

    def reset(self):
        super().reset()
        self.origin = None

    def sample(self, values):
        if self.origin is None:
            self.origin = values["position"]
        position = values["position"] - self.origin
        super().sample({"position": (position + (WRAP >> 1)) % WRAP - (WRAP >> 1)})


class BinaryInput:
    """An on/off input of the frontend: keeps the value and counts its changes. The base of the
    kinds below."""

    type = None  # the kind of device, and the message that gives the frontend its value

    def __init__(self, spec):
        self.spec = spec
        self.active = False
        self.reset()

    def reset(self):
        """A new session: the changes count from 0; the value stays as it is."""
        self.edges = 0

    def set(self, active):
        """True when the value changed."""
        if active == self.active:
            return False
        self.active = active
        self.edges += 1
        return True

    def message(self):
        return {"type": self.type, **ids(self.spec), "active": self.active, "edges": self.edges}

    def state(self, now):
        return self.message()


class HallSensor(BinaryInput):
    """A hall sensor (a dummy): active as the test API sets it."""

    type = "hall"


class GpioInput(BinaryInput):
    """A GPIO input of the frontend: active as the test API sets it (a dummy: io_model.yaml `sensors`) or as what
    it is wired to does (`gpio_inputs`). The frontend gets it as a gpio_input message."""

    type = "gpio_input"


class GpioOutput:
    """A GPIO output of the frontend: kept, moves nothing. One of `gpio_outputs`: a lamp shows it (lamps.py)."""

    type = "gpio_output"
    message = "gpio_output"

    def __init__(self, spec):
        self.spec = spec
        self.reset()

    def reset(self):
        """A new session: the output is off until the frontend says otherwise."""
        self.active = False
        self.changes = 0

    def apply(self, inputs, now):
        if inputs["active"] != self.active:
            self.active = inputs["active"]
            self.changes += 1

    def state(self, now):
        return {"type": self.type, **ids(self.spec), "active": self.active, "changes": self.changes}


class Session:
    """A node's connection: `declared` are the (device id, channel) that it runs."""

    def __init__(self, sid, declared, outbox):
        self.id = sid
        self.declared = frozenset(declared)
        self.outbox = outbox


class Node:
    """The peripherals of one Zephyr node: `on` {(device id, channel): what is there}, the channel -1 for a motion
    sensor; `types` {device id: its type}. `session`: that of its connection, or None."""

    def __init__(self, number):
        self.number = number
        self.on = {}
        self.types = {}
        self.session = None

    def add(self, at, dev):
        self.on[at.device_id, at.channel] = dev
        self.types[at.device_id] = CONTROLLERS.get(dev.type, dev.type)

    def holds(self, key):
        """Whether the node's connection runs what is at `key`."""
        return self.session is not None and key in self.session.declared

    def send(self, key):
        """What is at `key`, as a message to the node, when its connection has it."""
        if self.holds(key):
            self.session.outbox(self.on[key].message())

    def check(self, declared):
        """The [((device id, channel), type)] of what a session message declares (DeviceHub.start_session), checked
        against what the node has."""
        dids = [d for d, _, _ in declared]
        kinds = [((did, -1) if c is None else (did, c[0]), kind if c is None else c[1])
                 for did, kind, channels in declared for c in ([None] if channels is None else channels)]
        keys = [key for key, _ in kinds]
        dup = ([place(d) for d in sorted(set(dids)) if dids.count(d) > 1]
               or [place(*key) for key in sorted(set(keys)) if keys.count(key) > 1])
        if dup:
            raise DeviceError(422, f"{', '.join(dup)} declared more than once")
        problems, known = [], set()
        for did, kind, _ in declared:
            if did not in self.types:
                problems.append(f"{place(did)} is not in the backend's configuration")
            elif self.types[did] != kind:
                problems.append(f"{place(did)}: configured as {self.types[did]}, declared as {kind}")
            else:
                known.add(did)
        for key, kind in kinds:
            if key[0] not in known:
                continue
            dev = self.on.get(key)
            if dev is None:
                problems.append(f"{place(*key)} is not in the backend's configuration")
            elif dev.type != kind:
                problems.append(f"{place(*key)}: configured as {dev.type}, declared as {kind}")
        if problems:
            raise DeviceError(409, f"node {self.number}: " + "; ".join(problems))
        return kinds

    def start(self, session, keepalive_ms):
        """A new connection of the node: it takes the place of the one before."""
        self.close("replaced")
        self.session = session
        for key in session.declared:
            self.on[key].reset()
        session.outbox({"type": "session", "session": session.id, "keepalive_ms": keepalive_ms})
        for key in sorted(session.declared):
            if isinstance(self.on[key], BinaryInput):
                self.send(key)

    def close(self, reason):
        """End the node's session; its frontend gets session_closed when the reason is the backend's."""
        s, self.session = self.session, None
        if s is None:
            return
        if reason != "disconnected":
            s.outbox({"type": "session_closed", "reason": reason})
        for key in s.declared:
            if isinstance(self.on[key], (Esc, Motor)):
                self.on[key].reset()  # no signal any more

    def apply(self, did, channel, kind, inputs, now):
        """A message of the node for an output on a channel: `kind` is the message's type
        (stepper, pwm, gpio_output), `inputs` its values."""
        what, dev = place(did, channel), self.on.get((did, channel))
        if dev is None:
            raise DeviceError(404, f"no {what}" + (f": it is a {self.types[did]} device" if did in self.types else ""))
        if not self.holds((did, channel)):
            raise DeviceError(403, f"{what} is not in session {self.session.id}")
        if isinstance(dev, BinaryInput):
            raise DeviceError(422, f"{what} is a {'hall sensor' if dev.type == 'hall' else dev.type}: "
                                   "it takes no inputs (an input of the frontend)")
        if kind != dev.message:
            raise DeviceError(422, f"{what} is a {dev.type}: send {dev.message}, not {kind}")
        dev.apply(inputs, now)

    # ---- for checking ----
    def info(self):
        """Its devices: each with its channels, or (a motion sensor) the part it is on. held: its connection runs it."""
        out = {}
        for (did, channel), dev in self.on.items():
            d = out.setdefault(did, {"device_id": did, "type": self.types[did]})
            on = {"held": self.holds((did, channel)), "part": dev.spec["part"], "joint": dev.spec.get("joint")}
            if channel < 0:
                d.update(on)
            else:
                d.setdefault("channels", []).append({"channel": channel, "type": dev.type, **on})
        return {"node": self.number, "session": self.session and self.session.id, "devices": list(out.values())}

    def state(self, did, values, now):
        if did not in self.types:
            raise DeviceError(404, f"node {self.number} has no {place(did)}")
        states = [self._state(key, dev, values, now) for key, dev in self.on.items() if key[0] == did]
        if (did, -1) in self.on:
            return states[0]
        return {"type": self.types[did], "device_id": did,
                "channels": [{k: v for k, v in s.items() if k != "device_id"} for s in states]}

    def _state(self, key, dev, values, now):
        out = dev.state(now)
        if isinstance(dev, (Stepper, Servo, Esc, Motor)) and (not self.holds(key) or out["joint_value"] is None):
            # not driven, or a session just started (before its first tick): where the part is,
            # which is also where the session's steps count from
            out["joint_value"] = values.get(dev.spec["joint"])
        return out


class DeviceHub:
    def __init__(self, actuators, sensors=None, outputs=None, nodes=(), keepalive_ms=2000):
        """`actuators`, `sensors`, `outputs`: {Address: spec} (physics_config.PhysicsConfig, io_config.IoConfig);
        `nodes`: the numbers of the Zephyr nodes, also of those with nothing on them."""
        # The devices' time (s): the simulated time given to `drive`, which is the frontend's too (renode_clock.py)
        self.now = 0.0
        self.lag = {}  # joint -> where the device is less where its part is
        made = {at: {"servo": Servo, "stepper": Stepper, "esc": Esc, "motor": Motor}[a["type"]](a)
                for at, a in actuators.items()}
        made.update({at: {"gpio_input": GpioInput, "hall": HallSensor, "encoder": Encoder}.get(s["type"], MotionSensor)(s)
                     for at, s in (sensors or {}).items()})
        made.update({at: GpioOutput(o) for at, o in (outputs or {}).items()})
        self.nodes = {n: Node(n) for n in sorted({*nodes, *(at.node for at in made)})}
        for at, dev in sorted(made.items(), key=lambda m: m[0]):
            self.nodes[at.node].add(at, dev)
        # What moves the parts: [(its node, its key there, the actuator)]
        self.movers = [(node, key, dev) for node in self.nodes.values() for key, dev in node.on.items()
                       if isinstance(dev, (Stepper, Servo))]
        self.escs = [d for d in made.values() if isinstance(d, Esc)]
        self.motors = [d for d in made.values() if isinstance(d, Motor)]
        self.keepalive_ms = keepalive_ms
        self.lock = threading.Lock()

    def _at(self, at):
        """(node, key there, what is there or None) of an Address."""
        node, key = self.nodes.get(at.node), (at.device_id, at.channel)
        return node, key, node and node.on.get(key)

    def _node(self, number):
        if number not in self.nodes:
            raise DeviceError(404, f"node {number} is not in the backend's configuration "
                                   f"(nodes: {', '.join(map(str, self.nodes))})")
        return self.nodes[number]

    # ---- sessions ----
    def start_session(self, number, declared, outbox):
        """A connection of node `number`. `declared`: [(device_id, type, [(channel, type)], or None for a device that
        has none)]; `outbox`: where its messages go. Sends the session message, then the current value of each of its
        on/off inputs, and returns the new session's id. The node's session before it closes (replaced)."""
        node = self._node(number)
        kinds = node.check(declared)
        with self.lock:
            sid = secrets.token_hex(4)
            node.start(Session(sid, [key for key, _ in kinds], outbox), self.keepalive_ms)
            return sid

    def _of(self, number, sid):
        """The node, while `sid` is its session, or None."""
        node = self.nodes[number]
        return node if node.session is not None and node.session.id == sid else None

    def end_session(self, number, sid):
        """The connection is gone: the node's devices are free (their parts stay where they are)."""
        with self.lock:
            if node := self._of(number, sid):
                node.close("disconnected")

    def close_all(self, reason="shutdown"):
        with self.lock:
            for node in self.nodes.values():
                node.close(reason)

    # ---- outputs of the nodes ----
    def apply(self, number, sid, did, channel, kind, inputs):
        """A message of a node's session (Node.apply)."""
        with self.lock:
            node = self._of(number, sid)
            if node is None:
                raise DeviceError(409, f"session {sid} is not current")
            node.apply(did, channel, kind, inputs, self.now)

    def gpio_output(self, at):
        """Whether a GPIO output is active. Without a session nothing drives it: it is not."""
        with self.lock:
            node, key, dev = self._at(at)
            return node.holds(key) and dev.active

    # ---- the simulation ----
    def drive(self, values, dt):
        """{joint: value} for the parts the devices of a session move now; `values` are the
        joints' current values (where a session's devices start from). A part
        moves at most the device's speed times `dt` (the step's simulated time) from where it
        is, so a message that comes late does not make it jump."""
        out = {}
        with self.lock:
            self.now += dt
            for node, key, dev in self.movers:
                if not node.holds(key):
                    continue
                joint = dev.spec["joint"]
                q = dev.joint_value(self.now, values[joint])
                reach = dev.speed() * dt
                if reach > 0:  # (no speed yet: the part goes where the device is)
                    current = values[joint]
                    q = min(max(q, current - reach), current + reach)
                gap = dev.value - q
                if abs(gap) > 1e-9:
                    self.lag[joint] = gap
                else:
                    self.lag.pop(joint, None)
                out[joint] = q
            for dev in self.escs:
                out[dev.spec["joint"]] = dev.turn(values[dev.spec["joint"]], dt)
        return out

    def torques(self):
        """{part: N m}: the motors' torques at standstill (Motor.torque)."""
        with self.lock:
            return {dev.spec["part"]: dev.torque() for dev in self.motors}

    def sample(self, at, values):
        """A sample of a motion sensor, for its node."""
        with self.lock:
            node, key, dev = self._at(at)
            dev.sample(values)
            node.send(key)

    # ---- the dummy sensors (the backend's test API) ----
    def set_dummy(self, at, active):
        """Make a dummy sensor sense (or not); its node gets the change."""
        with self.lock:
            dev = self._at(at)[2]
            if dev is None:
                raise DeviceError(404, f"no {at}")
            if not isinstance(dev, BinaryInput) or dev.spec.get("wired"):
                raise DeviceError(422, f"{at} is not a dummy sensor")
            self._sense(at, active)
            return dev.state(self.now)

    # ---- the wired GPIO inputs ----
    def set_gpio(self, at, on):
        """Turn a wired GPIO input on or off; its node gets the change."""
        with self.lock:
            dev = self._at(at)[2]
            if not isinstance(dev, GpioInput) or not dev.spec.get("wired"):
                raise DeviceError(422, f"{at} is not a wired GPIO input")
            self._sense(at, on)

    def _sense(self, at, active):
        node, key, dev = self._at(at)
        if dev.set(active):
            node.send(key)

    def driven_joints(self):
        with self.lock:
            return ({dev.spec["joint"] for node, key, dev in self.movers if node.holds(key)}
                    | {dev.spec["joint"] for dev in (*self.escs, *self.motors)})

    # ---- for checking ----
    def info(self):
        """The nodes, each with its devices."""
        with self.lock:
            return [node.info() for node in self.nodes.values()]

    def state(self, number, did, values):
        with self.lock:
            return self._node(number).state(did, values, self.now)
