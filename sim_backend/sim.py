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

"""The motion of the model: the frontend's devices and the joint targets drive the kinematic
bodies of the physics world. Nothing moves them on its own. The items (dynamic bodies, of
the kinds phy_model.yaml `items` names) are dropped and cleared on request; gravity and
contacts move them."""

import json
import math
import random
import threading
import time

from physics.items import drop_poses

MAX_SUBSTEPS = 16  # the most a client may ask for (set_substeps)


def mimic_order(model):
    """The joints that follow another (URDF mimic), each after the joint it follows when that
    one follows another too. A mimic of a joint the model does not move, or a loop, is an
    error."""
    out, placed = [], set()

    def place(j, seen):
        if j.name in placed:
            return
        src = j.mimic[0]
        if src not in model.by_name:
            raise ValueError(f"joint {j.name} follows {src} (URDF mimic), which is no moving joint")
        if src in seen:
            raise ValueError(f"URDF mimic loop: {' -> '.join([*seen, src])}")
        if model.by_name[src].mimic:
            place(model.by_name[src], [*seen, j.name])
        out.append(j)
        placed.add(j.name)

    for j in model.moving:
        if j.mimic:
            place(j, [j.name])
    return out


class Sim:
    """Each tick, the driven joints move (by the frontend's devices, or each joint to its
    target at its velocity), their poses drive the kinematic bodies of `physics`, and the
    physics world steps. `snapshot` is the latest state message (JSON), made when asked
    for (at the stream rate), from the bodies as the physics world has them."""

    def __init__(self, model, physics, devices=None, items=None, item_settings=None, clock=None, switches=None, sensors=None,
                 motion_sensors=None, lamps=None):
        """`devices`: a devices.DeviceHub: the joints its devices move while a session holds
        them (they take no targets meanwhile). `items`: the kinds of items {kind:
        items.ItemModel} and `item_settings` {kind: physics_config `items` settings}; none
        when empty. `clock`: a renode_clock.RenodeClock: told of each step (the time of the frontend's nodes).
        `switches`: a switches.SwitchPanel, for the state message, and `lamps`: a lamps.LampPanel, likewise. `sensors`: a
        sensors.SensorArray: looks at the items after each step. `motion_sensors`: a
        motion_sensors.MotionSensorArray: samples the parts' motion."""
        self.model = model
        self.physics = physics
        self.devices = devices
        self.clock = clock
        self.switches = switches
        self.lamps = lamps
        self.sensors = sensors
        self.motion_sensors = motion_sensors
        self.items = items or {}
        self.item_settings = item_settings or {}
        if self.items:
            physics.set_item_models({k: (m, self.item_settings[k]) for k, m in self.items.items()})
        # the joints whose values the physics gives, not the devices and targets
        self.loose = {model.by_child[oid].name: oid for oid in physics.loose}
        # the propellers whose joints the devices and targets turn (the physics has the speed of the others)
        self.propellers = {oid: model.by_child[oid].name for oid in physics.propellers if oid in physics.at_rest}
        self.driven = [j for j in model.moving if j.name not in self.loose]
        self.mimics = mimic_order(model)
        self.lock = threading.Lock()
        self.values = {j.name: 0.0 for j in model.moving}
        self.targets = dict(self.values)
        self.t = 0.0
        self.steps = 0
        self.step_seconds = 0.0  # time spent driving and stepping the physics world, for `stats`
        self.recent_seconds = 0.0  # the same for one step, averaged over about the last 100
        self.recorder = None  # item_trace.Recorder: records the items' motion while it is on
        self._snapshot = None
        self._snapshot_step = -1

    def set_targets(self, targets):
        unknown = [n for n in targets if n not in self.model.by_name]
        if unknown:
            raise ValueError(f"unknown joints: {', '.join(unknown)}")
        loose = [n for n in targets if n in self.loose]
        if loose:
            raise ValueError(f"joints that the physics turns take no target: {', '.join(loose)}")
        mimic = [n for n in targets if self.model.by_name[n].mimic]
        if mimic:
            raise ValueError(f"joints that follow another (URDF mimic) take no target: {', '.join(mimic)}")
        with self.lock:
            held = sorted(n for n in targets if self.devices and n in self.devices.driven_joints())
            if held:
                raise ValueError(f"joints moved by a device of a frontend session take no target: {', '.join(held)}")
            for name, q in targets.items():
                self.targets[name] = self.model.by_name[name].clamp(float(q))

    def set_substeps(self, n):
        """How many MuJoCo steps each physics step is split into, from the next one on. Not kept:
        the next start has 1 again."""
        if isinstance(n, bool) or not isinstance(n, int) or not 1 <= n <= MAX_SUBSTEPS:
            raise ValueError(f"substeps must be a whole number from 1 to {MAX_SUBSTEPS}, not {n!r}")
        with self.lock:
            self.physics.set_substeps(n)

    def _kind(self, kind):
        if kind not in self.items:
            known = ", ".join(self.items) or "none (phy_model.yaml has no items)"
            raise ValueError(f"unknown kind of items {kind!r}: {known}")

    def drop_items(self, kind, count, seed=None):
        """Drop `count` items of `kind` (its `drop`: layers above the place, above every item
        there already). Returns how many of the kind there are."""
        self._kind(kind)
        if isinstance(count, bool) or not isinstance(count, int) or count <= 0:
            raise ValueError("count must be a positive integer")
        settings, model = self.item_settings[kind], self.items[kind]
        drop = settings["drop"]
        with self.lock:
            room = settings["max"] - len(self.physics.live[kind])
            if count > room:
                raise ValueError(f"at most {settings['max']} items of {kind}: room for {room} more")
            top = max((p["t"][2] for poses in self.physics.item_poses().values() for p in poses), default=None)
            start = drop["center"][2] if top is None else max(drop["center"][2], top + max(model.size) + drop["gap"])
            self.physics.add_items(kind, drop_poses(count, model.size, drop, start, random.Random(seed)))
            return len(self.physics.live[kind])

    def clear_items(self, kind=None):
        """Take out the items of `kind`, or all."""
        if kind is not None:
            self._kind(kind)
        with self.lock:
            self.physics.clear_items(kind)

    def reset_bodies(self):
        """Put the dynamic parts and the joints that the physics turns back where they started, at rest (their
        devices go on)."""
        with self.lock:
            self.physics.reset_free()
            for name, oid in self.loose.items():
                self.values[name] = self.targets[name] = self.physics.joint_value(oid)
            if self.motion_sensors is not None:
                self.motion_sensors.reset(self.values)

    def step(self, dt):
        with self.lock:
            self.t += dt
            belts = {sf["joint"] for sf in getattr(self.physics, "surfaces", {}).values()}
            before = {name: self.values[name] for name in (*belts, *self.propellers.values())}
            for j in self.driven:  # every driven joint to its target
                if not j.mimic:
                    q, goal, dq = self.values[j.name], self.targets[j.name], j.velocity * dt
                    self.values[j.name] = goal if abs(goal - q) <= dq else q + math.copysign(dq, goal - q)
            if self.devices:  # the parts the frontend's devices move
                for name, q in self.devices.drive(self.values, dt).items():
                    self.values[name] = q
                    self.targets[name] = q  # hold there when the session ends
            for j in self.mimics:  # the joints that follow another, leaders first
                src, k, o = j.mimic
                self.values[j.name] = self.targets[j.name] = j.clamp(self.values[src] * k + o)
            started = time.perf_counter()
            if belts:  # the belts run as their joints turn over this step
                self.physics.drive_surfaces({name: (self.values[name] - before[name]) / dt for name in belts})
            self.physics.drive(self.model.body_poses(self.values),
                               {oid: self.values[self.model.by_child[oid].name] for oid in self.physics.held_at},
                               {oid: (self.values[name] - before[name]) / dt for oid, name in self.propellers.items()})
            if self.devices:
                self.physics.drive_motors(self.devices.torques())
            self.physics.step()
            for name, oid in self.loose.items():
                self.values[name] = self.targets[name] = self.physics.joint_value(oid)
            if self.recorder is not None:
                self.recorder.after_step(self.t, dt, self.values)
            if self.sensors is not None:
                self.sensors.after_step(self.t)
            if self.motion_sensors is not None:
                self.motion_sensors.after_step(dt, self.values)
            self.physics.remove_fallen_items()
            took = time.perf_counter() - started
            self.step_seconds += took
            self.recent_seconds += (took - self.recent_seconds) * (0.01 if self.steps else 1)
            self.steps += 1
        if self.clock is not None:
            self.clock.advance(dt)

    @property
    def snapshot(self):
        """The state message (JSON) of the last step; made once per step at most."""
        with self.lock:
            if self._snapshot_step == self.steps:
                return self._snapshot
            state = {
                "type": "state",
                "t": round(self.t, 4),
                "joints": {n: round(v, 7) for n, v in self.values.items()},
                "bodies": self.physics.poses(),
                "items": self.physics.item_poses(),
                "physics": {"substeps": self.physics.substeps,
                            "ms_per_step": round(1000 * self.recent_seconds, 2)},
                "switches": self.switches.states() if self.switches else {},
                "lamps": self.lamps.states() if self.lamps else {},
            }
            step = self.steps
        text = json.dumps(state, separators=(",", ":"))
        with self.lock:
            self._snapshot, self._snapshot_step = text, step
        return text

    def stats(self):
        with self.lock:
            return {"t": self.t, "steps": self.steps,
                    "ms_per_step": 1000 * self.step_seconds / max(self.steps, 1),
                    "items": {k: len(v) for k, v in self.physics.live.items()},
                    "items_removed": dict(self.physics.items_removed),
                    # world.device_motion speed_limited, simulated: how far each part is behind its device
                    "device_lag": dict(self.devices.lag) if self.devices else {},
                    # the nodes, which take their time from the simulation: how long they have run
                    "nodes": self.clock.stats() if self.clock else {}}

    def run(self, tick, stop=None):
        """Advance every `tick` seconds of real time until `stop` (a threading.Event) is set.
        When a step takes longer than the tick, the simulation falls behind real time
        rather than skipping steps."""
        stop = stop or threading.Event()
        next_t = time.monotonic()
        while not stop.is_set():
            self.step(tick)
            next_t += tick
            delay = next_t - time.monotonic()
            if delay < -0.5:  # far behind: start counting again from now
                next_t = time.monotonic()
            stop.wait(max(0.0, delay))
