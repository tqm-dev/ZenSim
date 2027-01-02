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

"""The sensors of the motion of the parts (io_model.yaml: `sensors` of type imu, optical_flow,
magnetometer or position) and of the joints (type encoder), ideal: no noise and no bias.

A sensor is a link of the part (a component of the design): it senses where the link is, in the link's x, y
and z. Each takes a sample every `every` physics steps, and its samples are messages for the frontend's
session that holds it (sim_frontend_api.yaml), in whole numbers of small units:
  imu           gyro (urad/s) at the end of the period; accel (um/s^2): the specific force (the acceleration
                less gravity) over the period, as from the change of the velocity
  optical_flow  distance (um) from the link along its -z to the first thing that is not the part (or of what
                moves with it), or valid false when there is none within max_range; velocity (um/s): the sensor's own, along its x and y,
                which a flow camera gives from the flow, the distance and the turning
  magnetometer  field (uG): the magnetic field
  position      place (um): where the link is in the world, as cameras round the room would find it
An encoder is on the joint of its part:
  encoder       position: the counts of the angle its joint has turned, counts_per_rev to a turn, up or
                down (positive) as the joint turns positive
"""

import math

import numpy as np

from physics.geometry import inverse_rigid


def micro(v):
    return [round(float(x) * 1e6) for x in v]


class MotionSensorArray:
    def __init__(self, sensors, model, physics, gravity, magnetic, send):
        """`sensors`: {Address: spec} (io_config `sensors`; those of other types are left out); `model`: a
        kinematics.Model; `send(address, values)`: takes each sample."""
        self.physics = physics
        self.gravity = np.asarray(gravity, dtype=float)
        self.magnetic = np.asarray(magnetic, dtype=float)
        self.send = send
        self.sensors = []
        self.encoders = [(address, s) for address, s in sensors.items() if s["type"] == "encoder"]
        self.values = {s["joint"]: 0.0 for _, s in self.encoders}  # the encoders' joints' last values (rad)
        self.moved = dict(self.values)  # how much of those the joints were moved by hand
        for address, s in sensors.items():
            if "link" in s:
                place = inverse_rigid(np.array(model.world(s["part"], {}, {}))) @ np.array(model.world(s["link"], {}, {}))
                self.sensors.append((address, s, place[:3, :3], place[:3, 3]))
        self.reset(self.values)

    def reset(self, values):
        """The parts were moved by hand, the joints to `values`: no velocity from before to compare with, and
        no turning for the encoders."""
        for joint, last in self.values.items():
            self.moved[joint] += values[joint] - last
            self.values[joint] = values[joint]
        self.steps = 0
        self.velocity = {}  # Address -> the sensor's at its last sample

    def after_step(self, dt, values):
        """After each physics step of `dt` seconds, in the simulation's thread; `values`: the joints'."""
        self.steps += 1
        for joint in self.values:
            self.values[joint] = values[joint]
        for address, s in self.encoders:
            if self.steps % s["every"] == 0:
                counts = s["counts_per_rev"] if s["positive"] == "increase" else -s["counts_per_rev"]
                self.send(address, {"position": math.floor((self.values[s["joint"]] - self.moved[s["joint"]]) / (2 * math.pi) * counts)})
        states = {}
        for address, s, turned, at in self.sensors:
            if self.steps % s["every"]:
                continue
            if s["part"] not in states:
                states[s["part"]] = self.physics.motion(s["part"])
            rot, pos, v, w = states[s["part"]]
            v = v + rot @ np.cross(w, at)
            rot_s = rot @ turned  # the sensor's axes in the world
            if s["type"] == "imu":
                before = self.velocity.get(address, v)
                self.velocity[address] = v
                force = (v - before) / (s["every"] * dt) - self.gravity
                self.send(address, {"accel": micro(rot_s.T @ force), "gyro": micro(turned.T @ w)})
            elif s["type"] == "magnetometer":
                self.send(address, {"field": micro(rot_s.T @ self.magnetic)})
            elif s["type"] == "position":
                self.send(address, {"place": micro(pos + rot @ at)})
            else:
                d = self.physics.ray(s["part"], pos + rot @ at, -rot_s[:, 2], s["max_range"])
                self.send(address, {"valid": d is not None, "distance": round((d or 0.0) * 1e6),
                                "velocity": micro((rot_s.T @ v)[:2])})
