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
"""The UDP link to the drone: its commands, and its answers with where it is (struct packet and struct telemetry of
app/src/pilot.c)."""

import asyncio
import math
import struct
import time
from dataclasses import dataclass

NO_ACTION, TAKE_OFF, LAND = range(3)
STATES = ("on_ground", "settling", "arming", "climbing", "flying", "landing")
TIMEOUT = 0.5  # s: without an answer for so long, the drone is not there


@dataclass(frozen=True)
class Command:
    """Speeds in the drone's heading: m/s, rad/s"""

    action: int = NO_ACTION
    forward: float = 0.0
    left: float = 0.0
    up: float = 0.0
    turn_left: float = 0.0


@dataclass(frozen=True)
class Telemetry:
    """Places (x, y, height) in m, in the room: the same for all the drones; headings in rad, counterclockwise from x. The
    goals are what the flight control holds the drone at. `time`: s of the drone's clock, which stands still when
    the simulation does. `velocity` (x, y; m/s) is from the change of the place"""

    time: float
    state: str
    heading: float
    goal_heading: float
    place: tuple
    goal: tuple
    velocity: tuple = (0.0, 0.0)


class Link(asyncio.DatagramProtocol):
    # magic, sequence, action, forward, left, up (mm/s), turn left (mrad/s)
    COMMAND = struct.Struct("!IIHhhhh")
    COMMAND_MAGIC = 0x5A444331
    # magic, time (ms), state, heading, goal's heading (mrad), place, goal (mm)
    TELEMETRY = struct.Struct("!IIHhh3i3i")
    TELEMETRY_MAGIC = 0x5A445431

    def __init__(self, on_telemetry):
        self.on_telemetry = on_telemetry
        self.transport = None
        self.sequence = 0
        self.last = None
        self.at = 0.0

    @property
    def telemetry(self):
        """The last one, or None when the drone does not answer"""
        return self.last if self.age < TIMEOUT else None

    @property
    def age(self):
        """How old the last one is, s"""
        return time.monotonic() - self.at if self.last else math.inf

    def send(self, command):
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        speeds = (command.forward, command.left, command.up, command.turn_left)
        self.transport.sendto(
            self.COMMAND.pack(self.COMMAND_MAGIC, self.sequence, command.action, *(round(v * 1000) for v in speeds))
        )

    def connection_made(self, transport):
        self.transport = transport

    def error_received(self, exc):
        pass  # nothing listens there yet

    def datagram_received(self, data, addr):
        if len(data) != self.TELEMETRY.size:
            return
        magic, ms, state, heading, goal_heading, *places = self.TELEMETRY.unpack(data)
        if magic != self.TELEMETRY_MAGIC or state >= len(STATES):
            return
        m = tuple(v / 1000 for v in places)
        now, before, velocity = ms / 1000, self.last, (0.0, 0.0)
        if before and 0 < now - before.time < TIMEOUT:
            # Each half the last ones', against the steps of 1 mm
            velocity = tuple((v + (b - a) / (now - before.time)) / 2 for v, a, b in zip(before.velocity, before.place, m))
        self.last = Telemetry(now, STATES[state], heading / 1000, goal_heading / 1000, m[:3], m[3:], velocity)
        self.at = time.monotonic()
        self.on_telemetry(self.last)
