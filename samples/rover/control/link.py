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

"""The UDP link to the rover: its commands, and its answers with where it is (struct packet and struct telemetry of
app/src/driver.c)."""

import asyncio
import struct
import time
from dataclasses import dataclass

NO_ACTION, COURSE, STOP = range(3)
STATES = ("stopped", "driven_by_hand", "on_the_course")
TIMEOUT = 0.5  # s: without an answer for so long, the rover is not there


@dataclass(frozen=True)
class Command:
    """m/s forward; the angle of the front wheels, rad"""

    action: int = NO_ACTION
    speed: float = 0.0
    steer_left: float = 0.0


@dataclass(frozen=True)
class Telemetry:
    """The place (x, y) in m, in a frame of the rover's own; the heading in rad, counterclockwise from its x. `time`: s
    of the rover's clock, which stands still when the simulation does"""

    time: float
    state: str
    heading: float
    place: tuple


class Link(asyncio.DatagramProtocol):
    # magic, sequence, action, speed (mm/s), steering to the left (mrad)
    COMMAND = struct.Struct("!IIHhh")
    COMMAND_MAGIC = 0x5A524331
    # magic, time (ms), state, heading (mrad), place (mm)
    TELEMETRY = struct.Struct("!IIHh2i")
    TELEMETRY_MAGIC = 0x5A525431

    def __init__(self):
        self.transport = None
        self.sequence = 0
        self.last = None
        self.at = 0.0

    @property
    def telemetry(self):
        """The last one, or None when the rover does not answer"""
        return self.last if time.monotonic() - self.at < TIMEOUT else None

    def send(self, command):
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        numbers = (round(v * 1000) for v in (command.speed, command.steer_left))
        self.transport.sendto(self.COMMAND.pack(self.COMMAND_MAGIC, self.sequence, command.action, *numbers))

    def connection_made(self, transport):
        self.transport = transport

    def error_received(self, exc):
        pass  # nothing listens there yet

    def datagram_received(self, data, addr):
        if len(data) != self.TELEMETRY.size:
            return
        magic, ms, state, heading, *place = self.TELEMETRY.unpack(data)
        if magic != self.TELEMETRY_MAGIC or state >= len(STATES):
            return
        self.last = Telemetry(ms / 1000, STATES[state], heading / 1000, tuple(v / 1000 for v in place))
        self.at = time.monotonic()
