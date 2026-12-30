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

"""The rover's control: takes what the browsers ask for and sends it to the rover as control commands (link.py).

  WS   /ws         by hand: the keys and the headset's controllers of a browser (remote_control.py). by_hand() says what
                   each does. What several clients ask for adds up, to the full speed at the most
  GET  /api/rover  where the rover is and what it does (link.py Telemetry), or null when it does not answer
  GET  /docs       the API, to try

Environment: ROVER (host:port, default 127.0.0.1:5010), and those of remote_control.py (CONTROL_PORT: default 3002).
"""

import asyncio
import contextlib
import os

from link import COURSE, NO_ACTION, STOP, Command, Link
from remote_control import RemoteControl, limited

ROVER_HOST, _, ROVER_PORT = os.environ.get("ROVER", "127.0.0.1:5010").rpartition(":")

# At the full stick, and with a key: m/s, rad. The rover has its own limits (driver in the overlay)
FULL_SPEED = 0.8
FULL_STEER = 0.35

PERIOD = 0.05  # s: the commands are repeated

link = Link()


def by_hand(clients):
    """The command that the clients' keys and controllers ask for: the left stick drives, the right one steers"""
    action = NO_ACTION
    speed = steer = 0.0
    for c in clients:
        if "Space" in c.keys or "b" in c.right.pressed:
            action = STOP
        elif action != STOP and ("KeyC" in c.keys or "a" in c.right.pressed):
            action = COURSE
        speed += c.key("KeyW", "KeyS") + c.left.ahead
        steer += c.key("KeyA", "KeyD") - c.right.right
    return Command(action, limited(speed) * FULL_SPEED, limited(steer) * FULL_STEER)


async def send_commands():
    while True:
        link.send(by_hand(control.inputs()))
        await control.wait(PERIOD)


@contextlib.asynccontextmanager
async def running():
    await asyncio.get_running_loop().create_datagram_endpoint(lambda: link, remote_addr=(ROVER_HOST, int(ROVER_PORT)))
    task = asyncio.create_task(send_commands())
    yield
    task.cancel()
    link.transport.close()


control = RemoteControl("Rover control", running)
app = control.app


@app.get("/api/rover", summary="Where the rover is and what it does; null: it does not answer")
async def rover():
    return link.telemetry


if __name__ == "__main__":
    control.serve(3002)
