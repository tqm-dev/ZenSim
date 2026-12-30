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

"""The drone's control: takes what the browsers ask for and sends it to the drone as control commands (link.py).

  WS     /ws             by hand: the keys and the headset's controllers of a browser (remote_control.py). by_hand()
                         says what each does. What several clients ask for adds up, to the full speed at the most
  POST   /api/autopilot  flies a plan (autopilot.py), in place of the one that is flown:
                           {"steps": [{"do": "takeoff"}, {"do": "move", "forward": 1}, {"do": "turn", "left": 90},
                                      {"do": "wait", "seconds": 2}, {"do": "land"}]}
  GET    /api/autopilot  {"state": "idle" | "running" | "done" | "stopped" | "failed", "reason", "step", "steps"}
  DELETE /api/autopilot  stops it: the drone holds its place
  GET    /api/sticks     {"mode": 1 | 2}: which way round the headset's sticks are (MODES), for all clients
  POST   /api/sticks     the same, to change it
  GET    /api/drone      where the drone is (link.py Telemetry), or null when it does not answer
  GET    /docs           the API, to try

Anything asked for by hand stops the autopilot.

Environment: DRONE (host:port, default 127.0.0.1:5010), STICK_MODE (1 or 2, the mode at the start, default 1), and those of
remote_control.py (CONTROL_PORT: default 3001).
"""

import asyncio
import contextlib
import os
from typing import Literal

from fastapi import HTTPException
from pydantic import BaseModel, ConfigDict

from autopilot import Autopilot, Plan
from link import LAND, NO_ACTION, TAKE_OFF, Command, Link
from remote_control import RemoteControl, limited

DRONE_HOST, _, DRONE_PORT = os.environ.get("DRONE", "127.0.0.1:5010").rpartition(":")

# At the full stick, and with a key: m/s, and rad/s for the turn. The drone has its own limits (pilot in the overlay)
FULL = {"forward": 1.0, "left": 1.0, "up": 0.6, "turn_left": 1.0}

# The modes of a radio's sticks: what the left and the right one do pushed ahead. To the sides, the left one turns the drone
# and the right one moves it, in both
MODES = {1: ("forward", "up"), 2: ("up", "forward")}

PERIOD = 0.05  # s: the commands are repeated


class Sticks(BaseModel):
    model_config = ConfigDict(extra="forbid")
    mode: Literal[1, 2]


sticks = Sticks(mode=int(os.environ.get("STICK_MODE", "1")))
autopilot = Autopilot()
link = Link(autopilot.update)


def by_hand(clients):
    """The command that the clients' keys and controllers ask for"""
    left, right = MODES[sticks.mode]
    action = NO_ACTION
    total = dict.fromkeys(FULL, 0.0)
    for c in clients:
        if "KeyL" in c.keys or "b" in c.right.pressed:
            action = LAND
        elif action != LAND and ("KeyT" in c.keys or "a" in c.right.pressed):
            action = TAKE_OFF
        total["forward"] += c.key("KeyW", "KeyS")
        total["left"] += c.key("KeyA", "KeyD") - c.right.right
        total["up"] += c.key("KeyR", "KeyF")
        total["turn_left"] += c.key("KeyQ", "KeyE") - c.left.right
        total[left] += c.left.ahead
        total[right] += c.right.ahead
    return Command(action, **{k: limited(v) * FULL[k] for k, v in total.items()})


async def send_commands():
    while True:
        command = by_hand(control.inputs())
        if command != Command():
            autopilot.stop("flown by hand")
        elif autopilot.running and link.telemetry:  # without it: hold the place until it comes again
            command = autopilot.command
        link.send(command)
        await control.wait(PERIOD)


@contextlib.asynccontextmanager
async def running():
    await asyncio.get_running_loop().create_datagram_endpoint(lambda: link, remote_addr=(DRONE_HOST, int(DRONE_PORT)))
    task = asyncio.create_task(send_commands())
    yield
    task.cancel()
    link.transport.close()


control = RemoteControl("Drone control", running)
app = control.app


@app.get("/api/drone", summary="Where the drone is; null: it does not answer")
async def drone():
    return link.telemetry


@app.get("/api/autopilot", summary="What the autopilot does")
async def get_autopilot():
    return autopilot.status()


@app.post("/api/autopilot", summary="Fly a plan, in place of the one that is flown")
async def fly(plan: Plan):
    if not link.telemetry:
        raise HTTPException(503, "the drone does not answer: is ZenSim running?")
    autopilot.start(plan)
    return autopilot.status()


@app.delete("/api/autopilot", summary="Stop: the drone holds its place")
async def stop():
    autopilot.stop("by the API")
    control.changed.set()
    return autopilot.status()


@app.get("/api/sticks", summary="The mode of the headset's sticks")
async def get_sticks():
    return sticks


@app.post("/api/sticks", summary="Change the mode of the headset's sticks")
async def set_sticks(wanted: Sticks):
    sticks.mode = wanted.mode
    control.changed.set()
    return sticks


if __name__ == "__main__":
    control.serve(3001)
