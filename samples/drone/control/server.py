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

"""The drones' control: takes what the browsers ask for and sends it to the drones as control commands (link.py).

  WS     /ws             by hand: the keys and the headset's controllers of a browser (remote_control.py). by_hand()
                         says what each does. What several clients ask for adds up, to the full speed at the most
  POST   /api/autopilot  flies a plan (autopilot.py), in place of the one that is flown:
                           {"steps": [{"do": "takeoff"}, {"do": "move", "forward": 1}, {"do": "turn", "left": 90},
                                      {"do": "wait", "seconds": 2}, {"do": "land"}]}
  GET    /api/autopilot  {"state": "idle" | "running" | "done" | "stopped" | "failed", "reason", "step", "steps"}
  DELETE /api/autopilot  stops it: the drone holds its place
  GET    /api/sticks     {"mode": 1 | 2}: which way round the headset's sticks are (MODES), for all clients
  POST   /api/sticks     the same, to change it
  GET    /api/drone      where the drone is (link.py Telemetry), or null when it does not answer. ?drone=<number>: another
                         than the first
  GET    /api/drones     the numbers and places of the drones that answer: [{"drone": 1, "time", "state", ...}]
  GET    /api/target     {"drone": 1}: which one is flown, by all clients; null: all of them
  POST   /api/target     the same, to change it
  GET    /docs           the API, to try

/api/autopilot is for all the drones that answer, or for one with ?drone=<number>; they keep clear of each other.
Anything asked for by hand goes to the target, and stops its autopilot. The other drones hold their places, or fly on.

Environment: DRONE (host:port of the first, default 127.0.0.1:5010; the others are at the ports after it), STICK_MODE (1 or 2, the mode at the start, default 1), and those of
remote_control.py (CONTROL_PORT: default 3001).
"""

import asyncio
import contextlib
import os
from dataclasses import asdict
from typing import Annotated, Literal

from fastapi import HTTPException
from pydantic import BaseModel, ConfigDict, Field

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
GONE = 10.0  # s: a drone that has not answered for so long is in nobody's way
MOST = 8  # drones: the ports that ZenSim publishes (docker-compose.yaml)

Number = Annotated[int, Field(ge=1, le=MOST)]


class Sticks(BaseModel):
    model_config = ConfigDict(extra="forbid")
    mode: Literal[1, 2]


class Target(BaseModel):
    model_config = ConfigDict(extra="forbid")
    drone: Number | None


class Drone:
    def __init__(self):
        # The others where they were last, when they were there a moment ago
        self.autopilot = Autopilot(lambda: [
            (d.link.last, d.autopilot.wish) for d in drones.values() if d is not self and d.link.age < GONE])
        self.link = Link(self.autopilot.update)


sticks = Sticks(mode=int(os.environ.get("STICK_MODE", "1")))
target = Target(drone=1)
drones = {n: Drone() for n in range(1, MOST + 1)}


def chosen(number):
    """The drone of that number, or all"""
    return {number: drones[number]} if number else drones


def autopilots():
    """What the autopilot does, of all together and of each drone that answers"""
    each = {n: d.autopilot.status() for n, d in drones.items() if d.link.telemetry}
    all_of = next((s for s in ("running", "failed", "stopped", "done") if any(e["state"] == s for e in each.values())), "idle")
    return {"state": all_of, "drones": each}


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
        flown = chosen(target.drone).values()
        for drone in drones.values():
            autopilot, own = drone.autopilot, Command()
            if drone in flown and command != Command():
                autopilot.stop("flown by hand")
                own = command
            elif autopilot.running and drone.link.telemetry:  # without it: hold the place until it comes again
                own = autopilot.command
            drone.link.send(own)
        await control.wait(PERIOD)


@contextlib.asynccontextmanager
async def running():
    for n, drone in drones.items():
        await asyncio.get_running_loop().create_datagram_endpoint(
            lambda link=drone.link: link, remote_addr=(DRONE_HOST, int(DRONE_PORT) + n - 1))
    task = asyncio.create_task(send_commands())
    yield
    task.cancel()
    for drone in drones.values():
        drone.link.transport.close()


control = RemoteControl("Drone control", running)
app = control.app


@app.get("/api/drone", summary="Where the drone is; null: it does not answer")
async def where(drone: Number | None = None):
    return drones[drone or 1].link.telemetry


@app.get("/api/drones", summary="The drones that answer, and where they are")
async def all_drones():
    return [{"drone": n, **asdict(d.link.telemetry)} for n, d in drones.items() if d.link.telemetry]


@app.get("/api/target", summary="Which drone is flown; null: all")
async def get_target():
    return target


@app.post("/api/target", summary="Choose the drone that is flown; null: all")
async def set_target(wanted: Target):
    target.drone = wanted.drone
    control.changed.set()
    return target


@app.get("/api/autopilot", summary="What the autopilot does")
async def get_autopilot():
    return autopilots()


@app.post("/api/autopilot", summary="Fly a plan, in place of the one that is flown")
async def fly(plan: Plan, drone: Number | None = None):
    if plan.drones and drone:
        raise HTTPException(422, "give the steps of one drone as steps")
    if plan.drones:
        steps = plan.drones
    else:
        steps = {n: plan.steps for n, d in chosen(drone).items() if d.link.telemetry}
    if gone := [n for n in steps if n not in drones or not drones[n].link.telemetry]:
        raise HTTPException(503, f"no answer from drone {', '.join(map(str, gone))}")
    if not steps:
        raise HTTPException(503, "the drones do not answer: is ZenSim running?")
    together = [drones[n].autopilot for n in steps]
    for n, own in steps.items():
        drones[n].autopilot.start(own, together)
    return autopilots()


@app.delete("/api/autopilot", summary="Stop: the drones hold their places")
async def stop(drone: Number | None = None):
    for d in chosen(drone).values():
        d.autopilot.stop("by the API")
    control.changed.set()
    return autopilots()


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
