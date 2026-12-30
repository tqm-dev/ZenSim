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

  WS     /ws             by hand. A client -> here:
                           {"axes": {"forward", "left", "up", "turn_left"}, "buttons": [...]}
                           axes: -1 to 1, a fraction of the full speed; one that is left out is 0
                           buttons: those held, of "takeoff" and "land"
                         The client says so at each change, and again within TIMEOUT: a silent one asks for nothing.
                         Which key or stick is which axis is the client's business (../machine/panel.js, the drone's
                         panel in the viewer). What several clients ask for adds up, to the full speed at the most
  POST   /api/autopilot  flies a plan (autopilot.py), in place of the one that is flown:
                           {"steps": [{"do": "takeoff"}, {"do": "move", "forward": 1}, {"do": "turn", "left": 90},
                                      {"do": "wait", "seconds": 2}, {"do": "land"}]}
  GET    /api/autopilot  {"state": "idle" | "running" | "done" | "stopped" | "failed", "reason", "step", "steps"}
  DELETE /api/autopilot  stops it: the drone holds its place
  GET    /api/drone      where the drone is (link.py Telemetry), or null when it does not answer
  GET    /docs           the API, to try

Anything asked for by hand stops the autopilot.

Environment: DRONE (host:port, default 127.0.0.1:5010), VIEWER_ORIGINS (the pages of browsers that may
use this, with commas between them, default http://localhost:3000,http://127.0.0.1:3000), CONTROL_ADDR (the IPv4
addresses to listen at, with commas between them, default 127.0.0.1), CONTROL_PORT (default 3001).
"""

import asyncio
import contextlib
import json
import math
import os
import socket
import time

import uvicorn
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware

from autopilot import Autopilot, Plan
from link import LAND, NO_ACTION, TAKE_OFF, Command, Link

DRONE_HOST, _, DRONE_PORT = os.environ.get("DRONE", "127.0.0.1:5010").rpartition(":")
VIEWER_ORIGINS = os.environ.get("VIEWER_ORIGINS", "http://localhost:3000,http://127.0.0.1:3000").split(",")

# At the full axis: m/s, and rad/s for the turn. The drone has its own limits (pilot in the overlay)
FULL = {"forward": 1.0, "left": 1.0, "up": 0.6, "turn_left": 1.0}

PERIOD = 0.05  # s: the commands are repeated
TIMEOUT = 0.5  # s
BUTTONS = {"takeoff", "land"}

clients = {}  # WebSocket -> (its axes, its buttons, when it said so)
changed = asyncio.Event()
autopilot = Autopilot()
link = Link(autopilot.update)


def parse(text):
    """(axes, buttons) of a client's message. ValueError: not one"""
    message = json.loads(text)
    if not isinstance(message, dict) or set(message) - {"axes", "buttons"}:
        raise ValueError("a message has axes and buttons")
    axes, buttons = message.get("axes", {}), message.get("buttons", [])
    if not isinstance(axes, dict) or set(axes) - set(FULL):
        raise ValueError(f"axes: {', '.join(FULL)}")
    for v in axes.values():
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError("an axis is -1 to 1")
    if not isinstance(buttons, list) or not all(isinstance(b, str) and b in BUTTONS for b in buttons):
        raise ValueError(f"buttons: {', '.join(sorted(BUTTONS))}")
    return {k: max(-1.0, min(1.0, v)) for k, v in axes.items()}, set(buttons)


def by_hand():
    """The command that the clients ask for now"""
    now = time.monotonic()
    asked = [(axes, buttons) for axes, buttons, at in clients.values() if now - at < TIMEOUT]
    held = set().union(*(buttons for _, buttons in asked))
    action = LAND if "land" in held else TAKE_OFF if "takeoff" in held else NO_ACTION
    total = {k: sum(axes.get(k, 0.0) for axes, _ in asked) for k in FULL}
    return Command(action, **{k: max(-1.0, min(1.0, total[k])) * full for k, full in FULL.items()})


async def send_commands():
    while True:
        command = by_hand()
        if command != Command():
            autopilot.stop("flown by hand")
        elif autopilot.running and link.telemetry:  # without it: hold the place until it comes again
            command = autopilot.command
        link.send(command)
        with contextlib.suppress(TimeoutError):
            await asyncio.wait_for(changed.wait(), PERIOD)
        changed.clear()


@contextlib.asynccontextmanager
async def lifespan(_):
    await asyncio.get_running_loop().create_datagram_endpoint(lambda: link, remote_addr=(DRONE_HOST, int(DRONE_PORT)))
    task = asyncio.create_task(send_commands())
    yield
    task.cancel()
    link.transport.close()


app = FastAPI(title="Drone control", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=VIEWER_ORIGINS,
    allow_methods=["GET", "POST", "DELETE"],
    allow_headers=["Content-Type"],
)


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
    changed.set()
    return autopilot.status()


@app.websocket("/ws")
async def control(ws: WebSocket):
    # CORS does not hold for a WebSocket: not any page that is open in the browser. Without an origin it is no browser
    if ws.headers.get("origin", VIEWER_ORIGINS[0]) not in VIEWER_ORIGINS:
        await ws.close(1008)
        return
    await ws.accept()
    try:
        while True:
            asked = parse(await ws.receive_text())
            before = clients.get(ws, ({}, set()))[:2]
            clients[ws] = (*asked, time.monotonic())
            if asked != before:
                changed.set()
    except ValueError as e:
        await ws.close(1003, str(e)[:100])
    except WebSocketDisconnect:
        pass
    finally:
        clients.pop(ws, None)
        changed.set()


if __name__ == "__main__":
    port = int(os.environ.get("CONTROL_PORT", "3001"))
    listening = [socket.create_server((a, port)) for a in os.environ.get("CONTROL_ADDR", "127.0.0.1").split(",")]
    uvicorn.Server(uvicorn.Config(app, access_log=False)).run(sockets=listening)
