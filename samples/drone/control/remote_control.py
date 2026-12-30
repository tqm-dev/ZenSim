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

"""The browsers' side of the control server: their keys and headset controllers come in over a WebSocket, as the browser
has them. What they mean is up to server.py. The drone and the rover have the same file.

  WS /ws   A client (sim_viewer/src/remoteControl.js) -> here:
             {"keys": ["KeyW"],
              "inputSources": [{"handedness": "right", "profiles": ["oculus-touch-v3", ...],
                                "gamepad": {"mapping": "xr-standard", "axes": [0, 0, 0.4, -0.8],
                                            "buttons": [{"pressed": false, "touched": true, "value": 0}, ...]}}]}
           keys: those held, by their KeyboardEvent.code; inputSources: the headset's controllers, with the names and
           the numbers of WebXR (XRInputSource, WebXR Gamepads Module). Either may be left out
           The client says so at each change, and again within TIMEOUT: a silent one holds nothing.

Environment: VIEWER_ORIGINS (the pages of browsers that may use this, with commas between them, default
http://localhost:3000,http://127.0.0.1:3000), CONTROL_ADDR (the IPv4 addresses to listen at, with commas between them,
default 127.0.0.1), CONTROL_PORT.
"""

import asyncio
import contextlib
import math
import os
import socket
import time
from dataclasses import dataclass
from typing import Annotated, Literal

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel, ConfigDict, Field, ValidationError

VIEWER_ORIGINS = os.environ.get("VIEWER_ORIGINS", "http://localhost:3000,http://127.0.0.1:3000").split(",")
TIMEOUT = 0.5  # s

# The numbers of WebXR's "xr-standard" mapping
THUMBSTICK = (2, 3)  # axes: to the right, toward the person
BUTTONS = {"trigger": 0, "squeeze": 1, "touchpad": 2, "thumbstick": 3}
# Those after them are each controller's own: here as the WebXR Input Profiles registry has them for the Meta Quest,
# Pico, HTC and HP controllers (github.com/immersive-web/webxr-input-profiles)
OWN_BUTTONS = {"left": {"x": 4, "y": 5}, "right": {"a": 4, "b": 5}}
OTHER_BUTTONS = {"valve-index": {"left": {"a": 4}, "right": {"a": 4}}}

DEAD = 0.15  # a stick this near its middle is at rest
EXPO = 0.4  # 0 (proportional) to 1 (cubic): how much finer a stick is near its middle

Number = Annotated[float, Field(allow_inf_nan=False)]
Name = Annotated[str, Field(max_length=100)]


class Button(BaseModel):
    pressed: bool = False
    touched: bool = False
    value: Number = 0.0


class Gamepad(BaseModel):
    mapping: Name = ""
    axes: list[Number | None] = Field([], max_length=16)  # null: some browsers, for a touchpad that is not there
    buttons: list[Button] = Field([], max_length=32)


class InputSource(BaseModel):
    handedness: Literal["left", "right", "none"]
    profiles: list[Name] = Field([], max_length=16)
    gamepad: Gamepad | None = None


class Message(BaseModel):
    model_config = ConfigDict(extra="forbid")  # (what WebXR adds one day to its own parts is no error)
    keys: list[Name] = Field([], max_length=32)
    inputSources: list[InputSource] = Field([], max_length=8)


def curve(v):
    """A stick's axis with its rest and its finer middle"""
    live = math.copysign(min(max(abs(v) - DEAD, 0.0) / (1.0 - DEAD), 1.0), v)
    return (1.0 - EXPO) * live + EXPO * live**3


def squared(x, y):
    """A stick that moves in a circle, as one that moves in a square, like a radio's: in the corners both axes are full"""
    longest = max(abs(x), abs(y))
    grow = math.hypot(x, y) / longest if longest else 1.0
    return limited(x * grow), limited(y * grow)


@dataclass(frozen=True)
class Hand:
    """A controller. The stick: -1 to 1 on each axis (squared(), curve())"""

    right: float = 0.0
    ahead: float = 0.0
    pressed: frozenset = frozenset()  # trigger, squeeze, touchpad, thumbstick, and x, y (left) or a, b (right)


@dataclass(frozen=True)
class Inputs:
    """What one client holds. A controller that is not there is at rest"""

    keys: frozenset = frozenset()
    left: Hand = Hand()
    right: Hand = Hand()

    def key(self, more, less):
        """-1, 0 or 1 from a pair of keys"""
        return float((more in self.keys) - (less in self.keys))


def hand(source):
    pad = source.gamepad
    own = next((OTHER_BUTTONS[p] for p in source.profiles if p in OTHER_BUTTONS), OWN_BUTTONS)
    numbers = BUTTONS | own[source.handedness]
    right, back = ((pad.axes[i] if i < len(pad.axes) else None) or 0.0 for i in THUMBSTICK)
    right, back = squared(right, back)
    return Hand(
        curve(right),
        -curve(back),
        frozenset(name for name, i in numbers.items() if i < len(pad.buttons) and pad.buttons[i].pressed),
    )


def parse(text):
    """The Inputs of a client's message. ValidationError (a ValueError): not one"""
    message = Message.model_validate_json(text)
    hands = {
        s.handedness: hand(s)
        for s in message.inputSources
        if s.handedness != "none" and s.gamepad and s.gamepad.mapping == "xr-standard"
    }
    return Inputs(frozenset(message.keys), **hands)


def limited(v, limit=1.0):
    return max(-limit, min(limit, v))


class RemoteControl:
    """The clients, and the web application that they connect to: `app`, to which the server adds its own API.
    `running`: a context manager for as long as the application runs"""

    def __init__(self, title, running):
        self.clients = {}  # WebSocket -> (its Inputs, when it said so)
        self.changed = asyncio.Event()

        @contextlib.asynccontextmanager
        async def lifespan(_):
            async with running():
                yield

        self.app = FastAPI(title=title, lifespan=lifespan)
        self.app.add_middleware(
            CORSMiddleware,
            allow_origins=VIEWER_ORIGINS,
            allow_methods=["GET", "POST", "DELETE"],
            allow_headers=["Content-Type"],
        )
        self.app.add_api_websocket_route("/ws", self._client)

    def inputs(self):
        """The Inputs of each client that is there now"""
        now = time.monotonic()
        return [inputs for inputs, at in self.clients.values() if now - at < TIMEOUT]

    async def wait(self, seconds):
        """Until a client holds something else, or changed.set(); for `seconds` at the most"""
        with contextlib.suppress(TimeoutError):
            await asyncio.wait_for(self.changed.wait(), seconds)
        self.changed.clear()

    async def _client(self, ws: WebSocket):
        # CORS does not hold for a WebSocket: not any page that is open in the browser. Without an origin it is no browser
        if ws.headers.get("origin", VIEWER_ORIGINS[0]) not in VIEWER_ORIGINS:
            await ws.close(1008)
            return
        await ws.accept()
        try:
            while True:
                inputs = parse(await ws.receive_text())
                before = self.clients.get(ws, (Inputs(), 0.0))[0]
                self.clients[ws] = (inputs, time.monotonic())
                if inputs != before:
                    self.changed.set()
        except ValidationError as e:
            first = e.errors()[0]
            await ws.close(1003, f"{'.'.join(map(str, first['loc']))}: {first['msg']}".encode()[:100].decode(errors="ignore"))
        except WebSocketDisconnect:
            pass
        finally:
            self.clients.pop(ws, None)
            self.changed.set()

    def serve(self, default_port):
        port = int(os.environ.get("CONTROL_PORT", default_port))
        listening = [socket.create_server((a, port)) for a in os.environ.get("CONTROL_ADDR", "127.0.0.1").split(",")]
        uvicorn.Server(uvicorn.Config(self.app, access_log=False)).run(sockets=listening)
