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
"""The autopilot: flies a plan, a list of steps one after the other, by the telemetry of the drone.

It moves the place that the flight control holds the drone at (Telemetry.goal) to where the step ends, slower as it
comes near, and goes on once the drone is there too. Times are the drone's.

Several drones fly at once, each its own steps or all the same: each step starts when all are through the one before,
and on the way they keep clear of each other (airspace.py).
"""

import math
from dataclasses import replace
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator

from airspace import clear
from link import LAND, NO_ACTION, TAKE_OFF, Command

GAIN = 1.5  # 1/s: slows the end of a step
GOAL_NEAR = 0.02  # m: the goal is there
NEAR = 0.1  # m: and the drone
GOAL_TURNED = 0.02  # rad
TURNED = 0.07  # rad
MAX_CLIMB = 0.6  # m/s
STUCK = 0.15  # m: a drone that others keep from its way and that gets no further than this
PATIENCE = 2.5  # s: in so long, tries the other side
SPARE = 20.0  # s: a step that takes so much longer than it should has failed

Distance = Annotated[float, Field(ge=-20, le=20, allow_inf_nan=False)]


class Step(BaseModel):
    model_config = ConfigDict(extra="forbid")


class TakeOff(Step):
    """Climbs to the drone's takeoff height. In the air already: goes on"""

    do: Literal["takeoff"]


class Land(Step):
    do: Literal["land"]


class Move(Step):
    """Metres from where the last step ended, in the heading of then"""

    do: Literal["move"]
    forward: Distance = 0.0
    left: Distance = 0.0
    up: Distance = 0.0
    speed: float = Field(0.5, ge=0.05, le=1.0, description="m/s; up and down 0.6 at the most")


class Go(Step):
    """To a place in the room, at the height and in the heading of now"""

    do: Literal["go"]
    x: Distance
    y: Distance
    speed: float = Field(0.5, ge=0.05, le=1.0, description="m/s")


class Turn(Step):
    do: Literal["turn"]
    left: float = Field(ge=-720, le=720, allow_inf_nan=False, description="degrees; negative: to the right")
    speed: float = Field(45.0, ge=5, le=57, description="degrees/s")


class Wait(Step):
    """Holds the place"""

    do: Literal["wait"]
    seconds: float = Field(ge=0, le=600)


Steps = Annotated[
    list[Annotated[TakeOff | Land | Move | Go | Turn | Wait, Field(discriminator="do")]],
    Field(min_length=1, max_length=200),
]


class Plan(BaseModel):
    """`steps`: for each drone the same; or `drones`: each one's own, by its number"""

    model_config = ConfigDict(extra="forbid")
    steps: Steps | None = None
    drones: dict[Annotated[int, Field(ge=1)], Steps] | None = Field(None, min_length=1)

    @model_validator(mode="after")
    def one_of_them(self):
        if (self.steps is None) == (self.drones is None):
            raise ValueError("give either steps or drones")
        return self


def wrap(angle):
    return math.remainder(angle, 2 * math.pi)


class Autopilot:
    def __init__(self, others=lambda: []):
        """`others()`: [(Telemetry, wish)] of the other drones"""
        self.others = others
        self.together = []  # the autopilots that fly at once, this one too
        self.steps = []
        self.turned = False  # passes the others on the other side
        self.since = None  # (time, goal): got no further since then
        self.wish = (0.0, 0.0)  # the velocity in the room without the others, m/s
        self.state = "idle"  # running, done, stopped, failed
        self.reason = None
        self.index = 0
        self.flight = None  # the step's generator: a Telemetry in, a Command out
        self.command = Command()

    @property
    def running(self):
        return self.state == "running"

    def status(self):
        """`step`: the number of the one that is flown, or was last, from 0"""
        steps = self.steps
        return {
            "state": self.state,
            "reason": self.reason,
            "step": self.index if steps else None,
            "steps": [s.model_dump() for s in steps],
        }

    def start(self, steps, together):
        self.steps, self.together, self.state, self.reason = steps, together, "running", None
        self.index, self.flight, self.command = 0, None, Command()
        self.turned, self.since = False, None

    def stop(self, reason, state="stopped"):
        if self.running:
            self.state, self.reason, self.command, self.wish = state, reason, Command(), (0.0, 0.0)

    def update(self, t):
        """Takes the drone's telemetry; `command` is then what to send"""
        while self.running:
            try:
                if self.flight is None:
                    if any(a.running and a.index < self.index for a in self.together):
                        self.command = self.steered(t, Command())
                        return
                    step = self.steps[self.index]
                    self.flight = FLY[type(step)](step, t)
                    self.command = self.steered(t, next(self.flight))
                else:
                    self.command = self.steered(t, self.flight.send(t))
                return
            except StopIteration:
                self.flight, self.command, self.wish = None, Command(), (0.0, 0.0)
                self.turned = False
                if self.index + 1 == len(self.steps):
                    self.state = "done"
                else:
                    self.index += 1
            except Failed as e:
                self.stop(str(e), "failed")

    def steered(self, t, command):
        """The command, clear of the other drones"""
        self.wish = (0.0, 0.0)
        if t.state != "flying" or command.action != NO_ACTION:
            return command
        cos, sin = math.cos(t.goal_heading), math.sin(t.goal_heading)
        wish = (command.forward * cos - command.left * sin, command.forward * sin + command.left * cos)
        self.wish = wish
        x, y = clear(t, self.others(), wish, self.turned)
        if (x, y) == wish:
            self.since = None
            return command
        if self.since is None or math.dist(self.since[1], t.goal) > STUCK:
            self.since = (t.time, t.goal)
        elif t.time - self.since[0] > PATIENCE:
            self.turned, self.since = not self.turned, None
        return replace(command, forward=x * cos + y * sin, left=y * cos - x * sin)


class Failed(Exception):
    pass


def flying(t):
    if t.state != "flying":
        raise Failed(f"the drone is not flying ({t.state})")


def in_time(t, end):
    if t.time > end:
        raise Failed("the step took too long: the drone does not get there (is another one in its place?)")


def take_off(_, t):
    end = t.time + SPARE
    while t.state != "flying":
        in_time(t, end)
        t = yield Command(TAKE_OFF if t.state in ("on_ground", "landing") else NO_ACTION)


def land(_, t):
    end = t.time + 2 * SPARE
    while t.state != "on_ground":
        in_time(t, end)
        t = yield Command(NO_ACTION if t.state == "landing" else LAND)


def move(step, t):
    flying(t)
    cos, sin = math.cos(t.goal_heading), math.sin(t.goal_heading)
    aim = (
        t.goal[0] + step.forward * cos - step.left * sin,
        t.goal[1] + step.forward * sin + step.left * cos,
        t.goal[2] + step.up,
    )
    yield from fly_to(aim, step.speed, t)


def go(step, t):
    flying(t)
    yield from fly_to((step.x, step.y, t.goal[2]), step.speed, t)


def fly_to(aim, speed, t):
    climb = min(speed, MAX_CLIMB)
    end = t.time + 2 * math.dist(aim[:2], t.goal[:2]) / speed + abs(aim[2] - t.goal[2]) / climb + SPARE
    while math.dist(aim, t.goal) > GOAL_NEAR or math.dist(aim, t.place) > NEAR:
        in_time(t, end)
        x, y, up = (GAIN * (a - g) for a, g in zip(aim, t.goal))
        slower = min(1.0, speed / max(math.hypot(x, y), 1e-9))
        cos, sin = math.cos(t.goal_heading), math.sin(t.goal_heading)
        t = yield Command(
            forward=slower * (x * cos + y * sin),
            left=slower * (y * cos - x * sin),
            up=max(-climb, min(climb, up)),
        )
        flying(t)


def turn(step, t):
    flying(t)
    left = math.radians(step.left)  # still to go
    aim = t.goal_heading + left
    speed = math.radians(step.speed)
    end = t.time + abs(left) / speed + SPARE
    while abs(left) > GOAL_TURNED or abs(wrap(aim - t.heading)) > TURNED:
        in_time(t, end)
        before = t.goal_heading
        t = yield Command(turn_left=max(-speed, min(speed, GAIN * left)))
        flying(t)
        left -= wrap(t.goal_heading - before)


def wait(step, t):
    end = t.time + step.seconds
    while t.time < end:
        t = yield Command()


FLY = {TakeOff: take_off, Land: land, Move: move, Go: go, Turn: turn, Wait: wait}
