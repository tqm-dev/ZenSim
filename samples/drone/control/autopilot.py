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
"""

import math
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field

from link import LAND, NO_ACTION, TAKE_OFF, Command

GAIN = 1.5  # 1/s: slows the end of a step
GOAL_NEAR = 0.02  # m: the goal is there
NEAR = 0.1  # m: and the drone
GOAL_TURNED = 0.02  # rad
TURNED = 0.07  # rad
MAX_CLIMB = 0.6  # m/s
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


class Turn(Step):
    do: Literal["turn"]
    left: float = Field(ge=-720, le=720, allow_inf_nan=False, description="degrees; negative: to the right")
    speed: float = Field(45.0, ge=5, le=57, description="degrees/s")


class Wait(Step):
    """Holds the place"""

    do: Literal["wait"]
    seconds: float = Field(ge=0, le=600)


class Plan(BaseModel):
    model_config = ConfigDict(extra="forbid")
    steps: list[Annotated[TakeOff | Land | Move | Turn | Wait, Field(discriminator="do")]] = Field(min_length=1, max_length=200)


def wrap(angle):
    return math.remainder(angle, 2 * math.pi)


class Autopilot:
    def __init__(self):
        self.plan = None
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
        steps = self.plan.steps if self.plan else []
        return {
            "state": self.state,
            "reason": self.reason,
            "step": self.index if steps else None,
            "steps": [s.model_dump() for s in steps],
        }

    def start(self, plan):
        self.plan, self.state, self.reason = plan, "running", None
        self.index, self.flight, self.command = 0, None, Command()

    def stop(self, reason, state="stopped"):
        if self.running:
            self.state, self.reason, self.command = state, reason, Command()

    def update(self, t):
        """Takes the drone's telemetry; `command` is then what to send"""
        while self.running:
            try:
                if self.flight is None:
                    self.flight = FLY[type(self.plan.steps[self.index])](self.plan.steps[self.index], t)
                    self.command = next(self.flight)
                else:
                    self.command = self.flight.send(t)
                return
            except StopIteration:
                self.flight, self.command = None, Command()
                if self.index + 1 == len(self.plan.steps):
                    self.state = "done"
                else:
                    self.index += 1
            except Failed as e:
                self.stop(str(e), "failed")


class Failed(Exception):
    pass


def flying(t):
    if t.state != "flying":
        raise Failed(f"the drone is not flying ({t.state})")


def in_time(t, end):
    if t.time > end:
        raise Failed("the step took too long: the drone does not get there")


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
    climb = min(step.speed, MAX_CLIMB)
    end = t.time + math.hypot(step.forward, step.left) / step.speed + abs(step.up) / climb + SPARE
    while math.dist(aim, t.goal) > GOAL_NEAR or math.dist(aim, t.place) > NEAR:
        in_time(t, end)
        x, y, up = (GAIN * (a - g) for a, g in zip(aim, t.goal))
        slower = min(1.0, step.speed / max(math.hypot(x, y), 1e-9))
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


FLY = {TakeOff: take_off, Land: land, Move: move, Turn: turn, Wait: wait}
