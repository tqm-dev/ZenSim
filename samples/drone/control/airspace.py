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
"""Keeps the drones that the autopilot flies apart.

Each drone's wish (a horizontal velocity) becomes one that brings it nearer to no other faster than half of
CLOSING times what is left to APART between their centres. The other keeps to its half, so the two never come
nearer than APART, whatever their plans are; one that does not (flown by hand) is given way to. What a drone may not
fly ahead it flies to the side instead, so that none waits for another: round the other the way that the two would
pass each other anyway, or to the right when they would meet head-on. Both find the same way. (One that gets no further
so tries the other side: `turned`.)

Only the horizontal distance counts: none flies above or below another either, where the air is stirred.
"""

import math

APART = 1.2  # m, between the centres: the propellers' tips of two drones touch at 0.79
CLOSING = 0.8  # 1/s
LEAD = 0.8  # s: a drone flies on for so long at its speed before it follows a turn of its goal
HEAD_ON = 0.3  # m: so near the centres would pass each other
ROUNDS = 30  # of fitting the velocity to all the others


def ahead(drone):
    return tuple(p + LEAD * v for p, v in zip(drone.place, drone.velocity))


def limits(me, others, wish):
    """[(direction to another, how fast to go there at the most, the side to pass it: 1 right, -1 left)]. Drones are
    Telemetry: both where they will be in a moment and where they are held (the goal) keep the distance."""
    out = []
    for other, its in others:
        x, y = other.goal[0] - me.goal[0], other.goal[1] - me.goal[1]
        u, v = wish[0] - its[0], wish[1] - its[1]
        aside = (x * v - y * u) / max(math.hypot(u, v), 1e-6)  # how far to the left of it this one would pass
        side = -1 if aside > HEAD_ON else 1
        for a, b in ((me.goal, other.goal), (ahead(me), ahead(other))):
            x, y = b[0] - a[0], b[1] - a[1]
            away = math.hypot(x, y)
            to = (x / away, y / away) if away > 1e-6 else (1.0, 0.0)
            out.append((to, CLOSING / 2 * (away - APART), side))
    return out


def clear(me, others, wish, turned=False):
    """The velocity (x, y in the room, m/s) nearest to `wish` that keeps `me` clear of the `others`:
    [(Telemetry, its own wish)]. `turned`: pass them on the other side"""
    fastest = math.hypot(*wish)
    bounds = limits(me, others, wish)
    x, y = wish
    for to, limit, side in bounds:
        over = wish[0] * to[0] + wish[1] * to[1] - max(limit, 0.0)
        side = -side if turned else side
        if over > 0:
            x, y = x + side * over * to[1], y - side * over * to[0]
    if (speed := math.hypot(x, y)) > fastest > 0:
        x, y = x * fastest / speed, y * fastest / speed
    for _ in range(ROUNDS):
        worst = 0.0
        for to, limit, _ in bounds:
            over = x * to[0] + y * to[1] - limit
            if over > 0:
                x, y, worst = x - over * to[0], y - over * to[1], max(worst, over)
        if worst < 1e-3:
            break
    return x, y
