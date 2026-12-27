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

"""An item (what the machine handles: a coin, a ball, a block): a model of its own per
kind (sim_model.yaml `items`), exported by SolidCraft as a URDF of one rigid part (its links
held by fixed joints: the halves of a block and its magnet, say), which the physics world
copies as dynamic bodies, as many as are dropped.

`ItemModel` reads the URDF into the item's frame (the frame of its root link): the shapes of
every link (visuals and collisions, as kinematics.Model's scene gives them), the mass, centre
of mass and inertia of the links together, and the size (from the visual meshes). Its meshes
are served under /mesh/items/<kind>/.
"""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from kinematics import Model
from physics.geometry import inertial_of, principal, quaternion, read_stl, srt_matrix

MESH_PREFIX = "/mesh/items/"


class ItemModel:
    def __init__(self, kind, urdf):
        self.kind = kind
        self.path = Path(urdf)
        self.dir = self.path.resolve().parent
        self.mesh_prefix = f"{MESH_PREFIX}{kind}/"  # the URLs of its meshes: this + file name, in `dir`
        root = ET.parse(self.path).getroot()
        model = Model(root)
        if model.moving:
            raise ValueError(f"{self.path}: an item is one rigid part: its joints must all be fixed "
                             f"(moving: {', '.join(j.name for j in model.moving)})")
        poses = model.static_poses()
        self.visuals, self.collisions = [], []
        for obj in model.scene()["objects"]:
            place = srt_matrix(poses[obj["id"]])
            for key, out in (("visuals", self.visuals), ("collisions", self.collisions)):
                for shape in obj[key]:
                    m = place @ srt_matrix(shape["srt"])
                    item = {**shape, "srt": matrix_srt(m)}
                    if "mesh" in item["geometry"]:
                        item["geometry"] = {"mesh": self.mesh_prefix + item["geometry"]["mesh"].rsplit("/", 1)[-1]}
                    out.append(item)
        self.mass, self.com, self.inertia = inertial_of(
            [(link, model.world(link.get("name"), {}, {})) for link in root.findall("link")])
        if self.mass <= 0:
            raise ValueError(f"{self.path}: the item has no mass (<inertial> of its links)")
        self.size = self._size()

    def _size(self):
        """[x, y, z] of the box around the visual meshes (m), in the item's frame."""
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        for v in self.visuals:
            if "mesh" not in v["geometry"]:
                continue
            vertices, _ = read_stl(self.dir / v["geometry"]["mesh"].rsplit("/", 1)[-1])
            m = srt_matrix(v["srt"])
            w = vertices @ m[:3, :3].T + m[:3, 3]
            lo, hi = np.minimum(lo, w.min(axis=0)), np.maximum(hi, w.max(axis=0))
        if not np.isfinite(lo).all():
            raise ValueError(f"{self.path}: the item has no visual mesh to take its size from")
        return (hi - lo).tolist()

    def principal(self):
        """(principal moments (3), quaternion [x, y, z, w] of their axes in the item's frame)."""
        return principal(self.inertia)

    def scene(self, settings):
        """The kind for the scene (GET /api/scene)."""
        return {"label": settings["label"], "visuals": self.visuals, "collisions": self.collisions,
                "max": settings["max"], "size": self.size, "mass": self.mass}

    def describe(self):
        x, y, z = (round(v * 1000, 2) for v in self.size)
        return (f"item {self.kind} ({self.path.name}): {x} x {y} x {z} mm, {self.mass * 1000:.3f} g, "
                f"{len(self.visuals)} visual / {len(self.collisions)} collision shapes")


def drop_poses(count, size, drop, start_z, rng):
    """Where `count` items are dropped (srt each): in layers of drop["grid"] = [nx, ny] items
    around drop["center"], drop["gap"] apart (m, besides the items' own size), the first
    layer at `start_z`. Each item is turned about Z at random and, with drop["face"] random,
    turned over (face down) at random; up / down put them all face up / down (the item's
    face is its +Z)."""
    nx, ny = drop["grid"]
    cx, cy, _ = drop["center"]
    reach = math.hypot(size[0], size[1])  # any turn about Z stays within this
    step = reach + drop["gap"]
    rise = max(size) + drop["gap"]
    out = []
    for n in range(count):
        layer, k = divmod(n, nx * ny)
        i, j = k % nx, k // nx
        x = cx + (i - (nx - 1) / 2) * step
        y = cy + (j - (ny - 1) / 2) * step
        z = start_z + layer * rise
        yaw = rng.uniform(0, 2 * math.pi)
        down = drop["face"] == "down" or (drop["face"] == "random" and rng.random() < 0.5)
        q = [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]
        if down:  # half a turn about X, then the yaw
            q = quat_mul(q, [1.0, 0.0, 0.0, 0.0])
        out.append({"s": [1, 1, 1], "r": [round(v, 7) for v in q], "t": [x, y, z]})
    return out


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz]


def matrix_srt(m):
    """{"s", "r", "t"} of a 4x4 with a scale: the scale is the length of each column."""
    scale = np.linalg.norm(m[:3, :3], axis=0)
    return {"s": scale.round(9).tolist(), "r": [round(v, 9) for v in quaternion(m[:3, :3] / scale)],
            "t": m[:3, 3].round(9).tolist()}

