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

"""The meshes that the viewer draws: those of the scene's visuals with far fewer triangles (meshoptimizer),
made at startup from the exported STL files and kept in $MESH_CACHE. A CAD export follows curves, and divides
flat faces, much more finely than a view needs, which is too much to draw for a headset. Everything else
(the collision shapes, also when the viewer shows them, and the magnets) uses the exported files as they are.
"""

import copy
import hashlib
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from physics.geometry import STL_RECORD, read_stl

VERSION = 1  # raise when the result changes (the cache keys on it)
URL = "/mesh/display/"


def write_stl(vertices, triangles):
    """A binary STL, as bytes."""
    out = np.zeros(len(triangles), dtype=STL_RECORD)
    out["v"] = vertices[triangles]
    n = np.cross(out["v"][:, 1] - out["v"][:, 0], out["v"][:, 2] - out["v"][:, 0]).astype(np.float64)
    length = np.linalg.norm(n, axis=1, keepdims=True)
    out["normal"] = np.divide(n, length, out=np.zeros_like(n), where=length > 0)
    return b"\0" * 80 + np.uint32(len(out)).tobytes() + out.tobytes()


def simplify(vertices, triangles, tolerance):
    """The triangles that are left when the surface may move by about `tolerance` (in the mesh's unit), of the
    same vertices; None: no fewer, or the shape would not stay (a part about as small as the tolerance)."""
    import meshoptimizer

    vertices = np.ascontiguousarray(vertices, dtype=np.float32)
    indices = np.ascontiguousarray(triangles, dtype=np.uint32).ravel()
    out = np.empty_like(indices)
    n = meshoptimizer.simplify(out, indices, vertices, target_index_count=0, target_error=tolerance,
                               options=meshoptimizer.SIMPLIFY_ERROR_ABSOLUTE)
    if not 0 < n < len(indices):
        return None
    left = out[:n].reshape(-1, 3)
    was, now = vertices[indices], vertices[left.ravel()]
    if max(np.abs(was.min(axis=0) - now.min(axis=0)).max(), np.abs(was.max(axis=0) - now.max(axis=0)).max()) > 2 * tolerance:
        return None
    return left


class DisplayMeshes:
    """`scene`: a copy of the scene whose visuals have the URLs of their simplified meshes; `files`:
    {name under URL: the STL's bytes}. `path_of(url)`: the exported file of a mesh of the scene, or None;
    `tolerance`: m, how far the drawn surface may be from the exported one (0: the exported files are drawn)."""

    def __init__(self, scene, path_of, tolerance, cache=None):
        self.scene, self.files = copy.deepcopy(scene), {}
        self.tolerance, self.cache = tolerance, Path(cache) if cache else None
        if not tolerance:
            return
        uses = {}  # url -> the visuals that draw it
        for owner in [*self.scene["objects"], *self.scene.get("items", {}).values()]:
            for shape in owner["visuals"]:
                if "mesh" in shape["geometry"]:
                    uses.setdefault(shape["geometry"]["mesh"], []).append(shape)
        with ThreadPoolExecutor() as pool:
            made = pool.map(lambda url: self._make(path_of(url), uses[url]), uses)
            for shapes, name in zip(uses.values(), made):
                for shape in shapes if name else ():
                    shape["geometry"]["mesh"] = URL + name

    def _make(self, path, shapes):
        """Simplify one file; its name in `files`, or None to draw the exported one."""
        if path is None or not path.is_file():
            return None
        # the tolerance in the file's unit, for the largest that it is drawn
        tolerance = self.tolerance / max(abs(s) for shape in shapes for s in shape["srt"]["s"])
        key = hashlib.sha256(path.read_bytes())
        key.update(f"{tolerance!r} {VERSION}".encode())
        name = f"{key.hexdigest()[:32]}.stl"
        kept = self.cache / f"display-{name}" if self.cache else None
        if kept is not None and kept.is_file():
            data = kept.read_bytes()
        else:
            vertices, triangles = read_stl(path)
            left = simplify(vertices, triangles, tolerance)
            data = path.read_bytes() if left is None else write_stl(vertices, left)
            if kept is not None:
                tmp = kept.with_suffix(f".{os.getpid()}.tmp")
                tmp.write_bytes(data)
                os.replace(tmp, kept)
        self.files[name] = data
        return name

    def describe(self):
        if not self.tolerance:
            return "display meshes: as exported"
        size = sum(len(d) for d in self.files.values())
        return (f"display meshes: {len(self.files)} simplified within {self.tolerance * 1000:g} mm, "
                f"{(size - 84 * len(self.files)) // STL_RECORD.itemsize} triangles")
