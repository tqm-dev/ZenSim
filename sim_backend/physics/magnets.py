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

"""The magnets (phy_model.yaml `magnets`, and the `magnet` of a kind of items), for the MuJoCo plugin
that works out the force and torque they put on the items (magnets_plugin/magnets.cc: the charge
model, and what its settings mean).

Each magnet is a site of the MuJoCo model, on the body of its part or item: a cylinder magnetised along
its axis, or a rectangular block magnetised along one of its edges, N toward the site's +z. So it moves
with its body, and is in the MJCF too (Physics.mjcf). The machine's magnets act on the items; the
items' push back on the machine is not computed (its parts are kinematic). Items of a kind without
a magnet feel nothing.

The magnets are links of the URDFs (their meshes give centre, axis and sizes); which end is N
comes from the settings: a vector (in the item's frame for an item's magnet, in the model's frame
at all joints 0 for the machine's) along the axis. For a block it also tells which edge is the
axis. The settings tell the shape, and the mesh must be of it: `ring` a cylinder, `grid` a block.
"""

import fnmatch
import math

import mujoco as mj
import numpy as np

from physics.geometry import quaternion, srt_matrix

PLUGIN = "zensim.magnets"
RGBA = [0.8, 0.2, 0.2, 1]   # in the MJCF
# remanence Br (T) of the standard grades: N35, N42 and N52 as the reference, the others from a
# supplier's table (e-magnetsuk.com, "Grades of Neodymium")
GRADES = {"N30": 1.08, "N33": 1.13, "N35": 1.18, "N38": 1.22, "N40": 1.25, "N42": 1.30, "N45": 1.32, "N48": 1.38,
          "N50": 1.40, "N52": 1.43}


def disc(vertices, triangles):
    """(centre (3), unit axis (3), radius, half thickness) of a closed cylinder mesh (a disc
    magnet), all in the mesh's frame. Its end faces give the axis (the largest share of the
    surface facing one way, both ways: true while the diameter is more than the thickness
    / 2) and the radius (their area); its extent along the axis gives the thickness."""
    a, b, c = (vertices[triangles[:, k]] for k in range(3))
    cross = np.cross(b - a, c - a)
    area2 = np.linalg.norm(cross, axis=1)
    keep = area2 > 0
    n = cross[keep] / area2[keep, None]
    w = area2[keep] / 2
    moments = (n * w[:, None]).T @ n
    values, vectors = np.linalg.eigh(moments)
    axis = vectors[:, 2]
    if values[2] < 1.2 * values[1]:
        raise ValueError("not a disc: no pair of end faces stands out (is it a cylinder, wider than half "
                         "its thickness?)")
    cap = w[np.abs(n @ axis) > 0.999].sum() / 2
    radius = math.sqrt(cap / math.pi)
    volume = np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6
    centre = (np.einsum("ij,ij->i", a, np.cross(b, c))[:, None] * (a + b + c)).sum(axis=0) / (24 * volume)
    along = (vertices - centre) @ axis
    half = (along.max() - along.min()) / 2
    off = vertices - centre - np.outer(along, axis)
    reach = np.linalg.norm(off, axis=1).max()
    if abs(reach - radius) > 0.03 * radius:
        raise ValueError(f"not a cylinder: its end faces' area gives a radius of {radius * 1000:.2f} mm, "
                         f"but it reaches {reach * 1000:.2f} mm from its axis")
    if abs(volume - math.pi * radius ** 2 * 2 * half) > 0.03 * abs(volume):
        raise ValueError(f"not a cylinder: volume {abs(volume) * 1e9:.1f} mm3, a cylinder of radius "
                         f"{radius * 1000:.2f} mm and thickness {2 * half * 1000:.2f} mm has "
                         f"{math.pi * radius ** 2 * 2 * half * 1e9:.1f} mm3")
    return centre, axis, radius, half


def block(vertices, triangles, north):
    """(centre (3), axis (3), e1 (3), e2 (3), half sizes along e1, e2 and the axis (3)) of a
    closed rectangular block's mesh, in the mesh's frame, the axis its edge direction nearest to
    `north` (and pointing the same way)."""
    a, b, c = (vertices[triangles[:, k]] for k in range(3))
    cross = np.cross(b - a, c - a)
    area2 = np.linalg.norm(cross, axis=1)
    keep = area2 > 0
    n = cross[keep] / area2[keep, None]
    axes = [n[np.argmax(area2[keep])]]
    for _ in range(2):  # the next face direction square to those found
        square = np.abs(n @ np.array(axes).T).max(axis=1) < 1e-3
        if not square.any():
            raise ValueError("not a block: its faces are not square to each other")
        axes.append(n[square][np.argmax(area2[keep][square])])
    axes = np.array(axes)
    if np.abs(n @ axes.T).max(axis=1).min() < 0.999:
        raise ValueError("not a block: it has faces that are not square to the others")
    along = vertices @ axes.T
    low, high = along.min(axis=0), along.max(axis=0)
    half = (high - low) / 2
    volume = np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6
    if abs(abs(volume) - 8 * half.prod()) > 0.01 * 8 * half.prod():
        raise ValueError(f"not a block: volume {abs(volume) * 1e9:.1f} mm3, a block of its extents "
                         f"{' x '.join(f'{2 * h * 1000:.2f}' for h in half)} mm has {8 * half.prod() * 1e9:.1f} mm3")
    k = int(np.argmax(np.abs(axes @ north)))
    i, j = (m for m in range(3) if m != k)
    axis = axes[k] if axes[k] @ north > 0 else -axes[k]
    return axes.T @ ((low + high) / 2), axis, axes[i], axes[j], np.array([half[i], half[j], half[k]])


class Magnets:
    """The magnets of the machine and of the kinds of items, as sites of a MuJoCo model.

    `sources`: [magnet() with the `object` whose frame it is in]; `kinds`: {kind: magnet() in the
    item's frame} of the kinds with a magnet; `settings`: the `magnets` section."""

    def __init__(self, sources, kinds, settings):
        self.sources = []
        self.kinds = kinds
        self.settings = settings
        seen = {}
        for s in sources:   # a link with several meshes: a magnet each
            n = seen[s["name"]] = seen.get(s["name"], 0) + 1
            self.sources.append({**s, "site": s["name"] if n == 1 else f"{s['name']}:{n}"})

    def add_plugin(self, spec, threads):
        """The plugin that works out the forces, to the model that has the sites."""
        def entry(site, m):
            return " ".join([site, f"{m['remanence']:g}", f"{m['range']:g}", *map(str, m["points"])])

        spec.activate_plugin(PLUGIN)
        spec.nuser_site = 1
        limit = self.settings["max_force"]
        spec.add_plugin(name="magnets", plugin_name=PLUGIN, active=True).config = {
            "softening": repr(float(self.settings["softening"])),
            "max_force": "none" if math.isinf(limit) else repr(float(limit)),
            "threads": str(threads),
            "sources": "; ".join(entry(s["site"], s) for s in self.sources),
            "items": "; ".join(entry(f"item:{kind}:*", m) for kind, m in self.kinds.items())}

    def add_sources(self, body, oid, placed):
        """The sites of the magnets of the scene object `oid`; `placed` (4x4) puts it in the body's frame."""
        for s in self.sources:
            if s["object"] == oid:
                add_site(body, s["site"], s, placed, True)

    def add_item(self, body, kind, i):
        """The site of the magnet of the `i`-th item of `kind`, off until the item is in play."""
        if kind in self.kinds:
            add_site(body, f"item:{kind}:{i}", self.kinds[kind], np.eye(4), False)

    def describe(self):
        names = sorted({s["name"] for s in self.sources})
        return (f"magnets: {len(self.sources)} of the machine ({', '.join(names[:4])}"
                f"{' ...' if len(names) > 4 else ''}), of the items: "
                + (", ".join(f"{k} ({m['name']})" for k, m in self.kinds.items()) or "none"))


def add_site(body, name, m, placed, on):
    frame = placed @ m["frame"]
    x, y, z, w = quaternion(frame[:3, :3])
    body.add_site(name=name, type=m["type"], size=m["half"], pos=frame[:3, 3].tolist(), quat=[w, x, y, z],
                  userdata=[float(on)], rgba=RGBA)


def installed():
    """Whether MuJoCo has the plugin (magnets_plugin/install.sh puts it there)."""
    spec = mj.MjSpec()
    spec.activate_plugin(PLUGIN)
    spec.add_plugin(name="magnets", plugin_name=PLUGIN, active=True)
    try:
        spec.compile()
    except ValueError:
        return False
    return True


def magnet_shapes(objects, pattern_settings):
    """[(object, shape, settings)] of the shapes whose link one of the patterns matches (the
    last that matches); and the patterns that match none."""
    out, used = [], set()
    for obj in objects:
        for shape in obj["visuals"]:
            match = None
            for pattern, s in pattern_settings.items():
                if fnmatch.fnmatchcase(shape["link"], pattern):
                    match = (pattern, s)
            if match:
                used.add(match[0])
                out.append((obj, shape, match[1]))
    return out, [p for p in pattern_settings if p not in used]


def magnet(name, vertices, triangles, place, north, s):
    """One magnet for Magnets: the cylinder or (settings with `grid`) the block of the mesh
    (`vertices`, `triangles`) placed by `place` (4x4) in its object's frame, its N end the one
    toward `north` (in the same frame), `s` its settings (grade, ring and rings or grid, range)."""
    north = np.asarray(north, dtype=float)
    north = north / np.linalg.norm(north)
    vertices = vertices @ place[:3, :3].T + place[:3, 3]
    try:
        if "grid" in s:
            centre, axis, e1, e2, half = block(vertices, triangles, north)
        else:
            centre, axis, radius, half = disc(vertices, triangles)
    except ValueError as e:
        raise ValueError(f"magnet {name}: {e} (its settings have {'grid: a block' if 'grid' in s else 'ring: a cylinder'})"
                         ) from None
    along = float(axis @ north)
    if abs(along) < 0.9:
        raise ValueError(f"magnet {name}: north {np.round(north, 3).tolist()} is not along its axis "
                         f"{np.round(axis, 3).tolist()} (in its part's frame)")
    axis = axis if along > 0 else -axis
    if "grid" in s:
        shape, points = mj.mjtGeom.mjGEOM_BOX, [s["grid"]]
    else:
        t = np.array([1.0, 0, 0]) if abs(axis[0]) < 0.9 else np.array([0, 1.0, 0])
        e1 = np.cross(axis, t)
        e1 /= np.linalg.norm(e1)
        half = [radius, half, 0.0]
        shape, points = mj.mjtGeom.mjGEOM_CYLINDER, [s["ring"], s.get("rings", 1)]
    frame = np.eye(4)   # the site's: z toward N
    frame[:3, 0], frame[:3, 1], frame[:3, 2], frame[:3, 3] = e1, np.cross(axis, e1), axis, centre
    return {"name": name, "frame": frame, "type": shape, "half": [float(h) for h in half],
            "remanence": GRADES[s["grade"]], "range": s["range"], "points": points}


def build(objects, zero_poses, items, item_settings, mesh, settings):
    """Magnets from the scene's `objects` (each a part: its shapes whose link a pattern of
    settings["machine"] matches), `zero_poses` ({object id: 4x4} at all joints 0, to turn
    the north vectors into the parts' frames), the kinds of items ({kind: items.ItemModel}
    and their settings: those whose `magnet` is a magnet, its link) and `mesh(url)` ->
    (vertices, triangles)."""
    found, unused = magnet_shapes(objects, settings["machine"])
    if unused:
        raise ValueError(f"magnets.machine: no link matches {', '.join(unused)}")
    sources = []
    for obj, shape, s in found:
        v, tri = mesh(shape["geometry"]["mesh"])
        rot = zero_poses[obj["id"]][:3, :3]
        m = magnet(shape["link"], v, tri, srt_matrix(shape["srt"]), rot.T @ np.asarray(s["north"], dtype=float), s)
        sources.append({**m, "object": obj["id"]})
    kinds = {}
    for kind, its in item_settings.items():
        ms = its["magnet"]
        if not isinstance(ms, dict):
            continue
        model = items[kind]
        shapes = [sh for sh in model.visuals if sh["link"] == ms["link"] and "mesh" in sh["geometry"]]
        if len(shapes) != 1:
            raise ValueError(f"items.{kind}.magnet: the item has {len(shapes)} mesh shapes of link {ms['link']} "
                             "(one magnet expected)")
        v, tri = mesh(shapes[0]["geometry"]["mesh"])
        kinds[kind] = magnet(ms["link"], v, tri, srt_matrix(shapes[0]["srt"]), ms["north"], ms)
    return Magnets(sources, kinds, settings)
