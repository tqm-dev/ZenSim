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

"""The magnets (sim_model.yaml `magnets`, and the `magnet` of a kind of items): the force and
torque that the machine's magnets and the items' own magnets put on the items.

Charge model: a magnet is a cylinder magnetised along its axis, or a rectangular block magnetised
along one of its edges; each end face carries the magnetic charge Br x face area / mu0 (N face +,
S face -). A cylinder's is sampled at the face's centre (1/3 of it) and on a ring of `ring` points
at 0.7 x the radius (2/3 shared among them), or with `rings` of 2 or more spread evenly over the
face (close to it the first gives far too much force); a block's at the middles of `grid` x `grid`
equal cells of the face. Two charges
push apart (like) or pull together (unlike) with mu0 q1 q2 / (4 pi r^2), the distance
softened by `softening` (r^2 + softening) so that points that come close stay finite. The
force on an item is the sum over its magnet's points; the torque is about the item's centre
of mass. One pair (an item and a machine magnet, or two items) pulls or pushes at most
`max_force` x the item's weight (of the lighter of two items: the reference's numerical guard,
as the contacts are a little soft; `max_force` none: no limit). The machine's magnets act on the items within their
`range` (from the magnet's centre to the centre of the item's magnet, which need not be at the
item's origin); two items act on each other while their magnets' centres are within the larger
`range` of their two kinds. The items'
push back on the machine is not computed (its parts are kinematic). Items of a kind without
a magnet feel nothing.

The magnets are links of the URDFs (their meshes give centre, axis and sizes); which end is N
comes from the settings: a vector (in the item's frame for an item's magnet, in the model's frame
at all joints 0 for the machine's) along the axis. For a block it also tells which edge is the
axis. The settings tell the shape, and the mesh must be of it: `ring` a cylinder, `grid` a block.
"""

import fnmatch
import math
import time

import numba
import numpy as np

from physics.geometry import srt_matrix

MU0 = 4e-7 * math.pi
# remanence Br (T) of the standard grades: N35, N42 and N52 as the reference, the others from a
# supplier's table (e-magnetsuk.com, "Grades of Neodymium")
GRADES = {"N30": 1.08, "N33": 1.13, "N35": 1.18, "N38": 1.22, "N40": 1.25, "N42": 1.30, "N45": 1.32, "N48": 1.38,
          "N50": 1.40, "N52": 1.43}
G = 9.81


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


def block_charges(centre, north, e1, e2, half, grid):
    """(points (k, 3), weights (k)) of a block magnet, + on the N face, - on the S face: each face
    cut into grid x grid equal cells, each cell's charge at its middle."""
    at = (np.arange(grid) + 0.5) / grid * 2 - 1
    u, v = (m.ravel() for m in np.meshgrid(at * half[0], at * half[1]))
    face = u[:, None] * e1 + v[:, None] * e2
    return (np.concatenate([centre + north * half[2] + face, centre - north * half[2] + face]),
            np.repeat([1.0, -1.0], grid ** 2) / grid ** 2)


def charges(centre, north, radius, half, ring, rings=1):
    """(points (k, 3), weights (k)) of a disc magnet, + on the N face, - on the S face. `rings`
    1: each end face at its centre (1/3) and on a ring at 0.7 x the radius (2/3 shared), as the
    reference. 2 or more: the face cut into that many rings of equal width, each with `ring`
    points at its middle radius that share the charge of its area, turned half a point from ring
    to ring (so the charge is spread over the face as it really is)."""
    t = np.array([1.0, 0, 0]) if abs(north[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = np.cross(north, t)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(north, e1)
    points, weights = [], []
    for sign in (1.0, -1.0):
        face = centre + north * sign * half
        if rings > 1:
            for j in range(rings):
                r = radius * (j + 0.5) / rings
                for k in range(ring):
                    angle = 2 * math.pi * (k + 0.5 * (j % 2)) / ring
                    points.append(face + r * (math.cos(angle) * e1 + math.sin(angle) * e2))
                    weights.append(sign * (2 * j + 1) / rings ** 2 / ring)
            continue
        points.append(face)
        weights.append(sign / 3)
        for k in range(ring):
            angle = 2 * math.pi * k / ring
            points.append(face + 0.7 * radius * (math.cos(angle) * e1 + math.sin(angle) * e2))
            weights.append(sign * 2 / 3 / ring)
    return np.array(points), np.array(weights)


@numba.njit(cache=True, inline="always")
def _rotate(q, v):
    """The vector v (3) turned by the quaternion q [x, y, z, w]."""
    x, y, z, w = q[0], q[1], q[2], q[3]
    return np.array([
        (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - z * w) * v[1] + 2 * (x * z + y * w) * v[2],
        2 * (x * y + z * w) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - x * w) * v[2],
        2 * (x * z - y * w) * v[0] + 2 * (y * z + x * w) * v[1] + (1 - 2 * (x * x + y * y)) * v[2],
    ])


@numba.njit(cache=True, inline="always")
def _pull(out, i, points, weights, com, others, other_weights, k, cap, soft):
    """Add to out[i] (force 0:3, torque 3:6) the pull of the charges `others` (ks, 3) with
    `other_weights` (ks), scaled by k, on the charges `points` (ka, 3) with `weights` (ka) of
    one item (centre of mass `com`), the pair held to `cap`."""
    f0 = f1 = f2 = 0.0
    m0 = m1 = m2 = 0.0
    for a in range(points.shape[0]):
        wa = weights[a]
        if wa == 0.0:
            continue
        pa0, pa1, pa2 = points[a, 0], points[a, 1], points[a, 2]
        g0 = g1 = g2 = 0.0
        for b in range(others.shape[0]):
            wb = other_weights[b]
            if wb == 0.0:
                continue
            r0 = pa0 - others[b, 0]
            r1 = pa1 - others[b, 1]
            r2 = pa2 - others[b, 2]
            d2 = r0 * r0 + r1 * r1 + r2 * r2 + soft
            g = wa * wb * d2 ** -1.5
            g0 += g * r0
            g1 += g * r1
            g2 += g * r2
        g0 *= k
        g1 *= k
        g2 *= k
        f0 += g0
        f1 += g1
        f2 += g2
        a0, a1, a2 = pa0 - com[0], pa1 - com[1], pa2 - com[2]
        m0 += a1 * g2 - a2 * g1
        m1 += a2 * g0 - a0 * g2
        m2 += a0 * g1 - a1 * g0
    size = math.sqrt(f0 * f0 + f1 * f1 + f2 * f2)
    scale = cap / size if size > cap else 1.0
    out[i, 0] += f0 * scale
    out[i, 1] += f1 * scale
    out[i, 2] += f2 * scale
    out[i, 3] += m0 * scale
    out[i, 4] += m1 * scale
    out[i, 5] += m2 * scale


@numba.njit(cache=True, parallel=True)
def _forces(t, q, ki, k_points, k_weights, k_com, k_centre, k_strength, k_range, k_cap,
            s_points, s_weights, s_centre, s_range, s_k, soft):
    """(n, 6): the force (0:3) and torque (3:6) on n items at t (n, 3), q (n, 4 [x, y, z, w])
    of the kinds ki (n): the kinds' magnets k_* (their charges and centre in the item's frame); the
    machine's magnets s_* (their charges in the world now, s_k: strength / (4 pi mu0)). Each
    item on a thread of its own: a pair of items is worked out from both sides, each side
    adding only to its own item."""
    n, w = t.shape[0], k_points.shape[1]
    points = np.empty((n, w, 3))
    com = np.empty((n, 3))
    centre = np.empty((n, 3))
    for i in numba.prange(n):
        com[i] = _rotate(q[i], k_com[ki[i]]) + t[i]
        centre[i] = _rotate(q[i], k_centre[ki[i]]) + t[i]
        for a in range(w):
            points[i, a] = _rotate(q[i], k_points[ki[i], a]) + t[i]
    out = np.zeros((n, 6))
    for i in numba.prange(n):
        kk = ki[i]
        t0, t1, t2 = centre[i, 0], centre[i, 1], centre[i, 2]
        for s in range(s_centre.shape[0]):   # the machine's magnets within their range
            d0, d1, d2 = t0 - s_centre[s, 0], t1 - s_centre[s, 1], t2 - s_centre[s, 2]
            if d0 * d0 + d1 * d1 + d2 * d2 < s_range[s] ** 2:
                _pull(out, i, points[i], k_weights[kk], com[i], s_points[s], s_weights[s],
                      k_strength[kk] * s_k[s], k_cap[kk], soft)
        for j in range(n):                   # the other items within the larger range
            if j == i:
                continue
            kj = ki[j]
            d0, d1, d2 = t0 - centre[j, 0], t1 - centre[j, 1], t2 - centre[j, 2]
            reach = max(k_range[kk], k_range[kj])
            if d0 * d0 + d1 * d1 + d2 * d2 < reach * reach:
                _pull(out, i, points[i], k_weights[kk], com[i], points[j], k_weights[kj],
                      k_strength[kk] * k_strength[kj] / (4 * math.pi * MU0), min(k_cap[kk], k_cap[kj]), soft)
    return out


class Magnets:
    """The magnets of the machine and of the kinds of items, and the force they put on the items.

    `sources`: [{name, object, points (k, 3), weights (k), centre (3), strength (Br x face
    area), range}] in the frame of their scene object; `kinds`: {kind: {"magnet": the same for
    the item's magnet in the item's frame, "mass", "com" (item frame)}} of the kinds with a
    magnet; `settings`: the `magnets` section."""

    def __init__(self, sources, kinds, settings):
        self.sources = sources
        self.kinds = kinds
        self.soft = settings["softening"]
        self.max_force = settings["max_force"]
        self.kind_index = {k: i for i, k in enumerate(kinds)}
        width = max([len(m["magnet"]["weights"]) for m in kinds.values()], default=1)
        pad = lambda m, w: (np.concatenate([m["points"], np.zeros((w - len(m["weights"]), 3))]),
                            np.concatenate([m["weights"], np.zeros(w - len(m["weights"]))]))
        km = [pad(m["magnet"], width) for m in kinds.values()]
        self.k_points = np.stack([p for p, _ in km]) if km else np.zeros((0, width, 3))
        self.k_weights = np.stack([w for _, w in km]) if km else np.zeros((0, width))
        self.k_strength = np.array([m["magnet"]["strength"] for m in kinds.values()])
        self.k_range = np.array([m["magnet"]["range"] for m in kinds.values()])
        self.k_mass = np.array([m["mass"] for m in kinds.values()])
        self.k_com = np.array([m["com"] for m in kinds.values()]).reshape(-1, 3)
        self.k_centre = np.array([m["magnet"]["centre"] for m in kinds.values()], dtype=np.float64).reshape(-1, 3)

        width = max([len(x["weights"]) for x in sources], default=0)
        pw = [pad(x, width) for x in sources]
        self.src_object = [x["object"] for x in sources]
        self.objects = sorted(set(self.src_object))
        self.src_points = np.stack([p for p, _ in pw]) if pw else np.zeros((0, width, 3))
        self.src_weights = np.stack([w for _, w in pw]) if pw else np.zeros((0, width))
        self.src_centre = np.array([x["centre"] for x in sources]).reshape(-1, 3)
        self.src_range = np.array([x["range"] for x in sources])
        self.src_strength = np.array([x["strength"] for x in sources])
        # for _forces: float arrays (an empty list makes no float array), the cap of a pair per kind
        # and each machine magnet's strength / (4 pi mu0)
        self.src_range = self.src_range.astype(np.float64)
        self.src_k = self.src_strength.astype(np.float64) / (4 * math.pi * MU0)
        self.k_strength = self.k_strength.astype(np.float64)
        self.k_range = self.k_range.astype(np.float64)
        self.k_cap = self.max_force * self.k_mass.astype(np.float64) * G
        if kinds:  # compile _forces now (or load it from numba's cache), not at the first step
            started = time.monotonic()
            self.forces([next(iter(kinds))], (np.zeros((1, 3)), np.array([[0.0, 0, 0, 1]])),
                        lambda o: (np.eye(3), np.zeros(3)))
            self.compile_seconds = time.monotonic() - started

    def describe(self):
        names = sorted({s["name"] for s in self.sources})
        return (f"magnets: {len(self.sources)} of the machine ({', '.join(names[:4])}"
                f"{' ...' if len(names) > 4 else ''}), of the items: "
                + (", ".join(f"{k} ({m['magnet']['name']})" for k, m in self.kinds.items()) or "none")
                + (f"; numba {numba.get_num_threads()} threads (compiled or loaded in "
                   f"{self.compile_seconds:.1f} s)" if self.kinds else ""))

    def forces(self, kinds, item_poses, object_pose):
        """(forces (n, 3), torques (n, 3)) on the items of `kinds` (n kind names) at
        `item_poses` (translations (n, 3), quaternions (n, 4)); `object_pose(object)`:
        (rotation (3, 3), translation (3)) of a scene object now. The pairs (an item and a
        machine magnet within its range; two items, each one's magnet the source for the
        other) are worked out by _forces (numba, the items in parallel), the magnets padded to
        the same count of points with charges of 0."""
        t, q = item_poses
        n = len(t)
        force, torque = np.zeros((n, 3)), np.zeros((n, 3))
        idx = np.array([self.kind_index.get(k, -1) for k in kinds], dtype=np.int64)
        live = np.flatnonzero(idx >= 0)
        if not len(live):
            return force, torque
        if self.sources:
            poses = {o: object_pose(o) for o in self.objects}
            srot = np.stack([poses[o][0] for o in self.src_object])
            smove = np.stack([poses[o][1] for o in self.src_object])
            centres = np.einsum("sij,sj->si", srot, self.src_centre) + smove
            src = np.einsum("sij,skj->ski", srot, self.src_points) + smove[:, None, :]
        else:
            centres, src = self.src_centre, self.src_points
        out = _forces(np.ascontiguousarray(t[live], dtype=np.float64), np.ascontiguousarray(q[live], dtype=np.float64),
                        idx[live], self.k_points, self.k_weights, self.k_com, self.k_centre, self.k_strength, self.k_range,
                        self.k_cap, np.ascontiguousarray(src), self.src_weights, np.ascontiguousarray(centres),
                        self.src_range, self.src_k, self.soft)
        force[live], torque[live] = out[:, :3], out[:, 3:]
        return force, torque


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
        points, weights = block_charges(centre, axis, e1, e2, half, s["grid"])
        area = 4 * half[0] * half[1]
        size = tuple(2 * half)
    else:
        points, weights = charges(centre, axis, radius, half, s["ring"], s.get("rings", 1))
        area = math.pi * radius ** 2
        size = (2 * radius, 2 * half)
    return {"name": name, "points": points, "weights": weights, "centre": centre,
            "strength": GRADES[s["grade"]] * area, "range": s["range"], "size": size}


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
        kinds[kind] = {"magnet": magnet(ms["link"], v, tri, srt_matrix(shapes[0]["srt"]), ms["north"], ms),
                       "mass": model.mass, "com": list(model.com)}
    return Magnets(sources, kinds, settings)
