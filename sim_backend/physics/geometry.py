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

"""Geometry for the physics world: STL meshes, their connected pieces and
convexity, convex hulls of fewer vertices, and poses (srt: {"s", "r": [x, y, z, w], "t"})."""

import hashlib
import io
import math
import os
import struct
from pathlib import Path

import numpy as np

from kinematics import origin_matrix

STL_RECORD = np.dtype([("normal", "<3f4"), ("v", "<3f4", (3,)), ("attr", "<u2")])


def ball_of(v):
    """(centre, radius) of the ball whose surface the points `v` lie on, or ValueError when they
    do not (within 0.5 % of the radius, or 0.01 mm)."""
    centre = (v.min(axis=0) + v.max(axis=0)) / 2
    d = np.linalg.norm(v - centre, axis=1)
    radius = float(d.max())
    if radius - d.min() > max(0.005 * radius, 1e-5):
        raise ValueError(f"collision sphere: the item's meshes are no ball (their points are {d.min() * 1000:.3f} to "
                         f"{radius * 1000:.3f} mm from the middle)")
    return centre, radius


def inertial_of(links):
    """(mass, centre of mass (3), inertia about it (3x3)) of links together, from their <inertial>:
    [(the <link> element, its 4x4 place in the frame wanted)]."""
    found = []
    for link, place in links:
        el = link.find("inertial")
        if el is None or el.find("mass") is None:
            continue
        m = float(el.find("mass").get("value"))
        world = np.asarray(place) @ np.array(origin_matrix(el))
        i = el.find("inertia")
        get = (lambda k: float(i.get(k, 0))) if i is not None else (lambda k: 0.0)
        local = np.array([[get("ixx"), get("ixy"), get("ixz")],
                          [get("ixy"), get("iyy"), get("iyz")],
                          [get("ixz"), get("iyz"), get("izz")]])
        rot = world[:3, :3]
        found.append((m, world[:3, 3], rot @ local @ rot.T))
    mass = sum(m for m, _, _ in found)
    if mass <= 0:
        return 0.0, np.zeros(3), np.zeros((3, 3))
    com = sum(m * c for m, c, _ in found) / mass
    inertia = np.zeros((3, 3))
    for m, c, i in found:  # parallel axes, to the common centre of mass
        d = c - com
        inertia += i + m * (d @ d * np.eye(3) - np.outer(d, d))
    return mass, com, inertia


def inverse_rigid(m):
    """The inverse of a 4x4 rigid transform."""
    out = np.eye(4)
    out[:3, :3] = m[:3, :3].T
    out[:3, 3] = -m[:3, :3].T @ m[:3, 3]
    return out


def principal(inertia):
    """(principal moments (3), quaternion [x, y, z, w] of their axes) of an inertia (3x3)."""
    moments, axes = np.linalg.eigh(inertia)
    if np.linalg.det(axes) < 0:
        axes[:, 2] = -axes[:, 2]
    return moments.tolist(), quaternion(axes)


def read_stl(path):
    """(vertices (N, 3) float64, triangles (M, 3) uint32) of a binary STL, shared vertices merged."""
    data = Path(path).read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    corners = np.frombuffer(data, dtype=STL_RECORD, count=count, offset=84)["v"].reshape(-1, 3)
    vertices, index = np.unique(corners.astype(np.float64).round(7), axis=0, return_inverse=True)
    return vertices, index.reshape(-1, 3).astype(np.uint32)


def parts(count, triangles):
    """The vertex indices of each connected part of a mesh (triangles sharing vertices)."""
    parent = np.arange(count)
    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for a, b, c in triangles:
        ra, rb, rc = find(a), find(b), find(c)
        parent[rb] = ra
        parent[find(rc)] = ra
    roots = np.array([find(i) for i in range(count)])
    used = np.zeros(count, bool)
    used[triangles.ravel()] = True
    return [np.flatnonzero((roots == r_) & used) for r_ in np.unique(roots[used])]


def submesh(vertices, triangles, part):
    """(vertices, triangles) of the part of a mesh whose vertices are `part`."""
    index = np.full(len(vertices), -1)
    index[part] = np.arange(len(part))
    keep = np.isin(triangles[:, 0], part)
    return vertices[part], index[triangles[keep]].astype(np.uint32)


def convex(vertices, triangles, depth=2e-5, sliver=2e-5):
    """Whether a closed mesh is convex: every edge between two triangles folds outward (a
    closed surface that is convex at each edge is convex). An edge where the neighbour's far
    corner stands more than `depth` (m) in front of a triangle's plane makes it concave: a
    curved face tessellated with points inside it folds inward by a few micrometres. The
    STL's single-precision corners tilt the normals of thin triangles, so edges of triangles
    narrower than `sliver` (m) are left out of the test. An open or non-manifold mesh is not
    convex (its hull would fill it)."""
    a, b, c = (vertices[triangles[:, k]] for k in range(3))
    cross = np.cross(b - a, c - a)
    area2 = np.linalg.norm(cross, axis=1)
    longest = np.max([np.linalg.norm(b - a, axis=1), np.linalg.norm(c - b, axis=1),
                      np.linalg.norm(a - c, axis=1)], axis=0)
    wide = area2 / np.maximum(longest, 1e-30) > sliver
    normal = cross / np.maximum(area2, 1e-30)[:, None]
    # each directed edge (i -> j) of each triangle; its twin is j -> i in the neighbour
    tri = np.repeat(np.arange(len(triangles)), 3)
    start = triangles.reshape(-1)
    end = triangles[:, [1, 2, 0]].reshape(-1)
    opposite = triangles[:, [2, 0, 1]].reshape(-1)
    key = start.astype(np.int64) * (len(vertices) + 1) + end
    twin = end.astype(np.int64) * (len(vertices) + 1) + start
    order = np.argsort(key)
    pos = np.searchsorted(key[order], twin)
    pos = np.minimum(pos, len(key) - 1)
    found = key[order][pos] == twin
    if not found.all() or len(np.unique(key)) != len(key):
        return False
    other = tri[order][pos]
    # the neighbour's far corner must not stand in front of this triangle's plane
    lift = np.einsum("ij,ij->i", vertices[opposite[order][pos]] - vertices[start], normal[tri])
    test = wide[tri] & wide[other]
    return not (lift[test] > depth).any()


DECOMPOSE_VERSION = 1  # raise when the decomposition's result changes (the cache keys on it)


def decompose(vertices, triangles, threshold, cache=None):
    """Convex pieces (a list of vertex arrays) of a closed mesh by CoACD, kept in the folder
    `cache` under a hash of the mesh, the threshold and DECOMPOSE_VERSION."""
    key = hashlib.sha256()
    for a in (np.ascontiguousarray(vertices, dtype=np.float64), np.ascontiguousarray(triangles, dtype=np.int64)):
        key.update(a.tobytes())
    key.update(f"{threshold!r} {DECOMPOSE_VERSION}".encode())
    path = Path(cache) / f"coacd-{key.hexdigest()[:32]}.npz" if cache else None
    if path is not None and path.is_file():
        with np.load(path) as z:
            return np.split(z["vertices"], np.cumsum(z["counts"])[:-1])
    import coacd
    coacd.set_log_level("error")
    pieces = [np.asarray(v, dtype=np.float64) for v, _ in
              coacd.run_coacd(coacd.Mesh(vertices, np.asarray(triangles, dtype=np.int64)), threshold=threshold)]
    if path is not None:
        buf = io.BytesIO()
        np.savez(buf, vertices=np.concatenate(pieces), counts=np.array([len(p) for p in pieces]))
        tmp = path.with_suffix(f".{os.getpid()}.tmp")
        tmp.write_bytes(buf.getvalue())
        os.replace(tmp, path)
    return pieces


def extended(points, shift):
    """Points whose hull is the convex piece `points` swept along `shift` (collision extend)."""
    return np.concatenate([points, points + np.asarray(shift, dtype=float)])


def support_points(vertices, tolerance, checks=20000):
    """The vertices of a convex hull of fewer vertices (collision simplify), within about
    `tolerance` of the full hull: for directions spread evenly over the sphere (a Fibonacci
    lattice, spaced so that a round piece's hull would come that much inside), the vertex
    farthest out in each; then, for `checks` directions, where the hull of those still comes
    inside the full one by more than `tolerance` (a convex hull's distance in a direction is
    its support), the vertex farthest out there is added, until none does. The tolerance holds
    in those directions (between them a little more, by their spacing)."""
    centre = 0.5 * (vertices.min(axis=0) + vertices.max(axis=0))
    local = vertices - centre
    radius = np.linalg.norm(local, axis=1).max()
    spacing = math.pi / 2 if radius <= tolerance else 2 * math.acos(1 - tolerance / radius)
    picked = set(_farthest(local, _directions(min(max(int(math.ceil(4 * math.pi / spacing ** 2)), 14), checks))))
    directions = _directions(checks)
    full = np.concatenate([(local @ d.T).max(axis=0) for d in np.array_split(directions, max(1, len(directions) // 2000))])
    while True:
        kept = local[sorted(picked)]
        short = full - (kept @ directions.T).max(axis=0) > tolerance
        if not short.any():
            return vertices[sorted(picked)]
        picked.update(_farthest(local, directions[short]))


def _directions(count):
    """`count` unit vectors spread evenly over the sphere (a Fibonacci lattice)."""
    k = np.arange(count) + 0.5
    z = 1 - 2 * k / count
    phi = math.pi * (1 + 5 ** 0.5) * k
    rho = np.sqrt(1 - z * z)
    return np.stack([rho * np.cos(phi), rho * np.sin(phi), z], axis=1)


def _farthest(points, directions):
    """Index of the point farthest out in each direction (in chunks, to bound the memory)."""
    return {int(i) for d in np.array_split(directions, max(1, len(directions) // 2000))
            for i in np.argmax(points @ d.T, axis=0)}


def srt_matrix(srt):
    """4x4 of {"s", "r": [x, y, z, w], "t"}: translate * rotate * scale."""
    x, y, z, w = srt["r"]
    rot = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    m = np.eye(4)
    m[:3, :3] = rot * np.asarray(srt["s"], dtype=float)
    m[:3, 3] = srt["t"]
    return m


def quaternion(rot):
    """[x, y, z, w] of a 3x3 rotation matrix."""
    tr = rot[0, 0] + rot[1, 1] + rot[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = ((rot[2, 1] - rot[1, 2]) / s, (rot[0, 2] - rot[2, 0]) / s, (rot[1, 0] - rot[0, 1]) / s, 0.25 * s)
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2]) * 2
        q = (0.25 * s, (rot[0, 1] + rot[1, 0]) / s, (rot[0, 2] + rot[2, 0]) / s, (rot[2, 1] - rot[1, 2]) / s)
    elif rot[1, 1] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2]) * 2
        q = ((rot[0, 1] + rot[1, 0]) / s, 0.25 * s, (rot[1, 2] + rot[2, 1]) / s, (rot[0, 2] - rot[2, 0]) / s)
    else:
        s = math.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1]) * 2
        q = ((rot[0, 2] + rot[2, 0]) / s, (rot[1, 2] + rot[2, 1]) / s, 0.25 * s, (rot[1, 0] - rot[0, 1]) / s)
    return [float(v) for v in q]


def rotation_vector(q):
    """The scaled axis (axis * angle) of a quaternion [x, y, z, w]."""
    x, y, z, w = q
    s = math.sqrt(x * x + y * y + z * z)
    if s < 1e-12:
        return (0.0, 0.0, 0.0)
    angle = 2 * math.atan2(s, w)
    return (x / s * angle, y / s * angle, z / s * angle)


def cross_2d(a, b):
    return a[0] * b[1] - a[1] * b[0]


def hull_2d(points):
    """The convex hull of 2D points, counterclockwise (monotone chain)."""
    p = np.unique(np.round(points, 9), axis=0)
    p = p[np.lexsort((p[:, 1], p[:, 0]))]

    def half(pts):
        out = []
        for q in pts:
            while len(out) >= 2 and cross_2d(out[-1] - out[-2], q - out[-2]) <= 0:
                out.pop()
            out.append(q)
        return out

    lower, upper = half(p), half(p[::-1])
    return np.array(lower[:-1] + upper[:-1])
