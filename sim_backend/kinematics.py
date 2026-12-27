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

"""URDF kinematics: joints, world poses of the moving links, and the scene for viewers.

Units are the URDF's: metres and radians, Z up. Poses are given as
{"s": [sx, sy, sz], "r": [qx, qy, qz, qw], "t": [x, y, z]} (scale, rotation, translation).
"""

import math
import os
import xml.etree.ElementTree as ET


# ---- transforms: 4x4 as nested lists ----
def vec(text, default=(0.0, 0.0, 0.0)):
    return tuple(float(v) for v in text.split()) if text else default


def origin_matrix(elem):
    o = elem.find("origin")
    x, y, z = vec(o.get("xyz")) if o is not None else (0.0, 0.0, 0.0)
    r, p, w = vec(o.get("rpy")) if o is not None else (0.0, 0.0, 0.0)
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    return [  # URDF rpy: R = Rz(yaw) Ry(pitch) Rx(roll)
        [cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr, x],
        [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr, y],
        [-sp, cp * sr, cp * cr, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


IDENTITY = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def axis_motion(axis, kind, q):
    """The transform a joint adds at value q: a slide along, or a turn about, its axis."""
    x, y, z = axis
    if kind == "prismatic":
        return [[1, 0, 0, x * q], [0, 1, 0, y * q], [0, 0, 1, z * q], [0, 0, 0, 1]]
    c, s, t = math.cos(q), math.sin(q), 1 - math.cos(q)
    return [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0],
        [0, 0, 0, 1],
    ]


def srt(m, scale=(1, 1, 1)):
    """{"s", "r", "t"} of a 4x4 rigid transform, with the scale applied before it."""
    x, y, z, *q = pose(m)
    return {"s": list(scale), "r": q, "t": [x, y, z]}


def quat_mul(a, b):
    """a * b of quaternions [x, y, z, w]."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz]


def pose(m):
    """[x, y, z, qx, qy, qz, qw] of a 4x4 transform."""
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        q = (0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        q = ((m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        q = ((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s, (m[1][0] - m[0][1]) / s)
    return [round(v, 7) for v in (m[0][3], m[1][3], m[2][3], *q)]


# ---- the model ----
class Joint:
    def __init__(self, el, max_linear, max_angular):
        self.name = el.get("name")
        self.type = el.get("type")
        self.parent = el.find("parent").get("link")
        self.child = el.find("child").get("link")
        self.origin = origin_matrix(el)
        ax = el.find("axis")
        a = vec(ax.get("xyz") if ax is not None else None, (1.0, 0.0, 0.0))
        n = math.sqrt(sum(v * v for v in a)) or 1.0
        self.axis = tuple(v / n for v in a)
        lim = el.find("limit")
        self.lower = float(lim.get("lower", 0)) if lim is not None else 0.0
        self.upper = float(lim.get("upper", 0)) if lim is not None else 0.0
        if self.type == "continuous" or self.lower >= self.upper:
            self.lower, self.upper = (-math.pi, math.pi) if self.type != "prismatic" else (0.0, 0.0)
        cap = max_linear if self.type == "prismatic" else max_angular
        v = float(lim.get("velocity", cap)) if lim is not None else cap
        self.velocity = min(v, cap) if v > 0 else cap
        mimic = el.find("mimic")
        self.mimic = None
        if mimic is not None:
            self.mimic = (mimic.get("joint"), float(mimic.get("multiplier", 1)), float(mimic.get("offset", 0)))

    @property
    def moving(self):
        return self.type in ("revolute", "continuous", "prismatic")

    @property
    def free(self):
        """The link below it moves freely (URDF floating): the physics says where it is, and the
        model has it where its origin puts it at the start."""
        return self.type == "floating"

    def clamp(self, q):
        return q if self.type == "continuous" else min(max(q, self.lower), self.upper)

    def describe(self):
        return {"name": self.name, "type": self.type, "lower": self.lower, "upper": self.upper,
                "child": self.child, "velocity": self.velocity,
                "mimic": self.mimic and {"joint": self.mimic[0], "multiplier": self.mimic[1], "offset": self.mimic[2]}}


class Model:
    """A URDF: its joints, the world pose of its moving links, and its scene."""

    def __init__(self, urdf, max_linear=0.05, max_angular=3.0):
        """`urdf` is a path or a parsed <robot> element."""
        root = urdf if isinstance(urdf, ET.Element) else ET.parse(urdf).getroot()
        self.root = root
        self.joints = [Joint(j, max_linear, max_angular) for j in root.findall("joint")]
        self.by_child = {j.child: j for j in self.joints}
        self.moving = [j for j in self.joints if j.moving]
        self.by_name = {j.name: j for j in self.moving}
        self.floating = [j for j in self.joints if j.free]
        # every link that moves (with a joint, or freely), as the viewer places them
        self.bodies = [j.child for j in self.joints if j.moving or j.free]
        # world transforms of the links no moving joint carries: they never change
        self._fixed_world = {}
        self._mounts = {}

    def _is_fixed(self, link):
        while link in self.by_child:
            j = self.by_child[link]
            if j.moving:
                return False
            link = j.parent
        return True

    def world(self, link, values, cache):
        if link in self._fixed_world:
            return self._fixed_world[link]
        if link in cache:
            return cache[link]
        j = self.by_child.get(link)
        if j is None:
            m = IDENTITY
        else:
            m = matmul(self.world(j.parent, values, cache), j.origin)
            if j.moving:
                m = matmul(m, axis_motion(j.axis, j.type, values.get(j.name, 0.0)))
        if self._is_fixed(link):
            self._fixed_world[link] = m
        else:
            cache[link] = m
        return m

    def body_poses(self, values):
        """{moving link: srt} at the joint values `values` (missing joints at 0). A free link is
        where it starts, and so are the links it carries."""
        out, cache = {j.child: srt(self.world(j.child, {}, {})) for j in self.floating}, None
        for j in self.moving:
            mount = self._mount(j)
            q = values.get(j.name, 0.0)
            if mount is None:  # a moving joint below another one: the general way
                cache = {} if cache is None else cache
                out[j.child] = srt(self.world(j.child, values, cache))
                continue
            t, rot, quat = mount
            ax, ay, az = j.axis
            if j.type == "prismatic":  # slides along the axis, in the mount's frame
                out[j.child] = {"s": [1, 1, 1], "r": list(quat), "t": [
                    t[i] + (rot[i][0] * ax + rot[i][1] * ay + rot[i][2] * az) * q for i in range(3)]}
            else:  # turns about the axis: mount quaternion * axis-angle quaternion
                h = 0.5 * q
                sh = math.sin(h)
                out[j.child] = {"s": [1, 1, 1], "r": quat_mul(quat, (ax * sh, ay * sh, az * sh, math.cos(h))),
                                "t": list(t)}
        return out

    def _mount(self, j):
        """(translation, rotation 3x3, quaternion) of a moving joint's frame at 0 when no
        moving joint is above it (it never changes), else None. Computed once."""
        if j.name not in self._mounts:
            if self._is_fixed(j.parent):
                m = matmul(self.world(j.parent, {}, {}), j.origin)
                x, y, z, *quat = pose(m)
                self._mounts[j.name] = ((m[0][3], m[1][3], m[2][3]), [row[:3] for row in m[:3]], tuple(quat))
            else:
                self._mounts[j.name] = None
        return self._mounts[j.name]

    def object_of(self, link):
        """(object id, transform of the link in that object). A link below a moving joint
        belongs to the nearest moving link above it (itself included; a free link is one); a
        link that never moves (ground) is an object of its own."""
        rel, top = IDENTITY, link
        while top in self.by_child and not (self.by_child[top].moving or self.by_child[top].free):
            j = self.by_child[top]
            rel = matmul(j.origin, rel)
            top = j.parent
        if top in self.by_child:
            return top, rel
        return link, IDENTITY

    def carrier_of(self, link):
        """The free link that carries `link` (itself not counted), or None."""
        while link in self.by_child:
            link = self.by_child[link].parent
            if link in self.by_child and self.by_child[link].free:
                return link
        return None

    def static_poses(self):
        """{id: srt} of the ground objects, in the model: they never change."""
        cache = {}
        return {obj["id"]: srt(self.world(obj["id"], {}, cache))
                for obj in self.scene()["objects"] if not obj["dynamic"]}

    def scene(self):
        materials = {}
        for m in self.root.findall("material"):
            c = m.find("color")
            if c is not None:
                materials[m.get("name")] = c.get("rgba")
        objects = {}
        for el in self.root.findall("link"):
            name = el.get("name")
            obj, rel = self.object_of(name)
            if obj not in objects:
                objects[obj] = {"id": obj, "dynamic": obj in self.bodies, "visuals": [], "collisions": []}
            joint = self.by_child[name].name if name in self.by_child else None
            for tag, key in (("visual", "visuals"), ("collision", "collisions")):
                for shape in el.findall(tag):
                    geometry, scale = shape_geometry(shape.find("geometry"))
                    if geometry is None:
                        continue
                    item = {"link": name, "joint": joint, "geometry": geometry,
                            "srt": srt(matmul(rel, origin_matrix(shape)), scale)}
                    if tag == "visual":
                        mat = shape.find("material")
                        rgba = None
                        if mat is not None:
                            c = mat.find("color")
                            rgba = c.get("rgba") if c is not None else materials.get(mat.get("name"))
                        item["color"] = list(vec(rgba, (0.75, 0.75, 0.75, 1.0)))
                    objects[obj][key].append(item)
        # every moving link is an object, with shapes or not; a ground link only with shapes
        for link in self.bodies:
            objects.setdefault(link, {"id": link, "dynamic": True, "visuals": [], "collisions": []})
        kept = [o for o in objects.values() if o["dynamic"] or o["visuals"] or o["collisions"]]
        return {"units": "m", "up": "z", "objects": kept,
                "joints": [j.describe() for j in self.moving]}


def mesh_name(filename):
    """The file name a mesh is served under: meshes sit next to the URDF."""
    if "://" in filename:
        filename = filename.split("://", 1)[1].split("/", 1)[-1]
    return os.path.basename(filename)


def shape_geometry(g):
    """({geometry}, scale) of a URDF <geometry>, or (None, None) if unsupported."""
    if g is None:
        return None, None
    mesh = g.find("mesh")
    if mesh is not None:
        return {"mesh": "/mesh/" + mesh_name(mesh.get("filename"))}, vec(mesh.get("scale"), (1.0, 1.0, 1.0))
    box = g.find("box")
    if box is not None:
        return {"box": list(vec(box.get("size")))}, (1, 1, 1)
    cyl = g.find("cylinder")
    if cyl is not None:
        return {"cylinder": [float(cyl.get("radius")), float(cyl.get("length"))]}, (1, 1, 1)
    sph = g.find("sphere")
    if sph is not None:
        return {"sphere": float(sph.get("radius"))}, (1, 1, 1)
    return None, None
