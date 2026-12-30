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

"""The physics world (MuJoCo, through its Python binding).

Built from the scene (kinematics.Model.scene), each part as phy_model.yaml says
(physics_config):
- a ground part's collision shapes are geoms of the world body;
- a moving part is a body of its own on a free joint, heavy and with its weight held up
  (gravcomp), whose position and velocity the motion writes at each step: MuJoCo has no
  kinematic bodies, and a mocap body (moved by its position alone) carries nothing on it by
  friction (a turntable left what lay on it where it was). The velocity is the one that
  takes it from where it is to where `drive` says it goes next, over the step.

MuJoCo collides a mesh as its convex hull: collision `mesh` takes each
connected piece of a mesh, its hull when it is convex (geometry.convex) and else convex
pieces from CoACD (`concavity`, its threshold), kept in $MESH_CACHE; `hull` takes each
piece's hull; `simplify` thins each hull's vertices (geometry.support_points).

A belt (phy_model.yaml `surface`, set_surfaces) is a ground part whose contacts carry what lies
on it: MuJoCo's geom surfacevel, a velocity and a turn per geom, written at each step from
the speed of the joint that drives it. Each convex piece gets the rigid motion (a velocity
and a turn about the belt's axis) that fits best the loop's run at the points of the loop
that lie on the piece (spread evenly along the loop): the loop is the outline of the belt
across its axis, run round the axis the way the joint turns.

A dynamic part (phy_model.yaml `type: dynamic`) is a body on a free joint with the mass and inertia of its
links and of the parts it carries (dynamic_bodies): nothing writes its pose. The parts it carries
(`body: carried`) are no bodies of their own: their shapes are its geoms, and `poses` puts them on it.

A propeller (a part's `propeller`) pushes with the square of its joint's speed (_propel): one that a dynamic
part carries, on that part; a jointed one, on its own body, whose joint passes it on.

A jointed part (`type: jointed`) is a body below that of the part it is on (a dynamic or another jointed one, or
the ground), on a hinge or a slide (jointed_parts). It touches nothing of the assembly it belongs to: the parts
of the dynamic part that carries it, or the ground and the jointed parts it is linked with. A held one's joint has an equality constraint to the value `drive`
gives; a loose one's (`loose`) turns as its motor (drive_motors) and the contacts make it, and
`joint_value` says how far. A motor's torque falls with its speed: the part that does not is applied,
the rest is the joint's damping. A differential is a fixed tendon held at 0: the input's joint less half of each
output's.

The items (items.py, phy_model.yaml `items`) are dynamic bodies, `max` of each kind made at
the start (a MuJoCo model is fixed once compiled): an item not in play is parked out of the
way with no contacts, its magnet off and its weight held up. Contacts (contype / conaffinity): the ground and
the moving parts only with the items and the dynamic parts, those two with everything.

All access must come from one thread at a time: the caller holds a lock.
"""

import fnmatch
import math
import os
import re
import time
from pathlib import Path

import mujoco as mj
import numpy as np

from kinematics import axis_motion
from physics.geometry import ball_of, convex, decompose, extended, hull_2d, inertial_of, inverse_rigid, parts, principal, quaternion, read_stl, rotation_vector, srt_matrix, submesh, support_points
from physics.magnets import PLUGIN

# contype / conaffinity bits: a contact when (contype1 & conaffinity2) or (contype2 & conaffinity1)
GROUND, KINEMATIC, ITEM, DYNAMIC = 1, 4, 2, 8
PART_MASS = 100.0     # kg of a moving part: an item (a few grams) does not move it within a step
PART_INERTIA = 10.0   # kg m^2, the same about every axis (no gyroscopic torque as it turns)
SURFACE_SAMPLE = 0.0005  # m between the points along a belt's loop that its pieces' motions fit
HOLD_TIME = 0.01      # s: the time constant of a held joint and of a differential
PARK_Z = -10.0        # m: where the items not in play wait
GROUND_RGBA, PART_RGBA, ITEM_RGBA = [0.7, 0.7, 0.7, 1], [0.3, 0.5, 0.9, 1], [0.95, 0.92, 0.8, 1]  # mjcf()
SOLVERS = {"Newton": mj.mjtSolver.mjSOL_NEWTON, "CG": mj.mjtSolver.mjSOL_CG, "PGS": mj.mjtSolver.mjSOL_PGS}
CONES = {"pyramidal": mj.mjtCone.mjCONE_PYRAMIDAL, "elliptic": mj.mjtCone.mjCONE_ELLIPTIC}


def pose_of(pos, quat_wxyz):
    w, x, y, z = (float(v) for v in quat_wxyz)
    return {"s": [1, 1, 1], "r": [round(x, 7), round(y, 7), round(z, 7), round(w, 7)],
            "t": [round(float(v), 7) for v in pos]}


def wxyz(rot):
    x, y, z, w = quaternion(rot)
    return [w, x, y, z]


def flat(points, tolerance=1e-6):
    """Whether points lie (nearly) in a plane or on a line: no hull to collide with."""
    c = points - points.mean(axis=0)
    return len(points) < 4 or np.linalg.svd(c, compute_uv=False)[-1] / math.sqrt(len(points)) < tolerance


def rates(before, now, dt):
    """(velocity, angular velocity) that take the 4x4 pose `before` to `now` in `dt`, in the frame they are in."""
    turn = rotation_vector(quaternion(now[:3, :3] @ before[:3, :3].T))
    return (now[:3, 3] - before[:3, 3]) / dt, np.asarray(turn) / dt


def dynamic_bodies(model, parts):
    """{object id: {"mass", "com", "moments", "iquat"}} of the dynamic and the jointed parts, in their
    frames: their links and those of the parts they carry (at the joints' 0). `model`: a kinematics.Model."""
    def body_of(link):
        s = parts.get(oid := model.object_of(link)[0], {"body": None})
        return s["carrier"] if s["body"] == "carried" else oid

    out = {}
    for oid, s in parts.items():
        if s["body"] not in ("dynamic", "jointed"):
            continue
        inverse = inverse_rigid(np.array(model.world(oid, {}, {})))
        links = [(el, inverse @ np.array(model.world(el.get("name"), {}, {}))) for el in model.root.findall("link")
                 if body_of(el.get("name")) == oid]
        mass, com, inertia = inertial_of(links)
        if mass <= 0:
            raise ValueError(f"part {oid}: type {s['type']} needs a mass (<inertial> of its links)")
        moments, (x, y, z, w) = principal(inertia)
        out[oid] = {"mass": mass, "com": com.tolist(), "moments": moments, "iquat": [w, x, y, z]}
    return out


def jointed_parts(model, parts, actuators):
    """{object id: {"on", "root", "held", "axis", "type", "range", "damping", "differential"}} of the jointed parts, each
    after the one it is on. root: the dynamic part that carries it, or the first jointed part of its chain
    from the ground. `actuators`: physics_config's; damping: what its motor's torque loses
    with the speed (N m s/rad, 0 without a motor)."""
    out = {}

    def add(oid):
        s, j = parts[oid], model.by_child[oid]
        if oid in out or s["body"] != "jointed":
            return
        add(s["on"])
        motor = next((a for a in actuators.values() if a["part"] == oid and a["type"] == "motor"), None)
        root = s["carrier"] or (out[s["on"]]["root"] if s["on"] in out else oid)
        out[oid] = {"on": s["on"], "root": root, "held": s["held"], "axis": list(j.axis), "type": j.type,
                    "range": None if j.type == "continuous" or s["held"] else [j.lower, j.upper],
                    "damping": motor["stall_torque"] / abs(motor["speed"]) if motor else 0.0,
                    "differential": s["differential"]}

    for oid in parts:
        add(oid)
    return out


class Physics:
    """A MuJoCo world of the scene. `parts`: {object id: settings} (physics_config);
    `world`: physics_config's world (its `mujoco` settings: `threads` there is the size of
    MuJoCo's thread pool); `dynamic`: dynamic_bodies(); `jointed`: jointed_parts()."""

    def __init__(self, scene, static_poses, initial_poses, mesh_dir, parts, world, dt, dynamic=None, jointed=None):
        started = time.monotonic()
        self.mesh_dirs = {"/mesh/": Path(mesh_dir)}
        self.meshes = {}
        self.static_poses = static_poses
        self.dt = dt
        self.cfg = world["mujoco"]
        self.substeps = 1  # MuJoCo steps per step(); set_substeps changes it
        self.gravity = world["gravity"]
        self.scene = scene
        self.parts = parts
        self.initial = initial_poses
        self.dynamic = dynamic or {}
        self.at_rest = {}        # a part a dynamic one carries -> its place on it with its joint at 0
        for oid, s in parts.items():
            if s["body"] == "carried":
                self.at_rest[oid] = inverse_rigid(srt_matrix(initial_poses[s["carrier"]])) @ srt_matrix(initial_poses[oid])
        self.on_carrier = dict(self.at_rest)   # the same, now
        self.on_carrier_before = self.on_carrier   # and a step ago
        self.jointed = jointed or {}
        # a jointed part -> its place on the part it is on, with its joint at 0
        self.mounts = {oid: inverse_rigid(srt_matrix((initial_poses if j["on"] in initial_poses else static_poses)[j["on"]])) @ srt_matrix(initial_poses[oid])
                       for oid, j in self.jointed.items()}
        self.loose = [oid for oid, j in self.jointed.items() if not j["held"]]
        self.torques = {}        # a loose part -> N m of its motor at standstill (drive_motors)
        self.held_at = {oid: 0.0 for oid, j in self.jointed.items() if j["held"]}  # its joint's value (drive)
        self.propellers = {oid: s["propeller"] for oid, s in parts.items() if s.get("propeller")}
        self.speeds = {}         # a carried propeller -> its joint's speed (drive)
        self.pieces = 0          # convex pieces of the collision shapes
        self.decomposed = [0, 0]  # concave pieces of meshes, and the convex pieces CoACD made of them
        self.decompose_seconds = 0.0
        self.kinds = {}          # kind -> {settings, geoms, mass, com, moments, iquat} (set_item_models)
        self.live = {}           # kind -> slots of its items in play, in the order they came
        self.free = {}           # kind -> its parked slots
        self.items_removed = {}  # kind -> items taken out (remove_fallen_items)
        self.slots = []          # (body, qpos address, dof address, geoms, kind) of every item
        self.magnets = None      # magnets.Magnets (set_magnets)
        self.surfaces = {}       # object id -> {joint, axis, radius} (set_surfaces)
        self.surface_geoms = {}  # object id -> (geom ids, motion per m/s in each geom's frame (n, 6))
        self.generation = {}     # slot -> how many items it has held (item_states' keys)
        self.watched = set()     # object ids whose contacts step() sums up (watch_contacts)
        self.contact_forces = {}  # (object id, kind) -> N, of the last step
        self.model = None
        self._compile()  # without items; set_item_models builds again with them
        self.build_seconds = time.monotonic() - started

    # ---- building -------------------------------------------------------------------------

    def _mesh(self, url):
        if url not in self.meshes:
            prefix = max((p for p in self.mesh_dirs if url.startswith(p)), key=len)
            self.meshes[url] = read_stl(self.mesh_dirs[prefix] / url[len(prefix):])
        return self.meshes[url]

    def _hulls(self, url, mode, s):
        """Vertex arrays of the convex pieces of the mesh at `url` (its own coordinates)."""
        key = ("hulls", url, mode, s.get("concavity"), s.get("simplify"))
        if key in self.meshes:
            return self.meshes[key]
        vertices, triangles = self._mesh(url)
        out = []
        for part in parts(len(vertices), triangles):
            if len(part) < 4:
                continue
            v, t = submesh(vertices, triangles, part)
            if mode == "hull" or convex(v, t):
                pieces = [v]
            else:
                begun = time.monotonic()
                pieces = decompose(v, t, s["concavity"], os.environ.get("MESH_CACHE"))
                self.decompose_seconds += time.monotonic() - begun
                self.decomposed[0] += 1
                self.decomposed[1] += len(pieces)
            for p in pieces:
                if s.get("simplify"):
                    p = support_points(p, s["simplify"])
                if not flat(p):
                    out.append(p)
        self.meshes[key] = out
        return out

    def _geoms(self, spec, body, shapes, placed, s, contype, conaffinity, name):
        """Add the geoms of scene shapes to `body`; `placed` puts the shapes' object in the
        body's frame."""
        collision = s["collision"]
        if collision == "none":
            return
        common = dict(contype=contype, conaffinity=conaffinity,
                      friction=[s["friction"], 0.005, 0.0001], margin=self.cfg["margin"],
                      solref=self.cfg["solref"], solimp=self.cfg["solimp"])
        for k, shape in enumerate(shapes):
            m = placed @ srt_matrix(shape["srt"])
            g = shape["geometry"]
            if "mesh" in g:
                for i, v in enumerate(self._hulls(g["mesh"], collision, s)):
                    v = v @ m[:3, :3].T + m[:3, 3]
                    if s.get("extend"):
                        v = extended(v, placed[:3, :3] @ s["extend"])
                    mesh = spec.add_mesh(name=f"{name}-{k}-{i}")
                    mesh.uservert = v.ravel().tolist()
                    mesh.inertia = mj.mjtMeshInertia.mjMESH_INERTIA_CONVEX
                    body.add_geom(type=mj.mjtGeom.mjGEOM_MESH, meshname=mesh.name, name=mesh.name, **common)
                    self.pieces += 1
                    self.piece_vertices.setdefault(name, []).append((mesh.name, v))
                    self._note_piece(mesh.name, name, k, i, "mesh", v, placed)
                continue
            scale = np.linalg.norm(m[:3, :3], axis=0)
            rot = m[:3, :3] / scale
            place = dict(pos=m[:3, 3].tolist(), quat=wxyz(rot), name=f"{name}-{k}")
            if "box" in g:
                body.add_geom(type=mj.mjtGeom.mjGEOM_BOX, size=(0.5 * np.asarray(g["box"]) * scale).tolist(),
                              **place, **common)
            elif "cylinder" in g:  # along Z, as in URDF
                radius, length = g["cylinder"]
                body.add_geom(type=mj.mjtGeom.mjGEOM_CYLINDER,
                              size=[radius * scale[0], 0.5 * length * scale[2], 0], **place, **common)
            elif "sphere" in g:
                body.add_geom(type=mj.mjtGeom.mjGEOM_SPHERE, size=[g["sphere"] * scale[0], 0, 0], **place, **common)
            else:
                continue
            self.pieces += 1
            kind = next(iter(g))
            half = (0.5 * np.asarray(g["box"]) if kind == "box" else
                    np.array([g["cylinder"][0], g["cylinder"][0], 0.5 * g["cylinder"][1]]) if kind == "cylinder" else
                    np.full(3, g["sphere"]))
            corners = half * np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
            self._note_piece(f"{name}-{k}", name, k, 0, kind, corners @ m[:3, :3].T + m[:3, 3], placed)

    def _note_piece(self, geom, oid, shape, piece, kind, vertices, placed):
        """Remember which collision shape of which part a geom is (for the trace), and its
        bounds in the part's own frame: the same for every copy of a repeated part."""
        local = (vertices - placed[:3, 3]) @ np.linalg.inv(placed[:3, :3]).T
        self.piece_info[geom] = {"object": oid, "shape": shape, "piece": piece, "kind": kind,
                                 "lo": local.min(axis=0), "hi": local.max(axis=0)}

    def _compile(self):
        spec = mj.MjSpec()
        o, c = spec.option, self.cfg
        o.timestep = self.dt / self.substeps
        o.gravity = self.gravity
        o.solver = SOLVERS[c["solver"]]
        o.cone = CONES[c["cone"]]
        o.iterations = c["iterations"]
        o.ls_iterations = c["ls_iterations"]
        o.impratio = c["impratio"]
        o.magnetic = c["magnetic"]
        o.noslip_iterations = c["noslip_iterations"]
        self.pieces = 0
        self.piece_vertices = {}  # object id -> [(geom name, its vertices in the body's frame)]
        self.piece_info = {}      # geom name -> the part's collision shape it is (_note_piece)
        for obj in self.scene["objects"]:
            oid, s = obj["id"], self.parts[obj["id"]]
            try:
                if s["body"] == "fixed":
                    self._geoms(spec, spec.worldbody, obj["collisions"], srt_matrix(self.static_poses[oid]), s,
                                GROUND, 0, oid)
                    self._magnets(spec.worldbody, oid, srt_matrix(self.static_poses[oid]))
                elif s["body"] in ("carried", "jointed"):
                    continue  # with its carrier, or below
                elif s["body"] == "dynamic":
                    pose, t = self.initial[oid], self.dynamic[oid]
                    b = spec.worldbody.add_body(name=oid, pos=pose["t"], quat=wxyz(srt_matrix(pose)[:3, :3]))
                    b.add_freejoint(name=oid)
                    b.mass, b.ipos, b.iquat, b.inertia = t["mass"], t["com"], t["iquat"], t["moments"]
                    b.explicitinertial = True
                    everything = GROUND | KINEMATIC | ITEM | DYNAMIC
                    self._geoms(spec, b, obj["collisions"], np.eye(4), s, DYNAMIC, everything, oid)
                    self._magnets(b, oid, np.eye(4))
                    for part in self.scene["objects"]:
                        if part["id"] in self.at_rest and self.parts[part["id"]]["carrier"] == oid:
                            self._geoms(spec, b, part["collisions"], self.at_rest[part["id"]], self.parts[part["id"]],
                                        DYNAMIC, everything, part["id"])
                            self._magnets(b, part["id"], self.at_rest[part["id"]])
                    self._add_jointed(spec, {oid: b}, [p for p, j in self.jointed.items() if j["root"] == oid])
                else:
                    pose = self.initial[oid]
                    b = spec.worldbody.add_body(name=oid, pos=pose["t"], quat=wxyz(srt_matrix(pose)[:3, :3]))
                    b.add_freejoint(name=oid)
                    b.mass, b.inertia, b.explicitinertial, b.gravcomp = PART_MASS, [PART_INERTIA] * 3, True, 1.0
                    self._geoms(spec, b, obj["collisions"], np.eye(4), s, KINEMATIC, 0, oid)
                    self._magnets(b, oid, np.eye(4))
            except ValueError as e:
                raise ValueError(f"part {oid}: {e}") from None
        grounded = [oid for oid in self.jointed if self.parts[oid]["carrier"] is None]
        for root in dict.fromkeys(self.jointed[oid]["root"] for oid in grounded):
            self._add_jointed(spec, {}, [oid for oid in grounded if self.jointed[oid]["root"] == root])
        n = 0
        for kind, t in self.kinds.items():
            ts = t["settings"]
            for i in range(ts["max"]):
                name = f"item_{kind}_{i}"
                b = spec.worldbody.add_body(name=name, pos=self._park(n))
                n += 1
                b.add_freejoint(name=name)
                b.mass, b.ipos, b.iquat, b.inertia = t["mass"], t["com"], t["iquat"], t["moments"]
                b.explicitinertial = True
                for k, g in enumerate(t["geoms"]):
                    kw = dict(contype=0, conaffinity=0, friction=[ts["friction"], 0.005, 0.0001],
                              margin=self.cfg["margin"], solref=self.cfg["solref"], solimp=self.cfg["solimp"])
                    if g[0] == "box":
                        b.add_geom(type=mj.mjtGeom.mjGEOM_BOX, size=g[1].tolist(), pos=g[2].tolist(), **kw)
                    elif g[0] == "sphere":
                        b.add_geom(type=mj.mjtGeom.mjGEOM_SPHERE, size=[g[1], 0, 0], pos=g[2].tolist(), **kw)
                    else:
                        mesh = spec.add_mesh(name=f"{name}-{k}")
                        mesh.uservert = g[1].ravel().tolist()
                        mesh.inertia = mj.mjtMeshInertia.mjMESH_INERTIA_CONVEX
                        b.add_geom(type=mj.mjtGeom.mjGEOM_MESH, meshname=mesh.name, **kw)
                if self.magnets:
                    self.magnets.add_item(b, kind, i)
        self._join(spec)
        self.threads = self.cfg["threads"] or os.cpu_count() or 1
        if self.magnets:
            self.magnets.add_plugin(spec, self.threads)
        try:
            self.model = spec.compile()
        except ValueError as e:
            raise ValueError(f"MuJoCo: {e}") from None
        self.spec = spec  # for mjcf()
        self.data = mj.MjData(self.model)
        # world.mujoco.threads: a thread pool runs the collision detection in parallel
        if self.threads > 1:
            mj.mju_threadpool(self.data, self.threads)
        m = self.model
        self.bodies = {}  # moving object id -> (body id, qpos address, dof address)
        self.free_bodies = {}  # the same of the dynamic parts
        for obj in self.scene["objects"]:
            kind = self.parts[obj["id"]]["body"]
            if kind in ("kinematic", "dynamic"):
                b = m.body(obj["id"]).id
                j = m.body_jntadr[b]
                (self.bodies if kind == "kinematic" else self.free_bodies)[obj["id"]] = (
                    b, m.jnt_qposadr[j], m.jnt_dofadr[j])
        # jointed part -> (qpos address, dof address, its constraint to a value or -1)
        self.joint_at = {oid: (m.joint(oid).qposadr[0], m.joint(oid).dofadr[0],
                               m.equality(oid).id if j["held"] else -1) for oid, j in self.jointed.items()}
        self.current = {oid: srt_matrix(self.initial[oid]) for oid in self.bodies}
        self.before = self.current   # where they were a step ago
        self.next = dict(self.current)
        self.slots = []
        self.live, self.free = {}, {}
        for kind, t in self.kinds.items():
            self.live[kind], self.free[kind] = [], []
            for i in range(t["settings"]["max"]):
                b = m.body(f"item_{kind}_{i}").id
                j = m.body_jntadr[b]
                geoms = np.arange(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b])
                self.free[kind].append(len(self.slots))
                self.slots.append((b, m.jnt_qposadr[j], m.jnt_dofadr[j], geoms, kind))
                m.body_gravcomp[b] = 1.0
        self.geom_info = {m.geom(name).id: info for name, info in self.piece_info.items()}
        self._watched_geoms()
        self.slot_of_geom = np.full(m.ngeom, -1)
        for n, (_, _, _, geoms, _) in enumerate(self.slots):
            self.slot_of_geom[geoms] = n
        mj.mj_forward(m, self.data)
        if self.surfaces:
            self._surface_motions()

    def _magnets(self, body, oid, placed):
        if self.magnets:
            self.magnets.add_sources(body, oid, placed)

    def _add_jointed(self, spec, made, oids):
        """The bodies of the jointed parts `oids` of one assembly (each after the one it is on). `made`: {the
        dynamic part that carries them: its body}, empty when they are on the ground."""
        objects = {o["id"]: o for o in self.scene["objects"]}
        touches = KINEMATIC | ITEM | DYNAMIC | (GROUND if made else 0)
        for oid in oids:
            j, at, t = self.jointed[oid], self.mounts[oid], self.dynamic[oid]
            if j["on"] in made:
                parent = made[j["on"]]
            else:  # a ground part
                parent, at = spec.worldbody, srt_matrix(self.initial[oid])
            b = parent.add_body(name=oid, pos=at[:3, 3].tolist(), quat=wxyz(at[:3, :3]))
            b.mass, b.ipos, b.iquat, b.inertia = t["mass"], t["com"], t["iquat"], t["moments"]
            b.explicitinertial = True
            joint = b.add_joint(name=oid, axis=j["axis"], damping=j["damping"],
                                type=mj.mjtJoint.mjJNT_SLIDE if j["type"] == "prismatic" else mj.mjtJoint.mjJNT_HINGE)
            if j["range"]:
                joint.range, joint.limited = j["range"], mj.mjtLimited.mjLIMITED_TRUE
            self._geoms(spec, b, objects[oid]["collisions"], np.eye(4), self.parts[oid], DYNAMIC, touches, oid)
            self._magnets(b, oid, np.eye(4))
            for other in made:
                spec.add_exclude(bodyname1=other, bodyname2=oid)
            made[oid] = b

    def _join(self, spec):
        """The constraints of the jointed parts: the held joints to their values, the differentials."""
        if not self.jointed:
            return
        spec.compiler.degree = False  # the joints' ranges
        solref = [max(HOLD_TIME, 2 * self.dt), 1.0]
        for oid, j in self.jointed.items():
            if j["held"]:
                spec.add_equality(name=oid, type=mj.mjtEq.mjEQ_JOINT, objtype=mj.mjtObj.mjOBJ_JOINT, name1=oid,
                                  data=[self.held_at[oid]] + [0.0] * (mj.mjNEQDATA - 1), solref=solref)
            if j["differential"]:
                tendon = spec.add_tendon(name=oid)
                tendon.wrap_joint(oid, 1.0)
                for other in j["differential"]:
                    tendon.wrap_joint(other, -0.5)
                spec.add_equality(name=f"{oid}-differential", type=mj.mjtEq.mjEQ_TENDON,
                                  objtype=mj.mjtObj.mjOBJ_TENDON, name1=oid, data=[0.0] * mj.mjNEQDATA, solref=solref)

    def _park(self, i):
        return [0.05 * (i % 20), 0.05 * (i // 20), PARK_Z]

    def set_item_models(self, models):
        """The kinds of items: {kind: (items.ItemModel, settings (physics_config `items`))},
        by their collision: round_box: a hull of the box with its corners rounded by
        round_radius, sampled; box: a box; sphere: a sphere; hull: each piece's hull; none: left out. Builds
        the model again with `max` bodies of each kind; any items in play are gone."""
        kinds = {}
        for kind, (model, settings) in models.items():
            try:
                kinds[kind] = self._item_kind(model, settings)
            except ValueError as e:
                raise ValueError(f"items.{kind}: {e}") from None
        self.kinds = kinds
        self.items_removed = {kind: 0 for kind in kinds}
        self._compile()

    def _item_kind(self, model, settings):
        self.mesh_dirs[model.mesh_prefix] = model.dir
        geoms, pooled = [], []
        for shape in model.collisions:
            mode = settings["collision"]
            for pattern, over in settings["links"].items():
                if fnmatch.fnmatchcase(shape["link"], pattern):
                    mode = over.get("collision", mode)
            if mode == "none":
                continue
            if "mesh" not in shape["geometry"]:
                raise ValueError(f"link {shape['link']} has a primitive shape (meshes only)")
            local, triangles = self._mesh(shape["geometry"]["mesh"])
            m = srt_matrix(shape["srt"])
            if mode == "hull":
                for v in self._hulls(shape["geometry"]["mesh"], "hull", {}):
                    geoms.append(("mesh", v @ m[:3, :3].T + m[:3, 3]))
                continue
            pooled.append((mode, local @ m[:3, :3].T + m[:3, 3]))
        for mode in sorted({p[0] for p in pooled}):
            v = np.concatenate([p[1] for p in pooled if p[0] == mode])
            if mode == "sphere":
                centre, radius = ball_of(v)
                geoms.append(("sphere", radius, centre))
                continue
            lo, hi = v.min(axis=0), v.max(axis=0)
            centre, half = (lo + hi) / 2, (hi - lo) / 2
            radius = settings["round_radius"] if mode == "round_box" else 0.0
            if radius >= half.min():
                raise ValueError(f"round_radius {radius} m is not below half the item's smallest size")
            if radius > 0:
                q = np.maximum(np.abs(v - centre) - (half - radius), 0.0)
                if (np.linalg.norm(q, axis=1) - radius).max() > 1e-5:
                    raise ValueError("the item's meshes stand outside the rounded box: round_radius "
                                     f"{radius} m is larger than the item's own rounding")
                geoms.append(("mesh", rounded_box(centre, half, radius)))
            else:
                geoms.append(("box", half, centre))
        if not geoms:
            raise ValueError("the item has no collision shape")
        moments, frame = model.principal()
        x, y, z, w = frame
        return {"settings": settings, "geoms": geoms, "mass": model.mass, "com": list(model.com),
                "moments": list(moments), "iquat": [w, x, y, z]}

    # ---- items ----------------------------------------------------------------------------

    def _activate(self, slot, srt):
        b, qa, da, geoms, _ = self.slots[slot]
        m, d = self.model, self.data
        self.generation[slot] = self.generation.get(slot, 0) + 1
        d.qpos[qa:qa + 3] = srt["t"]
        d.qpos[qa + 3:qa + 7] = wxyz(srt_matrix(srt)[:3, :3])
        d.qvel[da:da + 6] = 0
        m.geom_contype[geoms] = ITEM
        m.geom_conaffinity[geoms] = GROUND | KINEMATIC | ITEM
        m.body_contype[b], m.body_conaffinity[b] = ITEM, GROUND | KINEMATIC | ITEM  # the broad phase's
        m.body_gravcomp[b] = 0.0
        self._switch_magnet(b, True)

    def _park_slot(self, slot):
        b, qa, da, geoms, _ = self.slots[slot]
        m, d = self.model, self.data
        d.qpos[qa:qa + 3] = self._park(slot)
        d.qpos[qa + 3:qa + 7] = [1, 0, 0, 0]
        d.qvel[da:da + 6] = 0
        m.geom_contype[geoms] = 0
        m.geom_conaffinity[geoms] = 0
        m.body_contype[b] = m.body_conaffinity[b] = 0
        m.body_gravcomp[b] = 1.0
        self._switch_magnet(b, False)

    def _switch_magnet(self, body, on):
        """The item's magnet (its body's site), on or off (magnets.cc)."""
        m = self.model
        m.site_user[m.site_bodyid == body] = float(on)

    def add_items(self, kind, poses):
        """Drop items of `kind` at `poses` (srt each), at rest."""
        if len(poses) > len(self.free[kind]):
            raise ValueError(f"items.{kind}: {len(poses)} more would go over max {self.kinds[kind]['settings']['max']}")
        for srt in poses:
            slot = self.free[kind].pop(0)
            self._activate(slot, srt)
            self.live[kind].append(slot)

    def clear_items(self, kind=None):
        """Take the items out: those of `kind`, or all."""
        for k in [kind] if kind is not None else list(self.live):
            for slot in self.live[k]:
                self._park_slot(slot)
            self.free[k] = sorted(self.free[k] + self.live[k])
            self.live[k] = []

    def item_poses(self):
        """{kind: [srt]} of the items in play, in the order they came."""
        d = self.data
        return {kind: [pose_of(d.qpos[self.slots[s][1]:self.slots[s][1] + 3], d.qpos[self.slots[s][1] + 3:self.slots[s][1] + 7])
                       for s in live] for kind, live in self.live.items()}

    # ---- for the trace (item_trace.py) ---------------------------------------------------------

    def item_states(self):
        """The items in play: (keys, slots, kinds, position (n, 3), rotation [x, y, z, w]
        (n, 4), velocity (n, 3), angular velocity (n, 3)), all in world coordinates. A key
        stays with its item for as long as it is in play, and is never used again."""
        d = self.data
        slots = np.array([s for live in self.live.values() for s in live], dtype=np.int64)
        kinds = [k for k, live in self.live.items() for _ in live]
        if not len(slots):
            return [], slots, kinds, *(np.zeros((0, n)) for n in (3, 4, 3, 3))
        qa = np.array([self.slots[s][1] for s in slots])
        da = np.array([self.slots[s][2] for s in slots])
        q = d.qpos[qa[:, None] + np.array([4, 5, 6, 3])]
        w = d.qvel[da[:, None] + np.arange(3, 6)]        # a free joint's is in its body's frame
        u = q[:, :3]
        c = 2 * np.cross(u, w)
        w = w + q[:, 3:] * c + np.cross(u, c)
        return ([(int(s), self.generation[int(s)]) for s in slots], slots, kinds,
                d.qpos[qa[:, None] + np.arange(3)], q, d.qvel[da[:, None] + np.arange(3)], w)

    def item_contacts(self):
        """The contacts of the last step that push an item, once for each item in them:
        (slot, other geom, other slot (-1: a part), point (n, 3), force on the item (n, 3) N,
        its torque about the item's centre of mass (n, 3) N m), world coordinates. The forces
        are the solver's own; with several substeps, the last one's."""
        m, d = self.model, self.data
        c = d.contact
        at = np.asarray(c.efc_address)
        on = np.flatnonzero(at >= 0)
        geoms = np.asarray(c.geom)[on]
        slots = self.slot_of_geom[geoms]
        keep = (slots >= 0).any(axis=1)
        on, geoms, slots = on[keep], geoms[keep], slots[keep]
        if not len(on):
            return (np.zeros(0, dtype=np.int64),) * 3 + (np.zeros((0, 3)),) * 3
        at, dim, mu = at[on], np.asarray(c.dim)[on], np.asarray(c.friction)[on]
        f = np.zeros((len(on), 3))        # along the contact's normal and its two tangents
        e = d.efc_force
        slide = np.flatnonzero(dim >= 3)  # (condim 1 has the normal only)
        if m.opt.cone == mj.mjtCone.mjCONE_ELLIPTIC:
            f[:, 0] = e[at]
            f[slide, 1], f[slide, 2] = e[at[slide] + 1], e[at[slide] + 2]
        else:                             # each pyramid edge: normal +- mu tangent
            for r in range(2 * (int(dim.max()) - 1) or 1):
                has = np.flatnonzero(r < np.where(dim > 1, 2 * (dim - 1), 1))
                f[has, 0] += e[at[has] + r]
            for t in (0, 1):
                f[slide, 1 + t] = mu[slide, t] * (e[at[slide] + 2 * t] - e[at[slide] + 2 * t + 1])
        force = np.einsum("ni,nij->nj", f, np.asarray(c.frame)[on].reshape(-1, 3, 3))  # on the second geom
        point = np.asarray(c.pos)[on]
        rows = [(slots[:, a], geoms[:, 1 - a], slots[:, 1 - a], point, sign * force)
                for a, sign in ((0, -1.0), (1, 1.0))]
        slot, geom, other, point, force = (np.concatenate(v) for v in zip(*rows))
        k = slot >= 0
        slot, geom, other, point, force = slot[k], geom[k], other[k], point[k], force[k]
        body = np.array([s[0] for s in self.slots])[slot]
        return slot, geom, other, point, force, np.cross(point - d.xipos[body], force)

    # ---- for the sensors (sensors.py) ------------------------------------------------------------

    def watch_contacts(self, oids):
        """Have each step() leave in `contact_forces` how hard the items push these parts:
        {(object id, kind): N}, the hardest push of one item of the kind in any substep."""
        self.watched = set(oids)
        self._watched_geoms()

    def _watched_geoms(self):
        self.watched_geoms = np.zeros(self.model.ngeom, dtype=bool)
        self.watched_geoms[[g for g, info in self.geom_info.items() if info["object"] in self.watched]] = True

    def _note_contacts(self):
        if not self.watched_geoms[self.data.contact.geom].any():
            return
        slot, geom, _, _, force, _ = self.item_contacts()
        pushes = {}  # (object id, slot) -> the sum over its contact points
        for s, g, f in zip(slot, geom, force):
            info = self.geom_info.get(int(g))
            if info is not None and info["object"] in self.watched:
                key = (info["object"], int(s))
                pushes[key] = pushes.get(key, 0.0) + f
        for (oid, s), f in pushes.items():
            key = (oid, self.slots[s][4])
            self.contact_forces[key] = max(self.contact_forces.get(key, 0.0), float(np.linalg.norm(f)))

    def items_within(self, oid, kinds, distance):
        """Whether the surface of an item of `kinds` is within `distance` (m) of the part's
        collision shapes."""
        own = [g for g, info in self.geom_info.items() if info["object"] == oid]
        return any(mj.mj_geomDistance(self.model, self.data, g, int(h), distance, None) < distance
                   for kind in kinds for s in self.live[kind] for h in self.slots[s][3] for g in own)

    def item_applied_torque(self, slots):
        """The torque (n, 3) N m of the magnets on the items in `slots`, about their centres of mass, at the
        last step (with several substeps, the last one's): the passive force on an item is the magnets' alone."""
        d = self.data
        out = np.zeros((len(slots), 3))
        if self.magnets is None:
            return out
        for n, s in enumerate(slots):
            b, _, da = self.slots[s][:3]
            force, turn = d.qfrc_passive[da:da + 3], d.qfrc_passive[da + 3:da + 6]
            # a free joint's: about the body's origin, in the body's frame
            out[n] = d.xmat[b].reshape(3, 3) @ turn - np.cross(d.xipos[b] - d.xpos[b], force)
        return out

    def object_pose(self, oid):
        """(rotation matrix, position) of a part now."""
        if oid in self.bodies:
            m = self.current[oid]
        elif self.parts[oid]["body"] == "fixed":
            m = srt_matrix(self.static_poses[oid])
        else:
            m = self._free_pose(oid)
        return m[:3, :3], m[:3, 3]

    # ---- the dynamic parts ---------------------------------------------------------------------

    def _free_pose(self, oid):
        """4x4 of a dynamic part, of a part one carries, or of a jointed part, now."""
        if oid in self.jointed:
            j = self.jointed[oid]
            on = (srt_matrix(self.static_poses[j["on"]]) if self.parts[j["on"]]["body"] == "fixed"
                  else self._free_pose(j["on"]))
            return on @ self.mounts[oid] @ np.array(
                axis_motion(j["axis"], j["type"], self.joint_value(oid)))
        carrier = self.parts[oid].get("carrier")
        if carrier:
            return self._free_pose(carrier) @ self.on_carrier[oid]
        _, qa, _ = self.free_bodies[oid]
        w, x, y, z = self.data.qpos[qa + 3:qa + 7]
        return srt_matrix({"s": [1, 1, 1], "r": [x, y, z, w], "t": self.data.qpos[qa:qa + 3]})

    def motion(self, oid):
        """How a part, of any type, moved over the last step: (rotation matrix, position, velocity of its origin
        in the world, angular velocity in its own frame)."""
        d = self.data
        if oid in self.free_bodies:
            _, _, da = self.free_bodies[oid]
            m = self._free_pose(oid)
            return m[:3, :3], m[:3, 3], d.qvel[da:da + 3].copy(), d.qvel[da + 3:da + 6].copy()
        rot, pos = self.object_pose(oid)
        if oid in self.bodies:
            v, w = rates(self.before[oid], self.current[oid], self.dt)
        elif oid in self.jointed or oid in self.at_rest:
            on = self.jointed[oid]["on"] if oid in self.jointed else self.parts[oid]["carrier"]
            base, at, v, w = self.motion(on)
            w = base @ w
            v = v + np.cross(w, pos - at)
            if oid in self.jointed:
                turn = rot @ np.array(self.jointed[oid]["axis"]) * d.qvel[self.joint_at[oid][1]]
                if self.jointed[oid]["type"] == "prismatic":
                    v = v + turn
                else:
                    w = w + turn
            else:
                dv, dw = rates(self.on_carrier_before[oid], self.on_carrier[oid], self.dt)
                v, w = v + base @ dv, w + base @ dw
        else:
            v, w = np.zeros(3), np.zeros(3)
        return rot, pos, v, rot.T @ w

    def _own(self, oid, geom):
        """Whether a geom is of the part `oid`, or of the assembly that moves with it."""
        m = self.model
        if self.parts[oid]["body"] == "fixed":
            return self.piece_info.get(m.geom(geom).name, {}).get("object") == oid
        body = m.body(self.parts[oid]["carrier"] if oid in self.at_rest else oid).id
        return m.body_rootid[m.geom_bodyid[geom]] == m.body_rootid[body]

    def ray(self, oid, point, direction, length):
        """How far (m) from `point` the first thing is that is not the part `oid` or of its assembly, along the
        unit vector `direction` (world), or None when there is nothing within `length`."""
        hit = np.zeros(1, dtype=np.int32)
        point, direction, gone = np.asarray(point), np.asarray(direction), 0.0
        while True:
            d = mj.mj_ray(self.model, self.data, point + gone * direction, direction, None, True, -1, hit)
            if d < 0 or gone + d > length:
                return None
            gone += float(d)
            if not self._own(oid, hit[0]):
                return gone
            gone += 1e-6

    def drive_motors(self, torques):
        """What the motors do from the next step on: {loose part: N m about its joint at standstill}."""
        self.torques = torques

    def joint_value(self, oid):
        """Where a jointed part's joint is now."""
        return float(self.data.qpos[self.joint_at[oid][0]])

    def reset_free(self):
        """Put the dynamic and the jointed parts back where they started, at rest."""
        for oid, (_, qa, da) in self.free_bodies.items():
            m = srt_matrix(self.initial[oid])
            self.data.qpos[qa:qa + 3] = m[:3, 3]
            self.data.qpos[qa + 3:qa + 7] = wxyz(m[:3, :3])
            self.data.qvel[da:da + 6] = 0
        for oid, (qa, da, _) in self.joint_at.items():
            self.data.qpos[qa] = self.held_at.get(oid, 0.0)
            self.data.qvel[da] = 0

    def _propel(self, oid, place, speed):
        """(force, torque) in the world of the propeller `oid`, placed at `place` (4x4), at its joint's `speed`
        (rad/s): the thrust along the axis, and the drag against the turning."""
        p = self.propellers[oid]
        part = (speed / p["speed"]) ** 2
        axis = place[:3, :3] @ p["axis"]
        return (math.copysign(p["thrust"] * part, speed / p["speed"]) * axis,
                -math.copysign(p["torque"] * part, speed) * axis)

    def _push_free(self):
        """The forces on the dynamic parts for the next step, and what the air takes of their speed."""
        d = self.data
        for oid, (_, da, eq) in self.joint_at.items():
            if eq >= 0:
                self.model.eq_data[eq, 0] = self.held_at[oid]
            else:
                d.qfrc_applied[da] = self.torques.get(oid, 0.0)
            if oid in self.propellers:
                b = self.model.body(oid).id
                d.xfrc_applied[b, :3], d.xfrc_applied[b, 3:] = self._propel(oid, self._free_pose(oid), d.qvel[da])
        for oid, (b, qa, da) in self.free_bodies.items():
            s, m = self.parts[oid], self._free_pose(oid)
            rot, com = m[:3, :3], m[:3, :3] @ np.array(self.dynamic[oid]["com"])  # from the part's origin
            force, torque = np.zeros(3), np.zeros(3)
            for part in self.propellers:
                if part not in self.at_rest or self.parts[part]["carrier"] != oid:
                    continue
                place = m @ self.on_carrier[part]
                f, twist = self._propel(part, place, self.speeds.get(part, 0.0))
                force += f
                torque += np.cross(place[:3, 3] - m[:3, 3] - com, f) + twist
            d.xfrc_applied[b, :3], d.xfrc_applied[b, 3:] = force, torque
            if s["linear_damping"] or s["angular_damping"]:
                # of the centre of mass: qvel has the velocity of the part's origin
                w = rot @ d.qvel[da + 3:da + 6]
                v = (d.qvel[da:da + 3] + np.cross(w, com)) / (1 + self.dt * s["linear_damping"])
                w = w / (1 + self.dt * s["angular_damping"])
                d.qvel[da:da + 3], d.qvel[da + 3:da + 6] = v - np.cross(w, com), rot.T @ w

    # ---- items, again ---------------------------------------------------------------------

    def remove_fallen_items(self):
        """Take out the items below their kind's `remove_below`: {kind: how many}."""
        out = {}
        for kind, live in self.live.items():
            z = self.kinds[kind]["settings"]["remove_below"]
            if z is None or not live:
                continue
            fallen = [s for s in live if self.data.qpos[self.slots[s][1] + 2] < z]
            if fallen:
                for s in fallen:
                    self._park_slot(s)
                self.live[kind] = [s for s in live if s not in fallen]
                self.free[kind] = sorted(self.free[kind] + fallen)
                self.items_removed[kind] += len(fallen)
                out[kind] = len(fallen)
        return out

    # ---- moving surfaces (belts) ----------------------------------------------------------

    def set_surfaces(self, surfaces):
        """The belts: {object id: {joint, axis (its world direction), radius}}, ground parts."""
        for oid in surfaces:
            if self.parts[oid]["body"] != "fixed" or not self.piece_vertices.get(oid):
                raise ValueError(f"part {oid}: a surface needs a ground part with mesh collision shapes")
            shapes = next(o for o in self.scene["objects"] if o["id"] == oid)["collisions"]
            if any("mesh" not in sh["geometry"] for sh in shapes):
                raise ValueError(f"part {oid}: a surface takes mesh collision shapes only")
        self.surfaces = surfaces
        self._surface_motions()

    def _surface_motions(self):
        """Each belt piece's rigid motion per m/s of belt speed, in its geom's frame."""
        m, d = self.model, self.data
        m.flg_surfacevel = 1
        self.surface_geoms = {}
        for oid, sf in self.surfaces.items():
            axis = np.asarray(sf["axis"], dtype=float)
            axis /= np.linalg.norm(axis)
            e1 = np.cross(axis, [1.0, 0.0, 0.0] if abs(axis[0]) < 0.9 else [0.0, 1.0, 0.0])
            e1 /= np.linalg.norm(e1)
            basis = np.array([e1, np.cross(axis, e1)])     # (e1, e2, axis) right-handed
            pieces = self.piece_vertices[oid]
            loop = hull_2d(np.vstack([v for _, v in pieces]) @ basis.T)   # counterclockwise about axis
            # the loop's run at points spread evenly along it, each to the piece it lies on
            points, tangents = loop_samples(loop, SURFACE_SAMPLE)
            outlines = [hull_2d(v @ basis.T) for _, v in pieces]
            owner = np.argmin(np.array([polygon_distance(o, points) for o in outlines]), axis=0)
            depth = float(np.mean([v @ axis for _, v in pieces][0]))
            ids, motions = [], []
            for n, (name, v) in enumerate(pieces):
                g = m.geom(name).id
                q, tangent = points[owner == n], tangents[owner == n]
                if len(q) == 0:  # off the loop's outline (inside it): goes with the nearest of it
                    near = np.argmin(np.linalg.norm(points[:, None] - (v @ basis.T)[None], axis=2).min(axis=1))
                    q, tangent = points[near:near + 1], tangents[near:near + 1]
                c = q.mean(axis=0)
                r = q - c
                # u_i = V + w * axis x (p_i - c): in the plane (x, y) -> V + w (-y, x)
                a = np.zeros((2 * len(q), 3))
                a[0::2, 0] = 1.0
                a[1::2, 1] = 1.0
                if len(q) > 2:
                    a[0::2, 2] = -r[:, 1]
                    a[1::2, 2] = r[:, 0]
                (vx, vy, w), *_ = np.linalg.lstsq(a, tangent.ravel(), rcond=None)
                centre = c[0] * basis[0] + c[1] * basis[1] + depth * axis
                linear = vx * basis[0] + vy * basis[1]
                turn = w * axis
                # MuJoCo moves the surface as a body at the geom's position: shift the turn there
                at_geom = linear + np.cross(turn, d.geom_xpos[g] - centre)
                rot = d.geom_xmat[g].reshape(3, 3)
                ids.append(g)
                motions.append(np.concatenate([rot.T @ at_geom, rot.T @ turn]))
            self.surface_geoms[oid] = (np.array(ids), np.array(motions))
        self.drive_surfaces({})

    def drive_surfaces(self, rates):
        """The belts' speeds at the next step, from their joints' rates {joint: rad/s}."""
        for oid, (ids, motions) in self.surface_geoms.items():
            sf = self.surfaces[oid]
            self.model.geom_surfacevel[ids] = motions * (rates.get(sf["joint"], 0.0) * sf["radius"])

    # ---- motion ---------------------------------------------------------------------------

    def drive(self, poses, values=None, speeds=None):
        """Where the moving parts go at the next step: {object id: srt}, and the held jointed parts:
        `values` {object id: its joint's value}. `speeds`: {a carried propeller: its joint's speed (rad/s)}."""
        self.speeds = speeds or {}
        self.on_carrier_before = dict(self.on_carrier)
        for oid in self.held_at:
            self.held_at[oid] = values[oid]
        for oid, srt in poses.items():
            if oid in self.bodies:
                self.next[oid] = srt_matrix(srt)
            elif oid in self.at_rest:
                self.on_carrier[oid] = (inverse_rigid(srt_matrix(self.initial[self.parts[oid]["carrier"]]))
                                        @ srt_matrix(srt))

    def set_magnets(self, magnets):
        """The magnets (magnets.Magnets): in the model from the next set_item_models on (only
        items feel them)."""
        self.magnets = magnets

    def _turn_carried_magnets(self):
        """The magnets of the parts that a dynamic part carries: no bodies of their own, so their sites are put
        where the parts are now."""
        m = self.model
        for s in self.magnets.sources if self.magnets else ():
            if s["object"] in self.at_rest:
                at, site = self.on_carrier[s["object"]] @ s["frame"], m.site(s["site"]).id
                m.site_pos[site], m.site_quat[site] = at[:3, 3], wxyz(at[:3, :3])
                m.site_sameframe[site] = mj.mjtSameFrame.mjSAMEFRAME_NONE

    def set_substeps(self, n):
        """Split each step() into `n` MuJoCo steps from the next one on (1 at the
        start). step() still covers `dt`."""
        self.substeps = n
        self.model.opt.timestep = self.spec.option.timestep = self.dt / n   # the spec: for mjcf()

    def step(self):
        m, d, dt = self.model, self.data, self.dt
        # the moving parts: from where they are, at the velocity that takes them where they go
        for oid, (b, qa, da) in self.bodies.items():
            cur, nxt = self.current[oid], self.next[oid]
            d.qpos[qa:qa + 3] = cur[:3, 3]
            d.qpos[qa + 3:qa + 7] = wxyz(cur[:3, :3])
            d.qvel[da:da + 3] = (nxt[:3, 3] - cur[:3, 3]) / dt
            turn = np.asarray(rotation_vector(quaternion(nxt[:3, :3] @ cur[:3, :3].T))) / dt
            d.qvel[da + 3:da + 6] = cur[:3, :3].T @ turn   # a free joint's angular velocity is in its body frame
        self._push_free()
        self._turn_carried_magnets()
        live = False
        for kind, slots in self.live.items():
            if not slots:
                continue
            live = True
            s = self.kinds[kind]["settings"]
            idx = np.array([self.slots[k][2] for k in slots])
            lin = idx[:, None] + np.arange(3)
            d.qvel[lin] *= 1 / (1 + dt * s["linear_damping"])
            d.qvel[lin + 3] *= 1 / (1 + dt * s["angular_damping"])
        self.contact_forces = {}
        for _ in range(self.substeps):
            mj.mj_step(m, d)
            if live and self.watched:
                self._note_contacts()
        self.before, self.current = self.current, dict(self.next)

    def poses(self):
        d = self.data
        out = {oid: pose_of(d.qpos[qa:qa + 3], d.qpos[qa + 3:qa + 7])
               for oid, (_, qa, _) in (*self.bodies.items(), *self.free_bodies.items())}
        for oid in (*self.at_rest, *self.jointed):
            m = self._free_pose(oid)
            out[oid] = pose_of(m[:3, 3], wxyz(m[:3, :3]))
        return out

    def mjcf(self, name="machine", magnets=True):
        """The model as MJCF (XML), for MuJoCo's own tools (python -m mujoco.viewer): the
        collision shapes as the simulation has them (convex pieces, the vertices in the file),
        the items in play with their contacts and the belts at their speed now, and a keyframe
        "now" (load it in the viewer) with where everything is. Not in it: the drive of the
        moving parts (they rest where they are, their weight held up). A MuJoCo without the plugin of
        the magnets (magnets.py) cannot load a model that has it: `magnets` False leaves their force out."""
        m, d = self.model, self.data
        spec = self.spec.copy()
        spec.modelname = name
        force = ("" if not self.magnets else f" The magnets need the MuJoCo plugin {PLUGIN}." if magnets
                 else " The magnets have no force.")
        spec.comment = ("ZenSim sim_backend (physics_mujoco.py mjcf): collision shapes only. The moving parts "
                        f"are free bodies with their weight held up and no drive.{force} Load the "
                        "keyframe 'now' for where everything was when this was written.")
        if self.magnets and magnets:
            self.magnets.add_plugin(spec, self.threads)  # the copy names the plugin, but has no settings of it
        for b, _, _, geoms, _ in self.slots:  # contacts and weight as the items have them now (_activate)
            body = spec.body(m.body(b).name)
            body.gravcomp = float(m.body_gravcomp[b])
            for g, geom in zip(geoms, body.geoms):
                geom.contype, geom.conaffinity = int(m.geom_contype[g]), int(m.geom_conaffinity[g])
            for site in body.sites:  # its magnet, on or off
                site.userdata = m.site_user[m.site(site.name).id].tolist()
        for ids, _ in self.surface_geoms.values():
            for g in ids:
                spec.geom(m.geom(g).name).surfacevel = m.geom_surfacevel[g].tolist()
        items = {m.body(b).name for b, *_ in self.slots}
        for geom in spec.geoms:  # colours: the ground grey, the moving parts blue, the items ivory
            body = geom.parent.name
            geom.rgba = (ITEM_RGBA if body in items
                         else PART_RGBA if body in self.bodies or body in self.free_bodies or body in self.jointed
                         else GROUND_RGBA)
        qvel = d.qvel.copy()
        for _, _, da in self.bodies.values():  # no drive in the file: the parts stay where they are
            qvel[da:da + 6] = 0
        spec.add_key(name="now", time=float(d.time), qpos=d.qpos.tolist(), qvel=qvel.tolist())
        text = spec.to_xml()
        if self.magnets and not magnets:   # the plugin's name alone stops a MuJoCo that does not have it
            text = re.sub(r"\s*<extension>.*?</extension>", "", text, count=1, flags=re.DOTALL)
        return text

    def describe(self):
        m = self.model
        items = "".join(f", {t['settings']['max']} {k} ({len(t['geoms'])} geoms each)" for k, t in self.kinds.items())
        dec = (f", {self.decomposed[0]} concave pieces -> {self.decomposed[1]} convex (CoACD, "
               f"{self.decompose_seconds:.1f} s)" if self.decomposed[0] else "")
        belts = f", {len(self.surfaces)} belts" if self.surfaces else ""
        free = "".join(f", {self.parts[o]['type']} {o} ({t['mass']:.3f} kg)" for o, t in self.dynamic.items())
        return (f"MuJoCo {mj.__version__}: {len(self.bodies)} moving bodies{free}, {self.pieces} convex collision "
                f"shapes{dec}{items}{belts}, {self.threads} threads, built in {self.build_seconds:.1f} s")


def rounded_box(centre, half, radius, steps=3):
    """Points whose hull is the box centre +- half with its edges and corners rounded by
    `radius` (each corner's sphere sampled at `steps` x `steps` points of its octant)."""
    inner = half - radius
    out = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                corner = centre + inner * [sx, sy, sz]
                for i in range(steps + 1):
                    a = math.pi / 2 * i / steps
                    for j in range(steps + 1):
                        b = math.pi / 2 * j / steps
                        n = np.array([math.cos(a) * math.cos(b), math.sin(a) * math.cos(b), math.sin(b)])
                        out.append(corner + radius * n * [sx, sy, sz])
    return np.unique(np.round(np.array(out), 9), axis=0)


def loop_samples(loop, spacing):
    """Points every `spacing` along a closed polygon, with its unit direction there."""
    a, b = loop, np.roll(loop, -1, axis=0)
    points, tangents = [], []
    for p, q in zip(a, b):
        length = float(np.linalg.norm(q - p))
        if length == 0.0:
            continue
        k = max(1, int(round(length / spacing)))
        t = (np.arange(k) + 0.5) / k
        points.append(p + t[:, None] * (q - p))
        tangents.append(np.repeat(((q - p) / length)[None], k, axis=0))
    return np.vstack(points), np.vstack(tangents)


def polygon_distance(polygon, points):
    """Distance of each point from a convex counterclockwise polygon (0 inside)."""
    a, b = polygon, np.roll(polygon, -1, axis=0)
    edge = b - a
    rel = points[:, None, :] - a[None]
    inside = np.all(edge[None, :, 0] * rel[..., 1] - edge[None, :, 1] * rel[..., 0] >= -1e-12, axis=1)
    length2 = np.maximum(np.einsum("ij,ij->i", edge, edge), 1e-30)
    t = np.clip(np.einsum("nij,ij->ni", rel, edge) / length2, 0.0, 1.0)
    dist = np.linalg.norm(rel - t[..., None] * edge[None], axis=2).min(axis=1)
    return np.where(inside, 0.0, dist)
