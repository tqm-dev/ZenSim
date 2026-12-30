#!/usr/bin/env python3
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

"""Expand the moving parts of one placement of a repeated unit to its other placements, in a
URDF that SolidCraft exported (phy_model.yaml `model.expand`).

A design may place one unit several times as instance copies, with joints only in the first
placement (the template): SolidCraft exports the moving parts of the other placements as
`fixed` links, frozen where they were. This replaces the subtree of every copy with a clone of
the template's subtree: links, joints, limits, dynamics and mimics, all in the unit's own
frame, so the clone sits where the copy was and moves the same way.

    model:
      expand:
        template: unit_1         # the link whose subtree has the joints
        copies: unit_{n}         # the links of the template and its copies; {n} a number
        prefix: u{i}_            # the names of copy n's parts: i = n - the template's n

The template's parts carry the prefix of i = 0 (u0_); a clone's names have it replaced by
its own (u1_ ...), and names without it get its own in front. A clone's <mimic> of a joint
of the unit follows the clone's own joint; a mimic of a joint outside the unit keeps its name.
Units are matched by their link, not by the suffixes of the part names (SolidCraft numbers
those in another order).

Every clone is checked against the copy it replaces: the pose of each mesh, with all joints
at 0, must agree. A mismatch (a joint not at 0 when the model was exported) is an error.

Usage (a file of the expanded URDF, for other tools):
    expand_units.py phy_model.yaml [-o out.urdf] [-d out_dir]
With -d the URDF is written into that folder (made if missing), with the meshes it refers to
by relative path copied there, so that the folder stands on its own.
"""

import argparse
import copy
import math
import os
import re
import shutil
import sys
import xml.etree.ElementTree as ET

POSE_TOL = 1e-6  # metres, and the same in rotation-matrix units
EXPAND_KEYS = {"template", "copies", "prefix"}


class ExpandError(ValueError):
    pass


def settings(where, s):
    """The `expand` settings, checked: {template, copies (a regex with the number as a group),
    prefix}."""
    if not isinstance(s, dict) or set(s) != EXPAND_KEYS:
        raise ExpandError(f"{where}: give exactly {', '.join(sorted(EXPAND_KEYS))}")
    template, copies, prefix = (str(s[k]) for k in ("template", "copies", "prefix"))
    if copies.count("{n}") != 1:
        raise ExpandError(f"{where}: copies must hold {{n}} once (the number of each placement), not {copies!r}")
    if prefix.count("{i}") != 1 or prefix.replace("{i}", "") == "":
        raise ExpandError(f"{where}: prefix must hold {{i}} once with a name around it, not {prefix!r}")
    head, tail = copies.split("{n}")
    pattern = re.compile(re.escape(head) + r"(\d+)" + re.escape(tail) + "$")
    if not pattern.match(template):
        raise ExpandError(f"{where}: the template {template!r} does not match copies {copies!r}")
    return {"template": template, "copies": pattern, "prefix": prefix}


def parse_vec(text, default=(0.0, 0.0, 0.0)):
    return tuple(float(v) for v in text.split()) if text else default


def origin_matrix(elem):
    """The 4x4 transform of an element's <origin> (identity when it has none)."""
    o = elem.find("origin") if elem is not None else None
    xyz = parse_vec(o.get("xyz")) if o is not None else (0.0, 0.0, 0.0)
    r, p, y = parse_vec(o.get("rpy")) if o is not None else (0.0, 0.0, 0.0)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    # URDF rpy: R = Rz(yaw) Ry(pitch) Rx(roll)
    rot = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    return [rot[0] + [xyz[0]], rot[1] + [xyz[1]], rot[2] + [xyz[2]], [0.0, 0.0, 0.0, 1.0]]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


IDENTITY = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


class Urdf:
    def __init__(self, root):
        self.root = root
        self.links = {l.get("name"): l for l in root.findall("link")}
        self.joints = root.findall("joint")
        self.parent_joint = {j.find("child").get("link"): j for j in self.joints}
        self.child_joints = {}
        for j in self.joints:
            self.child_joints.setdefault(j.find("parent").get("link"), []).append(j)

    def subtree(self, link):
        """The joints and links below `link`, top down (not `link` itself)."""
        joints, links = [], []
        for j in self.child_joints.get(link, []):
            child = j.find("child").get("link")
            joints.append(j)
            links.append(child)
            sub_j, sub_l = self.subtree(child)
            joints += sub_j
            links += sub_l
        return joints, links

    def world(self, link):
        """The world transform of a link with every joint at 0."""
        m = IDENTITY
        while link in self.parent_joint:
            j = self.parent_joint[link]
            m = matmul(origin_matrix(j), m)
            link = j.find("parent").get("link")
        return m


def mesh_poses(urdf, links):
    """{mesh filename: [world transforms of its visuals]} for the given links."""
    poses = {}
    for name in links:
        link_m = urdf.world(name)
        for vis in urdf.links[name].findall("visual"):
            mesh = vis.find("geometry/mesh")
            if mesh is not None:
                poses.setdefault(mesh.get("filename"), []).append(matmul(link_m, origin_matrix(vis)))
    return poses


def close(a, b):
    return all(abs(a[i][j] - b[i][j]) <= POSE_TOL for i in range(3) for j in range(4))


def check_same_poses(before, after, unit):
    problems = []
    for mesh in sorted(set(before) | set(after)):
        old, new = list(before.get(mesh, [])), list(after.get(mesh, []))
        if len(old) != len(new):
            problems.append(f"{unit}: {mesh}: {len(old)} copies before, {len(new)} after")
            continue
        for m in new:
            match = next((o for o in old if close(o, m)), None)
            if match is None:
                problems.append(f"{unit}: {mesh}: the clone is not where the copy was")
                break
            old.remove(match)
    return problems


def renamer(prefix, index):
    """Names of the parts of placement `index` (the template's are 0)."""
    own, template = prefix.format(i=index), prefix.format(i=0)

    def rename(name):
        return own + (name[len(template):] if name.startswith(template) else name)

    return rename


def expand(root, s):
    """Expand the units of the URDF `root` (an <robot>, changed in place) as the checked
    settings `s` (settings()) say. Returns (problems, report): the clones that do not sit
    where their copies were (nothing is fine then), and a line per unit. Raises ExpandError
    when the model does not fit the settings."""
    urdf = Urdf(root)
    template, pattern, prefix = s["template"], s["copies"], s["prefix"]
    if template not in urdf.links:
        raise ExpandError(f"no link {template!r} (model.expand.template)")
    first = int(pattern.match(template).group(1))
    t_joints, t_links = urdf.subtree(template)
    moving = [j.get("name") for j in t_joints if j.get("type") != "fixed"]
    unit_joints = {j.get("name") for j in t_joints}
    if not moving:
        raise ExpandError(f"{template!r} has no moving joints to expand")

    copies = sorted((int(m.group(1)), name) for name in urdf.links
                    if (m := pattern.match(name)) and name != template)
    if not copies:
        raise ExpandError(f"no other links than {template!r} match model.expand.copies")

    problems, report = [], []
    for number, unit in copies:
        index = number - first
        if index <= 0:
            raise ExpandError(f"{unit}: its number is not above the template's ({first})")
        rename = renamer(prefix, index)
        old_joints, old_links = urdf.subtree(unit)
        if any(j.get("type") != "fixed" for j in old_joints):
            raise ExpandError(f"{unit!r} already has moving joints: was this model expanded already?")
        taken = set(urdf.links) - set(old_links)
        clash = [rename(n) for n in t_links if rename(n) in taken]
        if clash:
            raise ExpandError(f"names already in use for {unit!r}: {', '.join(clash)}")

        before = mesh_poses(urdf, old_links)
        for j in old_joints:
            root.remove(j)
        for name in old_links:
            root.remove(urdf.links[name])

        for name in t_links:
            link = copy.deepcopy(urdf.links[name])
            link.set("name", rename(name))
            for mat in link.iter("material"):
                if mat.get("name"):
                    mat.set("name", rename(mat.get("name")))
            root.append(link)
        for j in t_joints:
            joint = copy.deepcopy(j)
            joint.set("name", rename(j.get("name")))
            parent = j.find("parent").get("link")
            joint.find("parent").set("link", unit if parent == template else rename(parent))
            joint.find("child").set("link", rename(j.find("child").get("link")))
            mimic = joint.find("mimic")
            if mimic is not None and mimic.get("joint") in unit_joints:
                # a joint of the unit follows the clone's own; one outside the unit keeps its name
                mimic.set("joint", rename(mimic.get("joint")))
            root.append(joint)

        urdf = Urdf(root)
        problems += check_same_poses(before, mesh_poses(urdf, [rename(n) for n in t_links]), unit)
        report.append(f"{unit}: {len(old_links)} fixed links -> {', '.join(rename(n) for n in moving)}")
    return problems, report


def copy_meshes(root, src_dir, out_dir):
    """Copy the meshes `root` names by relative path from src_dir to out_dir."""
    names = {m.get("filename") for m in root.iter("mesh")}
    copied = 0
    for name in sorted(n for n in names if n and "://" not in n and not os.path.isabs(n)):
        src, dst = os.path.join(src_dir, name), os.path.join(out_dir, name)
        if not os.path.isfile(src):
            sys.exit(f"error: mesh not found: {src}")
        os.makedirs(os.path.dirname(dst) or out_dir, exist_ok=True)
        shutil.copy2(src, dst)
        copied += 1
    return copied


def main():
    from physics_config import ConfigError, model_settings, read_yaml

    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("phy_model", help="the machine's phy_model.yaml (its model section)")
    ap.add_argument("-o", "--output", help="where to write (default: the URDF's name in the current folder)")
    ap.add_argument("-d", "--out-dir", help="folder to write into, with the meshes copied")
    args = ap.parse_args()

    try:
        m = model_settings(args.phy_model, read_yaml(args.phy_model))
    except ConfigError as e:
        sys.exit(f"error: {e}")
    if m["expand"] is None:
        sys.exit(f"error: {args.phy_model}: no model.expand: nothing to expand")
    tree = ET.parse(m["urdf"])
    try:
        problems, report = expand(tree.getroot(), m["expand"])
    except ExpandError as e:
        sys.exit(f"error: {e}")
    if problems:
        print("error: the expanded units would not match the export; nothing written:", file=sys.stderr)
        for p in problems:
            print("  " + p, file=sys.stderr)
        print("Export with every joint at 0.", file=sys.stderr)
        return 1
    ET.indent(tree, space="  ")
    out = args.output or m["urdf"].name
    copied = 0
    if args.out_dir:
        out = os.path.join(args.out_dir, os.path.basename(out))
        if os.path.abspath(args.out_dir) != str(m["urdf"].parent):
            os.makedirs(args.out_dir, exist_ok=True)
            copied = copy_meshes(tree.getroot(), m["urdf"].parent, args.out_dir)
    if os.path.abspath(out) == str(m["urdf"]):
        sys.exit("error: that would overwrite the exported URDF")
    tree.write(out, encoding="unicode", xml_declaration=True)
    for line in report:
        print(line)
    if copied:
        print(f"copied {copied} meshes to {args.out_dir}")
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
