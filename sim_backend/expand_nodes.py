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

"""The nodes of a machine, each Zephyr node with a copy of the same part of the machine (a node, below: that part),
made in memory from the only one that is complete in a URDF that SolidCraft exported (phy_model.yaml `model.nodes`).

A design may have the node once. Then `places` says where each stands: the template's subtree is cloned
for each place after the first, moved by the place.

    model:
      nodes:
        template: drone          # the link of the node: it and all it carries
        places:                  # m, from where the design has it: one line for each node
          - [0, 0, 0]
          - [0, 1, 0]
        prefix: u{i}_            # the names of its parts, {i} the number of the node, from 0

Or a design may place one node several times as instance copies, with joints only in the first
placement (the template): SolidCraft exports the moving parts of the other placements as
`fixed` links, frozen where they were. This replaces the subtree of every copy with a clone of
the template's subtree: links, joints, limits, dynamics and mimics, all in the node's own
frame, so the clone sits where the copy was and moves the same way.

    model:
      nodes:
        template: node_1         # the link whose subtree has the joints
        copies: node_{n}         # the links of the template and its copies; {n} a number
        prefix: u{i}_            # the names of copy n's parts: i = n - the template's n

A clone's names have the template's prefix (that of i = 0, u0_) replaced by
its own (u1_ ...), and names without it get its own in front. A clone's <mimic> of a joint
of the node follows the clone's own joint; a mimic of a joint outside the node keeps its name.
Nodes are matched by their link, not by the suffixes of the part names (SolidCraft numbers
those in another order).

Every clone is checked against the copy it replaces: the pose of each mesh, with all joints
at 0, must agree. A mismatch (a joint not at 0 when the model was exported) is an error.

The settings of the machine (phy_model.yaml, io_model.yaml) are written with the names of the first node's parts, and
hold for each: a part of another node has those of its template, and is on the same devices as it, of its own Zephyr
node (that of place or copy i, from 0, is node i).
Nodes says which part is whose.

Usage (a file of the expanded URDF, for other tools):
    expand_nodes.py phy_model.yaml [-o out.urdf] [-d out_dir]
With -d the URDF is written into that folder (made if missing), with the meshes it refers to
by relative path copied there, so that the folder stands on its own.
"""

import argparse
import copy
import fnmatch
import math
import os
import re
import shutil
import sys
import xml.etree.ElementTree as ET

POSE_TOL = 1e-6  # metres, and the same in rotation-matrix units
NODE_KEYS = ({"template", "copies", "prefix"}, {"template", "places", "prefix"})


class ExpandError(ValueError):
    pass


def settings(where, s):
    """The `nodes` settings, checked: {template, prefix, copies (a regex with the number as a group) or
    places}."""
    if isinstance(s, dict) and "device_id_offset" in s:
        raise ExpandError(f"{where}: device_id_offset is gone: each node has addresses of its own")
    if not isinstance(s, dict) or set(s) not in NODE_KEYS:
        raise ExpandError(f"{where}: give template, prefix and either places (where each node stands) or copies "
                          "(the names of the links, for a design that has all the nodes)")
    template, prefix = str(s["template"]), str(s["prefix"])
    if prefix.count("{i}") != 1 or prefix.replace("{i}", "") == "":
        raise ExpandError(f"{where}: prefix must hold {{i}} once with a name around it, not {prefix!r}")
    if "places" in s:
        places = s["places"]
        if not isinstance(places, list) or not places or not all(
                isinstance(p, list) and len(p) == 3
                and all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in p)
                for p in places):
            raise ExpandError(f"{where}: places must be a list of [x, y, z] (m), one for each node, not {places!r}")
        return {"template": template, "prefix": prefix, "places": places}
    copies = str(s["copies"])
    if copies.count("{n}") != 1:
        raise ExpandError(f"{where}: copies must hold {{n}} once (the number of each placement), not {copies!r}")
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


def check_same_poses(before, after, node):
    problems = []
    for mesh in sorted(set(before) | set(after)):
        old, new = list(before.get(mesh, [])), list(after.get(mesh, []))
        if len(old) != len(new):
            problems.append(f"{node}: {mesh}: {len(old)} copies before, {len(new)} after")
            continue
        for m in new:
            match = next((o for o in old if close(o, m)), None)
            if match is None:
                problems.append(f"{node}: {mesh}: the clone is not where the copy was")
                break
            old.remove(match)
    return problems


def renamer(prefix, index):
    """Names of the parts of placement `index` (the template's are 0)."""
    own, template = prefix.format(i=index), prefix.format(i=0)

    def rename(name):
        return own + (name[len(template):] if name.startswith(template) else name)

    return rename


def cloned_link(link, rename):
    link = copy.deepcopy(link)
    link.set("name", rename(link.get("name")))
    for mat in link.iter("material"):
        if mat.get("name"):
            mat.set("name", rename(mat.get("name")))
    return link


def cloned_joint(joint, rename, node_joints, parent):
    """`parent`: the clone's. A mimic of one of `node_joints` follows the clone's own; one outside the node
    keeps its name."""
    joint = copy.deepcopy(joint)
    joint.set("name", rename(joint.get("name")))
    joint.find("parent").set("link", parent)
    joint.find("child").set("link", rename(joint.find("child").get("link")))
    mimic = joint.find("mimic")
    if mimic is not None and mimic.get("joint") in node_joints:
        mimic.set("joint", rename(mimic.get("joint")))
    return joint


def move_joint(joint, offset, parent):
    """Move what `joint` holds by `offset` (world, m); `parent`: the world transform of its parent link."""
    if not any(offset):
        return
    origin = joint.find("origin")
    if origin is None:
        origin = ET.SubElement(joint, "origin")
    xyz = parse_vec(origin.get("xyz"))
    # the parent's rotation, transposed: the offset in its frame
    local = [sum(parent[k][i] * offset[k] for k in range(3)) for i in range(3)]
    origin.set("xyz", " ".join(repr(a + b) for a, b in zip(xyz, local)))


def place(root, s):
    """Put a node at each of the `places` of the checked settings `s`, in the URDF `root` (in place). Returns
    (members, report): {name of a node's link or joint: (node, its name in the template)}, and a line per node."""
    urdf = Urdf(root)
    template, places = s["template"], s["places"]
    if template not in urdf.links:
        raise ExpandError(f"no link {template!r} (model.nodes.template)")
    held = urdf.parent_joint.get(template)
    if held is None:
        raise ExpandError(f"{template!r} is the root of the URDF: a node must be on the ground link")
    parent = held.find("parent").get("link")
    above = parent
    while above in urdf.parent_joint:
        if urdf.parent_joint[above].get("type") != "fixed":
            raise ExpandError(f"{template!r} is on {above!r}, which moves: a node must be on the ground")
        above = urdf.parent_joint[above].find("parent").get("link")
    joints, links = urdf.subtree(template)
    joints, links = [held, *joints], [template, *links]
    names = {j.get("name") for j in joints}
    base, taken = urdf.world(parent), set(urdf.links) | {j.get("name") for j in urdf.joints}

    members = {n: (0, n) for n in (*links, *names)}
    clones, report = [], [f"{template}: {len(places)} nodes" + "".join(f", {p}" for p in places)]
    for i in range(1, len(places)):
        rename = renamer(s["prefix"], i)
        if clash := sorted(rename(n) for n in (*links, *names) if rename(n) in taken):
            raise ExpandError(f"names already in use for node {i + 1}: {', '.join(clash)}")
        members.update({rename(n): (i, n) for n in (*links, *names)})
        clones += [cloned_link(urdf.links[n], rename) for n in links]
        for j in joints:
            on = j.find("parent").get("link")
            clones.append(cloned_joint(j, rename, names, parent if j is held else rename(on)))
            if j is held:
                move_joint(clones[-1], places[i], base)
    move_joint(held, places[0], base)
    root.extend(clones)
    return members, report


def expand(root, s):
    """Expand the nodes of the URDF `root` (an <robot>, changed in place) as the checked
    settings `s` (settings(), with `copies`) say. Returns (problems, report, members): the clones that do not sit
    where their copies were (nothing is fine then), a line per node, and {name of a node's link or
    joint: (node, its name in the template)}. Raises ExpandError when the model does not fit the settings."""
    urdf = Urdf(root)
    template, pattern, prefix = s["template"], s["copies"], s["prefix"]
    if template not in urdf.links:
        raise ExpandError(f"no link {template!r} (model.nodes.template)")
    first = int(pattern.match(template).group(1))
    t_joints, t_links = urdf.subtree(template)
    moving = [j.get("name") for j in t_joints if j.get("type") != "fixed"]
    node_joints = {j.get("name") for j in t_joints}
    if not moving:
        raise ExpandError(f"{template!r} has no moving joints to expand")

    copies = sorted((int(m.group(1)), name) for name in urdf.links
                    if (m := pattern.match(name)) and name != template)
    if not copies:
        raise ExpandError(f"no other links than {template!r} match model.nodes.copies")

    problems, report = [], []
    members = {n: (0, n) for n in (template, *t_links, *node_joints)}
    for number, node in copies:
        index = number - first
        if index <= 0:
            raise ExpandError(f"{node}: its number is not above the template's ({first})")
        rename = renamer(prefix, index)
        old_joints, old_links = urdf.subtree(node)
        if any(j.get("type") != "fixed" for j in old_joints):
            raise ExpandError(f"{node!r} already has moving joints: was this model expanded already?")
        taken = set(urdf.links) - set(old_links)
        clash = [rename(n) for n in t_links if rename(n) in taken]
        if clash:
            raise ExpandError(f"names already in use for {node!r}: {', '.join(clash)}")

        before = mesh_poses(urdf, old_links)
        for j in old_joints:
            root.remove(j)
        for name in old_links:
            root.remove(urdf.links[name])

        root.extend(cloned_link(urdf.links[name], rename) for name in t_links)
        for j in t_joints:
            parent = j.find("parent").get("link")
            root.append(cloned_joint(j, rename, node_joints, node if parent == template else rename(parent)))
        members[node] = (index, template)
        members.update({rename(n): (index, n) for n in (*t_links, *node_joints)})

        urdf = Urdf(root)
        problems += check_same_poses(before, mesh_poses(urdf, [rename(n) for n in t_links]), node)
        report.append(f"{node}: {len(old_links)} fixed links -> {', '.join(rename(n) for n in moving)}")
    return problems, report, members


def in_order(name):
    """Sorts names with the numbers in them as numbers: u2_ before u10_."""
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", name)]


class Nodes:
    """The nodes of a machine: makes them in the URDF `root` (in place) as the checked settings `s` say (None: the
    machine has no nodes), and then says which part is whose. Raises ExpandError.

    count; members: {name of a link or a joint of a node: (the node, from 0, its name in the template)}, the others are of the
    machine as a whole; report; problems: the clones that do not match the design's copies."""

    def __init__(self, s=None, root=None):
        self.settings = s
        self.members, self.report, self.problems = {}, [], []
        if s and "places" in s:
            self.members, self.report = place(root, s)
        elif s:
            self.problems, self.report, self.members = expand(root, s)
        self.names = {member: name for name, member in self.members.items()}
        self.count = 1 + max((node for node, _ in self.members.values()), default=0)

    def rename(self, name, node):
        """A name of the first node, as node `node` has it: a part's, or one of the machine's settings."""
        return self.names.get((node, name)) or (renamer(self.settings["prefix"], node)(name) if node else name)

    def group(self, name):
        """The node of a joint or a part, as its prefix without the trailing _ or - (u2), or None: a part of the
        machine as a whole."""
        if self.count == 1 or name not in self.members:
            return None
        node, first = self.members[name]
        if "copies" in self.settings and first == self.settings["template"]:
            return None  # what the node stands on
        return self.settings["prefix"].format(i=node).rstrip("_-")

    def beside(self, name, part):
        """The link `name` of a node, in the node of `part`."""
        if name in self.members and part in self.members:
            return self.names.get((self.members[part][0], self.members[name][1]), name)
        return name

    def matches(self, name, pattern):
        """Whether a setting for `pattern` (fnmatch) is for the part `name`, or for its name in the template."""
        return fnmatch.fnmatchcase(name, pattern) or (
            name in self.members and fnmatch.fnmatchcase(self.members[name][1], pattern))

    def spread(self, patterns, names):
        """`patterns` (a list, or a mapping to settings) for those that match the names as they are: with those of
        `names` that match by their name in the template only, each with the settings of the last such pattern."""
        listed = isinstance(patterns, dict)
        out = dict(patterns) if listed else list(patterns)
        for name in names:
            by = [p for p in patterns if self.matches(name, p)]
            if by and not any(fnmatch.fnmatchcase(name, p) for p in by):
                if listed:
                    out[name] = patterns[by[-1]]
                else:
                    out.append(name)
        return out

    def assign(self, where, parts, pattern, values, what, other):
        """[(part, its value)] of the `parts` that `pattern` matches, from `values`: one, or a list in the order of
        their names. They are given for the first node (and the machine as a whole), and
        `other(value, node)` is that of another node. what: what the values are ("ids")."""
        matched = sorted((p for p in parts if self.matches(p, pattern)), key=in_order)
        given = {p: p for p in matched}      # the part whose value it takes
        for p in matched:
            node, first = self.members.get(p, (0, p))
            if node and first in given:
                given[p] = first
        own = [p for p in matched if given[p] == p]
        if isinstance(values, list):
            if len(values) != len(own):
                raise ExpandError(f"{where}: {len(values)} {what} for {len(own)} parts ({', '.join(own)})")
        elif len(own) == 1:
            values = [values]
        elif own:
            raise ExpandError(f"{where}: the pattern matches {len(own)} parts ({', '.join(own)}): "
                              f"give a list of {what}, one per part in this order")
        else:
            return []
        value = dict(zip(own, values))
        return [(p, value[p] if given[p] == p else other(value[given[p]], self.members[p][0])) for p in matched]

    def addresses(self, where, parts, pattern, node, ids, channels):
        """on_nodes() for the devices: [(part, (Zephyr node, device id, channel))]. `ids` and `channels` are each one, for
        all the parts, or a list."""
        lists = {len(v) for v in (ids, channels) if isinstance(v, list)}
        if len(lists) > 1:
            raise ExpandError(f"{where}: {len(ids)} addresses and {len(channels)} ports: give as many, or one address for all")
        values = (ids, channels)
        if lists:
            n = lists.pop()
            values = list(zip(*(v if isinstance(v, list) else [v] * n for v in values)))
        return [(p, (number, *at)) for p, number, at in self.on_nodes(where, parts, pattern, node, values, "ports")]

    def on_nodes(self, where, parts, pattern, node, values, what):
        """assign() for what is on the Zephyr nodes: [(part, the number of its Zephyr node, its value)]. `node`: that
        number, or None: each part's own node's (that of model.nodes that it is a part of)."""
        fitted = self.assign(where, parts, pattern, values, what, lambda value, _: value)
        if node is None:
            if other := [p for p, _ in fitted if self.count > 1 and p not in self.members]:
                raise ExpandError(f"{where}: {', '.join(other)} is of the machine as a whole, not of each node (model.nodes): "
                                  "give node, the number of the Zephyr node that has it")
            return [(p, self.members.get(p, (0, p))[0], value) for p, value in fitted]
        matched = {p for p, _ in fitted}
        if any(i and first in matched for i, first in (self.members.get(p, (0, p)) for p in matched)):
            raise ExpandError(f"{where}: node {node}: each node (model.nodes) has a part of its own here: leave node out, "
                              "for each to be on its own")
        return [(p, node, value) for p, value in fitted]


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
    if m["nodes"] is None:
        sys.exit(f"error: {args.phy_model}: no model.nodes: nothing to expand")
    tree = ET.parse(m["urdf"])
    try:
        nodes = Nodes(m["nodes"], tree.getroot())
        problems, report = nodes.problems, nodes.report
    except ExpandError as e:
        sys.exit(f"error: {e}")
    if problems:
        print("error: the expanded nodes would not match the export; nothing written:", file=sys.stderr)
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
