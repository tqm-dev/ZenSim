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

"""Trace of the items (the rigid bodies of phy_model.yaml `items`): records how each one moves
and what pushes it, and finds what turned it.

Recording (Recorder, on the simulation's thread): every sample period, each item's position,
rotation, velocity and angular velocity, and for everything that touched it since the last
sample the impulse and the angular impulse about its centre of mass, with the point where they
act (their mean, by force). A contact is known down to the collision shape: which shape of the
part's URDF, and which convex piece of it. The magnets' angular impulse is recorded as well.
A contact row sums every physics step of its sample period.

Lifts (lifts, on a copy of the recording): for a program or an AI to read, one entry for each
item the machine lifted: its position and rotation from the start of the lift on, in the
node's frame, with what the numbers mean written in it (`trace.lift` in io_model.yaml: the
parts that lift, and how far up counts).

Analysis (analyse, on a copy of the recording):
  visit   the time an item touches the watched parts (`parts`: name patterns; all when empty)
          of one node (model.nodes), contacts less than VISIT_GAP apart taken as one
  turn    within a visit, a time the item keeps turning the same way about one axis of the
          node's frame, by `turn_deg` or more. x, y and z are the axes of that frame, so the
          same turn has the same name in every node
  cause   what gave the angular impulse about that axis, in the direction of the turn, while it
          turned: each contact's share of all that drove it, largest first
The summary counts the turns by cause, the same shape of every node together.

It uses the solver's contact forces (physics_mujoco.py item_states, item_contacts).
"""

import fnmatch

import numpy as np

VISIT_GAP = 0.3        # s
VISIT_MIN = 0.1        # s: a shorter touch is no visit
TURN_RATE = 0.5        # rad/s: slower is not turning
TURN_GAP = 0.05        # s: a turn may pause this long
NEAR = 1.0             # s: an item that touched a watched part this long ago is still followed closely
QUIET_TURN = 0.25      # rad/s and
QUIET_MOVE = 0.01      # m/s: slower is at rest (Recorder)
SLOW_RATE = 10.0       # 1/s: the samples of the items at rest or away from the watched parts
MAX_BYTES = 1_500_000_000  # a recording stops here
LIFT_GAP = 1.5         # s: a lifted item without a watched part for longer has left them
KEY_MOVE, KEY_TURN, KEY_TIME = 0.005, 5.0, 2.0  # m, degrees, s: the next row of a lift's path
STOP_SPEED, STOP_TIME = 0.01, 0.5               # m/s, s: slower for this long is a stop
MAX_TURNS = 500        # turns listed in a report (the largest); the summary counts them all
AXES = "xyz"
ITEM, MAGNETS = -1, -2  # in place of a geom: another item, the magnets
SAMPLE_COLUMNS = ("t", "item", "x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz")
CONTACT_COLUMNS = ("t", "item", "geom", "other_item", "jx", "jy", "jz", "lx", "ly", "lz", "x", "y", "z")


def watched_parts(nodes, patterns):
    return {oid for oid in nodes if not patterns or any(fnmatch.fnmatchcase(oid, p) for p in patterns)}


def node_frames(objects, static_poses, group_of, srt_matrix):
    """{object id: (node or None, its name without the node's prefix, the node's frame 4x4)}.
    A node's frame is its first ground part's (by name: the same part in every node)."""
    names = {}
    for o in objects:
        node = group_of(o["id"])
        names[o["id"]] = (node, o["id"][len(node):].lstrip("_-") if node else o["id"])
    frames = {None: np.eye(4)}
    for oid, (node, _) in sorted(names.items(), key=lambda kv: kv[1][1]):
        if node not in frames and oid in static_poses:
            frames[node] = srt_matrix(static_poses[oid])
    return {oid: (node, base, frames.get(node, np.eye(4))) for oid, (node, base) in names.items()}


class Recorder:
    """One recording, until `stop`, for `seconds` when given, or until it is MAX_BYTES large.
    The caller holds the simulation's lock around every method.

    To let it run for long, only what the analysis needs is kept at the full rate: the pose of an
    item that moves or turns and touches (or touched within NEAR s) a watched part, and the
    contacts of such an item while it turns. The rest is kept SLOW_RATE times a second: every
    item's pose, and the contacts of the items that touch a watched part. A contact row always
    covers one sample period, so between slow rows contacts are left out, not summed. The joints'
    values are kept with every sample, to show the moving parts again (Recording.replay)."""

    def __init__(self, physics, nodes, settings, kinds=None):
        """`settings`: {parts, seconds (None: until stopped), rate, turn_deg, lift}; `kinds`:
        {kind: {label, size}}, for the reports."""
        self.physics = physics
        self.nodes = nodes            # node_frames
        self.settings = settings
        self.kinds = kinds or {}
        self.on = True
        self.full = False             # stopped at MAX_BYTES
        self.started = None           # simulated time; the rows' t counts from here
        self.t = 0.0
        self.every = None             # physics steps per sample
        self.slow = None              # samples per slow sample
        self.period = None            # s per sample
        self.bytes = 0
        self.items = []               # item number -> its kind
        self.samples, self.contacts = [], []
        self.joints = []              # (t, value of each of joint_names)
        self.joint_names = []
        self._number, self._seen = {}, {}
        self._pending, self._steps = [], 0
        watched = watched_parts(nodes, settings["parts"])
        self._watched = np.zeros(max(physics.geom_info, default=0) + 1, dtype=bool)
        self._watched[[g for g, i in physics.geom_info.items() if i["object"] in watched]] = True
        self._near = np.zeros(0)      # item number -> when it last touched a watched part
        self._kept = np.zeros(0)      # item number -> when its contacts were last kept

    def stop(self):
        self.on = False
        self._pending = []

    def _numbers(self):
        """slot -> the number of the item in it (a new one for a slot's next item)."""
        p = self.physics
        out = np.full(len(p.slots), -1)
        for live in p.live.values():
            for slot in live:
                if self._seen.get(slot) != p.generation[slot]:
                    self._seen[slot] = p.generation[slot]
                    self._number[slot] = len(self.items)
                    self.items.append(p.slots[slot][4])
                out[slot] = self._number[slot]
        if len(self.items) > len(self._near):
            new = np.full(len(self.items) - len(self._near), -np.inf)
            self._near, self._kept = np.append(self._near, new), np.append(self._kept, new)
        return out

    def after_step(self, t, dt, joints):
        """After a physics step that ended at `t`, with the joints' values {name: value}."""
        if not self.on:
            return
        if self.started is None:
            self.started = t - dt
            self.every = max(1, round(1 / (self.settings["rate"] * dt)))
            self.period = self.every * dt
            self.slow = max(1, round(1 / (SLOW_RATE * self.period)))
        self.t = t - self.started
        number = self._numbers()
        slot, geom, other, point, force, torque = self.physics.item_contacts()
        if len(slot):
            to_item = other >= 0
            at_watched = ~to_item & self._watched[np.where(geom < len(self._watched), geom, 0)] \
                & (geom < len(self._watched))
            self._near[number[slot[at_watched]]] = self.t
            self._pending.append((number[slot], np.where(to_item, ITEM, geom),
                                  np.where(to_item, number[other], -1), force * dt, torque * dt, point,
                                  np.linalg.norm(force, axis=1) * dt))
        live = np.flatnonzero(number >= 0)
        magnet = self.physics.item_applied_torque(live)
        acts = np.flatnonzero(magnet.any(axis=1))
        if len(acts):
            zero = np.zeros((len(acts), 3))
            self._pending.append((number[live[acts]], np.full(len(acts), MAGNETS), np.full(len(acts), -1),
                                  zero, magnet[acts] * dt, zero, np.zeros(len(acts))))
        self._steps += 1
        if self._steps % self.every == 0:
            self.joint_names = self.joint_names or list(joints)
            self._keep(self.joints, np.array([[self.t, *joints.values()]]))
            self._sample(number)
        seconds = self.settings["seconds"]
        if seconds is not None and self.t >= seconds - dt / 2:
            self.stop()
        elif self.bytes > MAX_BYTES:
            self.full = True
            self.stop()

    def _sample(self, number):
        _, slots, _, p, q, v, w = self.physics.item_states()
        pending, self._pending = self._pending, []
        if not len(slots):
            return
        n = number[slots]
        slow = (self._steps // self.every) % self.slow == 0
        near = self.t - self._near[n] <= NEAR
        turns = near & (np.linalg.norm(w, axis=1) > QUIET_TURN)
        moves = near & (np.linalg.norm(v, axis=1) > QUIET_MOVE)
        keep = turns | moves | slow
        if keep.any():
            self._keep(self.samples, np.column_stack([np.full(len(slots), self.t), n, p, q, v, w])[keep])
        with_contacts = np.zeros(len(self.items), dtype=bool)
        # (by item, not at common times: one that touches on and off must not fall between them)
        touches = self._near[n] > self.t - self.period + 1e-9
        with_contacts[n] = turns | (touches & (self.t - self._kept[n] >= 1 / SLOW_RATE - 1e-6))
        self._kept[with_contacts] = self.t
        if not pending or not with_contacts.any():
            return
        item, geom, other, j, l, point, weight = (np.concatenate(c) for c in zip(*pending))
        k = with_contacts[item]
        if not k.any():
            return
        item, geom, other, j, l, point, weight = (a[k] for a in (item, geom, other, j, l, point, weight))
        code = (item.astype(np.int64) << 40) | ((geom.astype(np.int64) + 2) << 20) | (other + 1)
        keys, at = np.unique(code, return_inverse=True)

        def total(a):
            return np.column_stack([np.bincount(at, a[:, c], len(keys)) for c in range(3)])

        whole = np.bincount(at, weight, len(keys))
        mean = total(point * weight[:, None]) / np.maximum(whole, 1e-30)[:, None]
        self._keep(self.contacts, np.column_stack([
            np.full(len(keys), self.t), keys >> 40, ((keys >> 20) & 0xFFFFF) - 2, (keys & 0xFFFFF) - 1,
            total(j), total(l), mean]))

    def _keep(self, table, rows):
        rows = rows.astype(np.float32)
        table.append(rows)
        self.bytes += rows.nbytes

    def status(self):
        return {"on": self.on, "seconds": round(self.t, 3), "of": self.settings["seconds"],
                "items": len(self.items), "bytes": self.bytes, "full": self.full,
                "started": self.started, "settings": self.settings}

    def copy(self):
        """What was recorded so far: Recording's arguments. Made into one outside the lock (it
        sorts the rows)."""
        return (list(self.items), list(self.samples), list(self.contacts), dict(self.settings),
                list(self.joints), self.joint_names, self.status(), self.period or 0.0, self.physics.geom_info, self.physics.static_poses, self.nodes,
                self.kinds)


class Recording:
    """A copy of a recording (Recorder.copy), for `analyse`, `path` and `csv`."""

    def __init__(self, items, samples, contacts, settings, joints, joint_names, status, period, geom_info, static_poses, nodes,
                 kinds):
        def table(rows, width, key):
            a = np.concatenate(rows) if rows else np.zeros((0, width), dtype=np.float32)
            return a[np.lexsort((a[:, 0], a[:, key]))]

        self.items, self.settings, self.status, self.period, self.kinds = items, settings, status, period, kinds
        self.samples = table(samples, len(SAMPLE_COLUMNS), 1)      # by item, then time
        self.contacts = table(contacts, len(CONTACT_COLUMNS), 1)
        self.geom_info, self.static_poses, self.nodes = geom_info, static_poses, nodes
        self.joint_names = joint_names
        self.joints = np.concatenate(joints) if joints else np.zeros((0, len(joint_names) + 1), dtype=np.float32)

    def replay(self, t0, t1, fps, body_poses):
        """What happened from t0 to t1, `fps` times a second, to show it again: {"t0", "fps",
        "frames", "joints": {name: [value]}, "bodies": {id: [pose]}, "items": [{"item", "kind",
        "from" (its first frame), "poses"}]}; a pose is [x, y, z, qx, qy, qz, qw]. Between the
        samples, interpolated. `body_poses`: the moving parts' from the joints' values."""
        end = self.status["seconds"]
        t = t0 + np.arange(int(np.floor((min(t1, end) - t0) * fps + 1e-6)) + 1) / fps if t0 <= end else np.zeros(0)
        out = {"t0": t0, "fps": fps, "frames": len(t), "joints": {}, "bodies": {}, "items": []}
        if not len(t) or not len(self.joints):
            return out
        values = {name: np.interp(t, self.joints[:, 0], self.joints[:, k + 1])
                  for k, name in enumerate(self.joint_names)}
        out["joints"] = {name: v.round(5).tolist() for name, v in values.items()}
        for i in range(len(t)):
            for oid, pose in body_poses({name: float(v[i]) for name, v in values.items()}).items():
                out["bodies"].setdefault(oid, []).append([round(x, 5) for x in (*pose["t"], *pose["r"])])
        hold = 1.5 / SLOW_RATE        # an item is there from about its first sample to its last
        for n, kind in enumerate(self.items):
            s = self.of_item(self.samples, n)
            if not len(s) or s[0, 0] - hold > t[-1] or s[-1, 0] + hold < t[0]:
                continue
            at = np.flatnonzero((t >= s[0, 0] - hold) & (t <= s[-1, 0] + hold))
            if not len(at):
                continue
            k = np.clip(np.searchsorted(s[:, 0], t[at], side="right") - 1, 0, max(len(s) - 2, 0))
            a, b = s[k], s[np.minimum(k + 1, len(s) - 1)]
            f = np.clip((t[at] - a[:, 0]) / np.maximum(b[:, 0] - a[:, 0], 1e-9), 0, 1)[:, None]
            qa, qb = a[:, 5:9], b[:, 5:9]
            qb = np.where((qa * qb).sum(axis=1, keepdims=True) < 0, -qb, qb)
            q = qa + f * (qb - qa)
            poses = np.hstack([a[:, 2:5] + f * (b[:, 2:5] - a[:, 2:5]), q / np.linalg.norm(q, axis=1)[:, None]])
            out["items"].append({"item": n, "kind": kind, "from": int(at[0]), "poses": poses.round(5).tolist()})
        return out

    def of_item(self, table, n):
        lo, hi = np.searchsorted(table[:, 1], [n, n + 1])
        return table[lo:hi]

    def path(self, n):
        """Where an item went: {"t": [...], "p": [[x, y, z]]}."""
        s = self.of_item(self.samples, n)
        return {"item": n, "t": s[:, 0].round(4).tolist(), "p": s[:, 2:5].round(5).tolist()}

    def csv(self, what):
        """The lines of samples.csv or contacts.csv (contacts: with the part's name)."""
        if what == "samples":
            yield ",".join(("kind", *SAMPLE_COLUMNS)) + "\n"
            for r in self.samples:
                n = int(r[1])
                yield f"{self.items[n]},{r[0]:.4f},{n}," + ",".join(f"{x:.6g}" for x in r[2:]) + "\n"
            return
        yield "t,item,part,shape,piece,other_item," + ",".join(CONTACT_COLUMNS[4:]) + "\n"
        for r in self.contacts:
            g = int(r[2])
            info = self.geom_info.get(g)
            part = (f"{info['object']},{info['shape']},{info['piece']}" if info
                    else {ITEM: "(item),,", MAGNETS: "(magnets),,"}[g])
            yield (f"{r[0]:.4f},{int(r[1])},{part},{int(r[3]) if r[3] >= 0 else ''},"
                   + ",".join(f"{x:.6g}" for x in r[4:]) + "\n")


def runs(rate, t, period):
    """[first, last] sample indexes of the times `rate` stays beyond TURN_RATE with one sign."""
    out = []
    for sign in (1, -1):
        on = np.flatnonzero(sign * rate > TURN_RATE)
        if len(on):
            cuts = np.flatnonzero(np.diff(t[on]) > TURN_GAP + 1.5 * period) + 1
            # turning the other way in between ends the turn as well
            back = np.flatnonzero([(-sign * rate[a:b] > TURN_RATE).any() for a, b in zip(on, on[1:])]) + 1
            out += [(g[0], g[-1]) for g in np.split(on, np.union1d(cuts, back).astype(int))]
    return sorted(out)


def analyse(rec, turn_deg=None, parts=None):
    """The report of a recording (see the top): {"trace", "watched", "visits", "nodes",
    "causes", "turns", "turns_total"}. Lengths in m, in the node's frame unless `world`."""
    turn_deg = rec.settings["turn_deg"] if turn_deg is None else turn_deg
    patterns = rec.settings["parts"] if parts is None else parts
    watched = watched_parts(rec.nodes, patterns)
    node_of_geom = {g: rec.nodes[i["object"]][0] for g, i in rec.geom_info.items() if i["object"] in watched}
    frame_of_node = {node: frame for node, _, frame in rec.nodes.values()}
    period = rec.period
    visits, turns = [], []
    for n, kind in enumerate(rec.items):
        s, c = rec.of_item(rec.samples, n), rec.of_item(rec.contacts, n)
        if len(s) < 2 or not len(c):
            continue
        for node, times in _touches(c, node_of_geom).items():
            for span in np.split(times, np.flatnonzero(np.diff(times) > VISIT_GAP) + 1):
                if span[-1] - span[0] < VISIT_MIN:
                    continue
                visit = {"item": n, "kind": kind, "node": node, "t0": float(span[0]), "t1": float(span[-1])}
                found = _turns(rec, visit, s, c, frame_of_node[node], np.radians(turn_deg), period)
                visit["turned"] = sorted({e["axis"] for e in found})
                visits.append(visit)
                turns += found
    causes = {}
    for e in turns:
        if not e["causes"]:
            continue
        top = e["causes"][0]
        causes.setdefault((e["axis"], top["part"], top["shape"], top["piece"]), []).append((e, top))
    summary = []
    for (axis, part, shape, piece), es in sorted(causes.items(), key=lambda kv: -len(kv[1])):
        points = [top["point"] for _, top in es if top["point"]]
        by_node = {}
        for e, _ in es:
            by_node[e["node"]] = by_node.get(e["node"], 0) + 1
        summary.append({
            "axis": axis, "part": part, "shape": shape, "piece": piece, "bounds": es[0][1]["bounds"],
            "turns": len(es), "items": len({e["item"] for e, _ in es}),
            "angle": float(np.mean([abs(e["angle"]) for e, _ in es])),
            "share": float(np.mean([top["share"] for _, top in es])),
            "point": np.mean(points, axis=0).round(5).tolist() if points else None,
            "by_node": [{"node": u, "turns": k} for u, k in sorted(by_node.items(), key=lambda kv: str(kv[0]))]})
    nodes = []
    for node in sorted({v["node"] for v in visits}, key=str):
        of = [v for v in visits if v["node"] == node]
        nodes.append({"node": node, "frame": frame_of_node[node].T.ravel().round(6).tolist(),  # column by column
                      "visits": len(of),
                      "turned": {a: sum(a in v["turned"] for v in of) for a in AXES}})
    listed = sorted(turns, key=lambda e: -abs(e["angle"]))[:MAX_TURNS]
    return {"trace": rec.status, "turn_deg": turn_deg, "watched": sorted(watched), "visits": len(visits),
            "nodes": nodes, "causes": summary, "turns_total": len(turns),
            "turns": sorted(listed, key=lambda e: e["t0"])}


def _touches(c, node_of_geom):
    """{node: the times of an item's contacts (its rows) with the geoms of `node_of_geom`}."""
    geoms = c[:, 2].astype(int)
    out = {}
    for g in np.unique(geoms):
        if g in node_of_geom:
            out.setdefault(node_of_geom[g], []).append(c[geoms == g, 0])
    return {node: np.unique(np.concatenate(times)) for node, times in out.items()}


def _turns(rec, visit, s, c, frame, least, period):
    rot = frame[:3, :3]
    margin = period * 1.5
    s = s[(s[:, 0] >= visit["t0"] - margin) & (s[:, 0] <= visit["t1"] + margin)]
    if len(s) < 2:
        return []
    rate = s[:, 12:15] @ rot          # about the node's x, y, z
    out = []
    for a, axis in enumerate(AXES):
        for i, k in runs(rate[:, a], s[:, 0], period):
            angle = float(rate[i:k + 1, a].sum() * period)
            if abs(angle) < least:
                continue
            t0, t1 = float(s[i, 0]), float(s[k, 0])
            # from a sample before: what set it turning came before it turned
            now = c[(c[:, 0] >= t0 - margin) & (c[:, 0] <= t1 + period / 2)]
            out.append({**{key: visit[key] for key in ("item", "kind", "node")}, "axis": axis,
                        "t0": round(t0, 4), "t1": round(t1, 4), "angle": round(np.degrees(angle), 2),
                        "position": _local(frame, s[i, 2:5]), "world": s[i, 2:5].round(5).tolist(),
                        "causes": _causes(rec, now, frame, rot[:, a] * np.sign(angle), period)})
    return out


def _local(frame, p):
    return (frame[:3, :3].T @ (np.asarray(p) - frame[:3, 3])).round(5).tolist()


def _causes(rec, rows, frame, axis, period):
    found = []
    if not len(rows):
        return found
    keys, at = np.unique(rows[:, 2:4], axis=0, return_inverse=True)
    at = at.ravel()
    for k, (geom, other) in enumerate(keys.astype(int)):
        r = rows[at == k]
        drive = float((r[:, 7:10] @ axis).sum())
        if drive <= 0:                # held it back
            continue
        cause = {"part": "(magnets)" if geom == MAGNETS else "(item)", "object": None, "shape": None, "piece": None,
                 "bounds": None, "other_item": int(other) if other >= 0 else None, "drive": drive,
                 "point": None, "world": None, "force": 0.0, "first": round(float(r[0, 0]), 4)}
        info = rec.geom_info.get(geom)
        if info:
            oid = info["object"]
            cause.update(part=rec.nodes[oid][1], object=oid, shape=info["shape"], piece=info["piece"],
                         bounds=_bounds(rec, info, frame))
        if geom != MAGNETS:
            size = np.linalg.norm(r[:, 4:7], axis=1)
            # where it drove the turn: the points weighted by what each gave to it
            weight = np.maximum(r[:, 7:10] @ axis, 0)
            point = (r[:, 10:13] * weight[:, None]).sum(axis=0) / weight.sum()
            cause.update(point=_local(frame, point), world=point.round(5).tolist(),
                         force=round(float(size.max() / period), 4) if period else 0.0)
        found.append(cause)
    whole = sum(f["drive"] for f in found)
    for f in found:
        f["share"] = round(f.pop("drive") / whole, 4)
    return sorted(found, key=lambda f: -f["share"])


def _bounds(rec, info, frame):
    """The box around a ground part's collision shape, in the node's frame ([lo, hi]); None
    for a moving part."""
    from physics.geometry import srt_matrix

    if info["object"] not in rec.static_poses:
        return None
    m = np.linalg.inv(frame) @ srt_matrix(rec.static_poses[info["object"]])
    lo, hi = info["lo"], info["hi"]
    corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    corners = corners @ m[:3, :3].T + m[:3, 3]
    return [corners.min(axis=0).round(5).tolist(), corners.max(axis=0).round(5).tolist()]


def _quat_mul(a, b):
    av, aw, bv, bw = a[..., :3], a[..., 3:], b[..., :3], b[..., 3:]
    return np.concatenate([aw * bv + bw * av + np.cross(av, bv), aw * bw - (av * bv).sum(-1, keepdims=True)], axis=-1)


def _matrices(q):
    x, y, z, w = q.T
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]).transpose(2, 0, 1)


LIFT_ABOUT = {
    "what": "The motion (position and rotation) of each rigid item that the machine lifted, from the start of the "
            "lift until it left the watched parts or the recording ended. Simulated (MuJoCo), not measured.",
    "frame": "x, y, z are the fixed axes of the node the item is in (a part of the machine that one controller runs; every node has the same parts at the same "
             "coordinates, so the lifts of all nodes compare directly). z is up. Units: mm, degrees, s (from the "
             "start of the recording).",
    "path": "Rows of path_columns. A row is written when the item has moved 5 mm or turned 5 degrees since the row "
            "before, or after 2 s: rows are not evenly spaced in time.",
    "t": "s since the start of the recording",
    "x, y, z": "the item's origin",
    "qx, qy, qz, qw": "the item's rotation (quaternion, item to node frame)",
    "rx, ry, rz": "how far it has turned about the node's x, y and z since the lift began: the sum of its small "
                  "turns, which goes on past 180 (right-handed)",
    "up": "the item's own axis that points most upward (+X, -X, ...): which face is on top",
    "tilt": "the angle between that axis and the vertical (0: flat)",
    "heading": "the direction of the item's longest side seen from above, from the node's x towards y, 0 to 180 "
               "(90: along y); null while that side stands within 30 degrees of the vertical",
    "turns": "the times it kept turning one way about one axis by turn_deg or more; `by`: what gave the angular "
             "impulse for it, with its share (part, collision shape-piece; bounds in `shapes`)",
    "stops": "the times it was slower than 10 mm/s for 0.5 s or more",
    "end": "left: it touched none of the watched parts any more; fell: it came back down by more than half of the "
           "lift; recording: still there when the recording ended",
}


def lifts(rec):
    """What the machine's lifting parts (`lift`) did with the items, to read by a program or an
    AI: {"about", "notes", "trace", "items", "shapes", "summary", "path_columns", "lifts"}."""
    lift = rec.settings["lift"]
    if not lift:
        raise ValueError("io_model.yaml has no trace.lift: which parts lift the items")
    node_of = {oid: node for oid, (node, _, _) in rec.nodes.items()}
    watched, lifting = watched_parts(rec.nodes, rec.settings["parts"]), watched_parts(rec.nodes, lift["parts"])
    watched_geoms = {g: node_of[i["object"]] for g, i in rec.geom_info.items() if i["object"] in watched | lifting}
    lifting_geoms = {g: node for g, node in watched_geoms.items() if rec.geom_info[g]["object"] in lifting}
    frames = {node: frame for node, _, frame in rec.nodes.values()}
    out, touched = [], 0
    for n, kind in enumerate(rec.items):
        s, c = rec.of_item(rec.samples, n), rec.of_item(rec.contacts, n)
        if len(s) < 2 or not len(c):
            continue
        by_lifting = _touches(c, lifting_geoms)
        for node, times in _touches(c, watched_geoms).items():
            for span in np.split(times, np.flatnonzero(np.diff(times) > LIFT_GAP) + 1):
                mine = by_lifting.get(node, np.zeros(0))
                if not ((mine >= span[0]) & (mine <= span[-1])).any():
                    continue
                touched += 1
                one = _lift(rec, n, kind, node, frames[node], s, c, span, lift["rise"])
                if one:
                    out.append(one)
    out.sort(key=lambda e: e["t0"])
    turned = {a: sum(any(t["axis"] == a for t in e["turns"]) for e in out) for a in AXES}
    ends = {k: sum(e["end"] == k for e in out) for k in ("left", "fell", "recording")}
    return {"about": LIFT_ABOUT, "notes": lift["notes"], "trace": rec.status,
            "items": {k: {"label": v["label"], "size_mm": [round(x * 1000, 2) for x in v["size"]]}
                      for k, v in rec.kinds.items()},
            "shapes": _shapes(rec, watched | lifting, out),
            "summary": {"touched_lifting_parts": touched, "lifted": len(out), "end": ends,
                        "lifts_with_turns_about": turned},
            "path_columns": ["t", "x", "y", "z", "qx", "qy", "qz", "qw", "rx", "ry", "rz", "up", "tilt", "heading"],
            "lifts": out}


def _shapes(rec, parts, found):
    """{name as in `by`: bounds in mm} of the fixed collision shapes that turned an item."""
    named = {b["what"] for e in found for t in e["turns"] for b in t["by"]}
    out = {}
    for info in rec.geom_info.values():
        _, base, frame = rec.nodes[info["object"]]
        name = f"{base} {info['shape']}-{info['piece']}"
        if name in named and name not in out and (b := _bounds(rec, info, frame)):
            out[name] = {a: [round(b[0][k] * 1000, 1), round(b[1][k] * 1000, 1)] for k, a in enumerate(AXES)}
    return dict(sorted(out.items()))


def _lift(rec, n, kind, node, frame, s, c, span, rise):
    """One item's lift, or None when it did not go up by `rise` in the time `span` covers."""
    s = s[(s[:, 0] >= span[0] - 1e-3) & (s[:, 0] <= span[-1] + 1e-3)].astype(float)
    if len(s) < 2:
        return None
    rot = frame[:3, :3]
    p = (s[:, 2:5] - frame[:3, 3]) @ rot
    low = np.minimum.accumulate(p[:, 2])
    up = np.flatnonzero(p[:, 2] - low >= rise)
    if not len(up):
        return None
    # it began when it was last at the bottom (within 2 mm) before it was up
    first = int(np.flatnonzero(p[:up[0] + 1, 2] <= low[up[0]] + 0.002)[-1])
    s, p, lifted = s[first:], p[first:], int(up[0]) - first
    # rotations in the node's frame
    m = rot.T @ _matrices(s[:, 5:9])
    q = s[:, 5:9]
    q = q / np.linalg.norm(q, axis=1)[:, None]
    from physics.geometry import quaternion
    qu = _quat_mul(np.broadcast_to(np.asarray(quaternion(rot.T), dtype=float), q.shape), q)
    d = _quat_mul(qu[1:], qu[:-1] * [-1, -1, -1, 1])
    d = np.where(d[:, 3:] < 0, -d, d)
    sine = np.linalg.norm(d[:, :3], axis=1)
    angle = 2 * np.arctan2(sine, d[:, 3])
    step = d[:, :3] * (angle / np.maximum(sine, 1e-12))[:, None]
    turned = np.degrees(np.vstack([np.zeros(3), np.cumsum(step, axis=0)]))
    # which face is up, its tilt, and where the longest side points
    k = np.argmax(np.abs(m[:, 2]), axis=1)
    cos = m[np.arange(len(m)), 2, k]
    face = [("+" if v > 0 else "-") + "XYZ"[i] for i, v in zip(k, cos)]
    tilt = np.degrees(np.arccos(np.clip(np.abs(cos), 0, 1)))
    size = rec.kinds.get(kind, {}).get("size")
    side = m[:, :, int(np.argmax(size))] if size else np.tile([0.0, 0.0, 1.0], (len(m), 1))
    heading = np.degrees(np.arctan2(side[:, 1], side[:, 0])) % 180
    lies = np.abs(side[:, 2]) < np.cos(np.radians(30))
    # the rows that say something new
    keep, last = [0], 0
    for i in range(1, len(s)):
        dot = abs(float(qu[i] @ qu[last]))
        if (np.linalg.norm(p[i] - p[last]) >= KEY_MOVE or 2 * np.degrees(np.arccos(min(dot, 1.0))) >= KEY_TURN
                or s[i, 0] - s[last, 0] >= KEY_TIME or i in (lifted, len(s) - 1)):
            keep.append(i)
            last = i
    path = [[round(s[i, 0], 2), *(p[i] * 1000).round(1).tolist(), *qu[i].round(3).tolist(),
             *turned[i].round(0).astype(int).tolist(), face[i], int(round(tilt[i])),
             _heading(heading[i], lies[i])] for i in keep]
    slow = np.linalg.norm(s[:, 9:12], axis=1) < STOP_SPEED
    stops = []
    edges = np.flatnonzero(np.diff(np.concatenate([[0], slow.astype(int), [0]])))
    for a, b in zip(edges[::2], edges[1::2] - 1):
        if s[b, 0] - s[a, 0] >= STOP_TIME:
            stops.append({"t0": round(s[a, 0], 2), "t1": round(s[b, 0], 2), "at": (p[a] * 1000).round(1).tolist(),
                          "heading": _heading(heading[a], lies[a])})
    visit = {"item": n, "kind": kind, "node": node, "t0": s[0, 0], "t1": s[-1, 0]}
    turns = [{"axis": e["axis"], "t0": round(e["t0"], 2), "t1": round(e["t1"], 2), "angle": round(e["angle"]),
              "at": [round(v * 1000, 1) for v in e["position"]],
              "by": [{"what": (f"{b['part']} {b['shape']}-{b['piece']}" if b["object"] else
                               "another item" if b["part"] == "(item)" else "magnets"),
                      "share": round(b["share"], 2),
                      "point": [round(v * 1000, 1) for v in b["point"]] if b["point"] else None}
                     for b in e["causes"][:3]]}
             for e in _turns(rec, visit, s, c, frame, np.radians(rec.settings["turn_deg"]), rec.period)]
    end = ("fell" if p[-1, 2] - p[0, 2] < rise / 2 else
           "recording" if s[-1, 0] >= rec.status["seconds"] - LIFT_GAP else "left")
    return {"item": n, "kind": kind, "node": node, "t0": round(s[0, 0], 2), "lifted_at": round(s[lifted, 0], 2),
            "t1": round(s[-1, 0], 2), "end": end, "from": (p[0] * 1000).round(1).tolist(),
            "to": (p[-1] * 1000).round(1).tolist(), "turned": turned[-1].round(0).astype(int).tolist(),
            "up": [face[0], face[-1]],
            "heading": [_heading(heading[i], lies[i]) for i in (0, lifted, -1)],
            "turns": sorted(turns, key=lambda e: e["t0"]), "stops": stops, "path": path}


def _heading(angle, lies):
    return int(round(angle)) % 180 if lies else None


def lifts_json(report):
    """`lifts` as JSON with one lift, and one row of a path, a line: short, and readable."""
    import json

    def text(v):
        return json.dumps(v, ensure_ascii=False, separators=(",", ":"))

    head = {k: v for k, v in report.items() if k != "lifts"}
    lines = ["{"] + [f"{text(k)}: {text(v)}," for k, v in head.items()] + ['"lifts": [']
    for i, e in enumerate(report["lifts"]):
        rows = ",\n  ".join(text(r) for r in e["path"])
        body = text({k: v for k, v in e.items() if k != "path"})[:-1]
        lines.append(f'{body},"path": [\n  {rows}]}}' + ("," if i < len(report["lifts"]) - 1 else ""))
    return "\n".join([*lines, "]}"]) + "\n"
