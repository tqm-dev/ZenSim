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

"""Compares the node's console (docker's real time, "uptime <ms>") with drive.py's marks."""
import re
import sys
from datetime import datetime


def when(text):
    return datetime.fromisoformat(re.sub(r"(\.\d{6})\d*Z$", r"\1+00:00", text)).timestamp()


drive, node, step = open(sys.argv[1]).read(), open(sys.argv[2]).read(), float(sys.argv[3])
marks = {m[1]: (when(m[0]), float(m[2])) for m in re.findall(r"^(\S+T\S+) (\w+) ([\d.]+)$", drive, re.M)}
ups = [(when(a), int(b) / 1000) for a, b in re.findall(r"^(\S+) .*uptime (\d+)", node, re.M)]
steps, runs, ran = re.search(r"steps (\d+) runs (\d+) node ([\d.]+)", drive).groups()
failed = []


def check(ok, text):
    print(("ok   " if ok else "FAIL ") + text)
    if not ok:
        failed.append(text)


check(steps == runs, f"one RunFor for each mj_step: {steps} steps, {runs} runs")
check(abs(marks["end"][1] - float(ran)) < 1e-6, f"MuJoCo's time {marks['end'][1]} s, Renode's {ran} s")


def at(name):  # the node's last uptime by a mark; where MuJoCo stops, with time for the output to come through
    late = 0.15 if name in ("pause", "end") else 0
    return max((u for t, u in ups if t <= marks[name][0] + late), default=0)


for name in ("pause", "resume", "half", "end"):
    behind = marks[name][1] - at(name)
    check(-1e-6 <= behind <= 0.1 + step + 1e-6, f"at {name}: MuJoCo {marks[name][1]:.3f} s, last uptime printed {at(name):.1f} s")
paused = [u for t, u in ups if marks["pause"][0] + 0.15 < t < marks["resume"][0]]
check(not paused, f"uptimes printed while MuJoCo stands still: {len(paused)}")
offs = [(t - marks["start"][0]) - u for t, u in ups if t < marks["pause"][0]]
check(max(offs) - min(offs) < 0.1, f"running: the node's pace differs from real time by at most {1000 * (max(offs) - min(offs)):.0f} ms")
half = [(t, u) for t, u in ups if t > marks["half"][0] + 0.2]
pace = (half[-1][1] - half[0][1]) / (half[-1][0] - half[0][0])
check(0.45 < pace < 0.55, f"half speed: the node's pace is {pace:.3f}")
bad = re.findall(r"FAIL.*", node)
good = len(re.findall(r"\bok k_", node))
check(good > 10 and not bad, f"timeouts in the node: {good} right, {len(bad)} wrong {bad[:3]}")
sys.exit(1 if failed else 0)
