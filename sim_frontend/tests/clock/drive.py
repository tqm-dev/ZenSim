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

"""A MuJoCo simulation (a falling box) that drives the node's time as the backend does: runs 2 s, stands still 3 s, runs
2 s, then 2 s at half speed. Prints the simulation's time at each change, with the real time (run.sh reads it)."""
import sys
import time
from datetime import datetime, timezone

import mujoco

from device_emulation.virtio_link import VirtioLink

MODEL = """<mujoco><option timestep="{}"/><worldbody><geom type="plane" size="1 1 1"/>
<body pos="0 0 1"><freejoint/><geom size=".1 .1 .1" type="box"/></body></worldbody></mujoco>"""

model = mujoco.MjModel.from_xml_string(MODEL.format(sys.argv[1]))
data = mujoco.MjData(model)
dt = model.opt.timestep
clock = VirtioLink(("renode-sim", 3456), None)  # the node has no session
while not clock.stats()["connected"]:
    time.sleep(0.1)


def mark(what):
    print(f"{datetime.now(timezone.utc).isoformat()} {what} {data.time:.4f}", flush=True)


def run(seconds, speed=1.0):
    start = time.monotonic()
    for i in range(round(seconds / dt)):
        mujoco.mj_step(model, data)
        clock.advance(dt)
        time.sleep(max(0.0, start + (i + 1) * dt / speed - time.monotonic()))


mark("start")
run(2)
mark("pause")
time.sleep(3)
mark("resume")
run(2)
mark("half")
run(2, speed=0.5)
time.sleep(0.2)  # the node's last step
mark("end")
stats = clock.stats()
print(f"steps {round(data.time / dt)} runs {stats['steps']} node {stats['t']:.4f}", flush=True)
