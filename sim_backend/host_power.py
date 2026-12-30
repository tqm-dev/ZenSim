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

"""Whether the host's CPU is set to save power. Then its clock stays low while the simulation runs, whose threads work
for a moment and wait for each other all the time, and the simulation falls behind real time.

Read from Linux's cpufreq, which a container sees as the host has it:
  scaling_governor               "performance": at full speed always
  energy_performance_preference  (intel_pstate, amd_pstate) "performance", "balance_performance", "balance_power",
                                 "power" or a number: what the power profile of the desktop (powerprofilesctl) sets
Without cpufreq (a virtual machine, another system) nothing is known, and nothing is said.
"""

import time
from pathlib import Path

CPUS = Path("/sys/devices/system/cpu")
FAST = {"performance", "0"}  # 0: the same as a number
PERIOD = 2.0  # s: how long an answer holds


def read(path):
    try:
        return path.read_text().strip()
    except OSError:
        return None


def power_saving(cpus=CPUS):
    """The setting that saves power on any of the CPUs, as Linux names it; None: none does, or it is not known."""
    for cpu in sorted(cpus.glob("cpu[0-9]*/cpufreq")):
        governor = read(cpu / "scaling_governor")
        setting = read(cpu / "energy_performance_preference") or governor
        if setting and not FAST & {governor, setting}:
            return setting
    return None


class HostPower:
    """power_saving(), read again only every PERIOD: for one thread."""

    def __init__(self):
        self._saving = None
        self._until = 0.0

    @property
    def saving(self):
        now = time.monotonic()
        if now >= self._until:
            self._saving, self._until = power_saving(), now + PERIOD
        return self._saving
