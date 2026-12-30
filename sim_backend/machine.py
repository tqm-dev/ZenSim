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

"""A machine, as its phy_model.yaml describes it: the URDF (`model.urdf`, relative to the
file), its repeated units expanded (`model.expand`, expand_units.py, in memory), the
kinematic model and scene made from it, and the settings of its parts, motors and items
(physics_config.PhysicsConfig); and, from the io_model.yaml next to it, those that do not bear on the
physics: the inputs and outputs, the recording, the display (io_config.IoConfig).

The backend (main.py) and the application's build (for the ranges of its devices) both
load a machine this way, so they see the same joints and devices.
"""

import re
import xml.etree.ElementTree as ET
from pathlib import Path

import expand_units
import io_config
from kinematics import Model
from physics_config import ConfigError, PhysicsConfig, free_parts, model_settings, read_yaml


class Machine:
    """`path`: the phy_model.yaml. Raises ConfigError on a mistake in it or in the URDF (a
    mismatch of the expanded units: the export was not at all joints 0).

    robot: the URDF's <robot> (expanded); urdf_path, urdf_dir; expand: its settings or None;
    report: lines on what the expansion did; model (kinematics.Model), scene, static_poses;
    config (PhysicsConfig); io (IoConfig); name: the robot's name."""

    def __init__(self, path, max_linear=0.05, max_angular=3.0):
        self.path = Path(path).resolve()
        data = read_yaml(self.path)
        m = model_settings(self.path, data)
        self.urdf_path, self.expand = m["urdf"], m["expand"]
        self.urdf_dir = self.urdf_path.parent
        try:
            self.robot = ET.parse(self.urdf_path).getroot()
        except ET.ParseError as e:
            raise ConfigError(f"{self.urdf_path}: {e}") from None
        self.report = []
        if self.expand:
            try:
                problems, self.report = expand_units.expand(self.robot, self.expand)
            except expand_units.ExpandError as e:
                raise ConfigError(f"{self.path}: model.expand: {e}") from None
            if problems:
                raise ConfigError(f"{self.path}: model.expand: the expanded units do not match the export "
                                  "(export with every joint at 0):\n  " + "\n  ".join(problems))
        self.name = self.robot.get("name") or self.urdf_path.stem
        free_parts(self.path, data, self.robot)
        self.model = Model(self.robot, max_linear, max_angular)
        self.scene = self.model.scene()
        self.static_poses = self.model.static_poses()
        self.config = PhysicsConfig(self.path, self.model, self.scene, data)
        self.io = io_config.IoConfig(self.path.with_name(io_config.FILE), self.config, self.model)

    def urdf_text(self):
        robot = self.robot
        ET.indent(robot, space="  ")
        return '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(robot, encoding="unicode")

    def group_of(self, name):
        """The unit a joint or part belongs to (its expand prefix without the trailing _ or
        -, e.g. u2), or None: a part of the machine as a whole."""
        if not self.expand:
            return None
        head, tail = self.expand["prefix"].split("{i}")
        m = re.match(re.escape(head) + r"(\d+)" + re.escape(tail), name)
        return (head + m.group(1) + tail).rstrip("_-") if m else None
