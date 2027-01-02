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

"""The address of what the Sim Frontend I/F moves, reads and senses (sim_frontend_api.yaml).

Each Zephyr node has peripherals of its own, and a device_id is one of them: a controller (GPIO, PWM, stepper), or a
sensor. It counts within the node, so those of two nodes may be the same. What is connected to a controller is on a
port of it: a GPIO pin, a PWM channel, a motor of a stepper controller, counted within the device. A motion sensor
has no ports. So the three together say which one it is, in the whole machine.

io_model.yaml calls them node, address (the device_id) and port."""

from typing import NamedTuple

# The type of the device that a port of each type is on
CONTROLLERS = {"stepper": "stepper", "servo": "pwm", "esc": "pwm", "motor": "pwm",
               "hall": "gpio", "gpio_input": "gpio", "gpio_output": "gpio"}


class Address(NamedTuple):
    node: int           # from 0
    device_id: int
    port: int = -1   # -1: the device itself, which has no ports

    def __str__(self):
        return f"node {self.node} {place(self.device_id, self.port)}"

    def as_written(self):
        """As io_model.yaml has it."""
        return f"node {self.node} address {self.device_id}" + (f" port {self.port}" if self.port >= 0 else "")


def place(device_id, port=-1):
    """Which one it is within its node, in words."""
    return f"device {device_id}" + (f" port {port}" if port >= 0 else "")


def check(device_id, port):
    """What is wrong with the two, as io_model.yaml's address and port, or None."""
    for name, v, what in (("address", device_id, "that of a device"), ("port", port, "one of the device")):
        if isinstance(v, bool) or not isinstance(v, int) or v < 0:
            return f"{name} must be {what}, an integer from 0, not {v!r}"
    return None
