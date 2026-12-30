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

"""The machine's lamps, as the browser shows them: lit while the GPIO output each is wired to is active.

A lamp knows nothing of GPIO, and a GPIO output (devices.GpioOutput) nothing of lamps. What joins them is
the machine's wiring (io_model.yaml `lamps.<name>.gpio_output`). The browser gets the names only.
"""


class LampPanel:
    def __init__(self, specs, gpio_output):
        """`specs`: {name: {"label", "gpio_output"}} (io_config.IoConfig.lamps); `gpio_output(device_id)`:
        whether a GPIO output is active (devices.DeviceHub.gpio_output)."""
        self.specs = specs
        self.gpio_output = gpio_output

    def scene(self):
        """What a page needs to show the lamps."""
        return [{"name": name, "label": s["label"]} for name, s in self.specs.items()]

    def states(self):
        """{name: lit}"""
        return {name: self.gpio_output(s["gpio_output"]) for name, s in self.specs.items()}
