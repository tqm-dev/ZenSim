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

"""The machine's switches, as the person at the browser operates them: push buttons with a name, on
while held down.

A switch knows nothing of GPIO, and a GPIO input (devices.GpioInput) nothing of switches. What
joins them is the machine's wiring (io_model.yaml `switches.<name>.gpio_input`): when a switch goes on
or off, the panel calls `set_gpio` with the GPIO input it is wired to. The browser names the switch only.

A switch may be held by several holders at once (pages, the HTTP API): it is on while any holds it.
A holder that is gone (`release_all`) holds nothing.

Threads: requests from the event loop and FastAPI's thread pool, and the simulation thread (`states`),
share the panel under its lock. `set_gpio` is called with the lock held, so that the GPIO sees the
changes in their order; it must not call the panel.
"""

import threading


class SwitchError(ValueError):
    """A refused request."""


class Switch:
    def __init__(self, name, spec):
        self.name = name
        self.label = spec["label"]
        self.key = spec["key"]
        self.gpio = spec["gpio_input"]
        self.holders = set()

    @property
    def on(self):
        return bool(self.holders)


class SwitchPanel:
    def __init__(self, specs, set_gpio):
        """`specs`: {name: {"label", "key", "gpio_input"}} (io_config.IoConfig.switches);
        `set_gpio(device_id, on)`: turns a GPIO input on or off (devices.DeviceHub.set_gpio)."""
        self.switches = {name: Switch(name, s) for name, s in specs.items()}
        self.set_gpio = set_gpio
        self.lock = threading.Lock()

    def scene(self):
        """What a page needs to show the switches."""
        return [{"name": s.name, "label": s.label, "key": s.key} for s in self.switches.values()]

    def set(self, name, on, holder):
        """`holder` (any hashable) holds the switch on, or lets it go. Returns whether it is on."""
        if not isinstance(name, str) or name not in self.switches:
            raise SwitchError(f"no switch {name!r}: {', '.join(self.switches) or 'none (io_model.yaml has no switches)'}")
        if not isinstance(on, bool):
            raise SwitchError(f"on must be true or false, not {on!r}")
        with self.lock:
            return self._set(self.switches[name], on, holder)

    def release_all(self, holder):
        with self.lock:
            for s in self.switches.values():
                self._set(s, False, holder)

    def states(self):
        """{name: on}"""
        with self.lock:
            return {name: s.on for name, s in self.switches.items()}

    def _set(self, switch, on, holder):
        before = switch.on
        (switch.holders.add if on else switch.holders.discard)(holder)
        if switch.on != before:
            self.set_gpio(switch.gpio, switch.on)
        return switch.on
