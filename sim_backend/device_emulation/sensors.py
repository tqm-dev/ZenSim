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

"""The machine's sensors that watch the items: parts of the model (components of the CAD design)
that detect an item by its contact or its distance in the physics world.

io_model.yaml `sensors` (types contact and proximity) says of each which part it is, what it detects and when (io_config).
A sensor knows nothing of GPIO, as a switch (switches.py) does not: when it goes on or off the
array calls `set_gpio` with the GPIO input it is wired to.

  contact     on while an item pushes the part with `min_force` or more. Every substep counts, so
              a bounce shorter than a physics step is not missed
  proximity   on while an item's surface is within `range` of the part's

It stays on until `hold` after the last step that detected something: a short hit lasts long
enough for the application to see, and a chattering contact is one detection.

`after_step` is called by the simulation thread, under its lock; `states` from any thread. The
sensors run on simulated time.
"""

import threading


class Sensor:
    def __init__(self, name, spec):
        self.name = name
        self.spec = spec
        self.on = False
        self.count = 0      # how many times it went on
        self.last = None    # simulated time of the last step that detected something


class SensorArray:
    def __init__(self, specs, physics, set_gpio):
        """`specs`: {name: settings} (io_config.IoConfig.item_sensors); `set_gpio(device_id,
        on)`: turns a GPIO input on or off (devices.DeviceHub.set_gpio)."""
        self.sensors = {name: Sensor(name, s) for name, s in specs.items()}
        self.physics = physics
        self.set_gpio = set_gpio
        self.lock = threading.Lock()
        contact = {s["part"] for s in specs.values() if s["type"] == "contact"}
        if contact:
            physics.watch_contacts(contact)

    def _detects(self, s):
        if s["type"] == "contact":
            forces = self.physics.contact_forces
            return any(forces.get((s["part"], kind), 0.0) >= s["min_force"] for kind in s["detects"])
        return self.physics.items_within(s["part"], s["detects"], s["range"])

    def after_step(self, t):
        """Look at the step that ended at the simulated time `t`."""
        changed = []
        with self.lock:
            for sensor in self.sensors.values():
                if self._detects(sensor.spec):
                    sensor.last = t
                    on = True
                else:  # (1e-9: the times are sums of steps)
                    on = sensor.on and t - sensor.last < sensor.spec["hold"] - 1e-9
                if on != sensor.on:
                    sensor.on = on
                    sensor.count += on
                    changed.append((sensor.spec["gpio_input"], on))
        for gpio, on in changed:
            self.set_gpio(gpio, on)

    def states(self):
        """{name: {"on", "count"}}: count: how many times it went on."""
        with self.lock:
            return {name: {"on": s.on, "count": s.count} for name, s in self.sensors.items()}
