/*
 * SPDX-License-Identifier: AGPL-3.0-or-later
 * Copyright (C) 2026 Takuma Hayashi
 *
 * This file is part of ZenSim.
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the GNU Affero
 * General Public License as published by the Free Software Foundation; either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
 * implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero General Public
 * License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License along with this program. If not, see
 * <https://www.gnu.org/licenses/>.
 */
/* Between the library's output drivers (sim_pwm.c, sim_stepper.c) and the link to the simulation backend (sim_link.c) */

#ifndef ZEN_SIM_LINK_H_
#define ZEN_SIM_LINK_H_

#include <stdint.h>

#include <zen/sim_virtio.h>
#include <zephyr/device.h>

/*
 * Send what is on a channel of the controller dev: m has the type, the flags and the values, and gets the rest here. Does
 * not wait, and may be called from an interrupt or with a spinlock: the driver keeps its own across the change of its
 * state and this call, so that the messages go in the order of the changes. 0 too when nothing is sent: outside a
 * session (each session starts with the state of all channels, sim_*_send()), or with nothing of the backend's on
 * the channel. -EBUSY: no room
 */
#ifdef CONFIG_ZEN_SIM_FRONTEND_LINK
int sim_link_send(const struct device *dev, uint32_t channel, struct sim_virtio_msg *m);
#else
static inline int sim_link_send(const struct device *dev, uint32_t channel, struct sim_virtio_msg *m)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(channel);
	ARG_UNUSED(m);
	return 0;
}
#endif

/* For the link, at the start of a session: send the state of a channel as it is now */
int sim_pwm_send(const struct device *dev, uint32_t channel);
int sim_stepper_send(const struct device *ctrl);

#endif /* ZEN_SIM_LINK_H_ */
