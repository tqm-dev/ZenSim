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

/*
 * The node of the virtio test (run.sh): answers each message of drive.py, with the cycles of its clock.
 * w[0]: what to do, w[1]: a number, given back.
 */

#include <zen/sim_virtio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>

enum {
	DO_ECHO,
	DO_FILL,   /* send without the interrupt of the queue until there is no room; w[2] of the answer: how many went */
	DO_HOLD,   /* take no messages for w[2] ms */
	DO_REBOOT,
};

static void answer(const struct sim_virtio_msg *to, uint32_t value)
{
	struct sim_virtio_msg m = *to;

	m.w[2] = value;
	m.w[3] = k_cycle_get_32();
	if (sim_virtio_send(&m, K_FOREVER) != 0) {
		printk("FAIL send\n");
	}
}

int main(void)
{
	struct sim_virtio_msg m = {.type = SIM_VIRTIO_SESSION, .w = {SIM_VIRTIO_VERSION}};

	if (sim_virtio_init() != 0) {
		printk("FAIL init\n");
		return 0;
	}
	printk("node %d\n", sim_virtio_node());
	(void)sim_virtio_send(&m, K_FOREVER);

	while (sim_virtio_recv(&m, K_FOREVER) == 0) {
		uint32_t value = 0;

		if (m.type != SIM_VIRTIO_TEST) {
			printk("message %u\n", m.type);
			continue;
		}
		if (m.w[0] == DO_FILL) {
			struct sim_virtio_msg fill = {.type = SIM_VIRTIO_TEST + 1};
			unsigned int key = irq_lock();

			while (sim_virtio_send(&fill, K_NO_WAIT) == 0) {
				fill.w[1] = ++value;
			}
			irq_unlock(key);
		} else if (m.w[0] == DO_HOLD) {
			k_sleep(K_MSEC(m.w[2]));
		} else if (m.w[0] == DO_REBOOT) {
			sys_reboot(SYS_REBOOT_WARM);
		}
		answer(&m, value);
	}
	return 0;
}
