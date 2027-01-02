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

/* The node's two virtqueues to the simulation backend (include/zen/sim_virtio.h) */

#include <errno.h>

#include <zen/sim_virtio.h>
#include <zephyr/device.h>
#include <zephyr/drivers/virtio.h>
#include <zephyr/drivers/virtio/virtqueue.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>

LOG_MODULE_REGISTER(sim_virtio, CONFIG_ZEN_SIM_FRONTEND_LOG_LEVEL);

#define QUEUE_TO_BACKEND 0
#define QUEUE_TO_NODE    1
#define QUEUES           2

static const struct device *const virtio =
	DEVICE_DT_GET(DT_PARENT(DT_COMPAT_GET_ANY_STATUS_OKAY(zen_sim_virtio)));

/* What the device reads and writes, until it gives each back (the callbacks, in its interrupt) */
K_MEM_SLAB_DEFINE_STATIC(out, sizeof(struct sim_virtio_msg), SIM_VIRTIO_QUEUE, 8);
static struct sim_virtio_msg in[SIM_VIRTIO_QUEUE];
K_MSGQ_DEFINE(arrived, sizeof(struct sim_virtio_msg *), SIM_VIRTIO_QUEUE, 4);

static void on_sent(void *msg, uint32_t len)
{
	ARG_UNUSED(len);
	k_mem_slab_free(&out, msg);
}

static void on_arrived(void *msg, uint32_t len)
{
	ARG_UNUSED(len);
	/* As long as the queue of the device: there is room */
	(void)k_msgq_put(&arrived, &msg, K_NO_WAIT);
}

/* Give the device a buffer for a message */
static int offer(struct sim_virtio_msg *msg)
{
	struct virtq_buf buf = {.addr = msg, .len = sizeof(*msg)};

	return virtq_add_buffer_chain(virtio_get_virtqueue(virtio, QUEUE_TO_NODE), &buf, 1, 0, on_arrived,
				      msg, K_NO_WAIT);
}

static uint16_t queue_size(uint16_t queue, uint16_t max, void *opaque)
{
	ARG_UNUSED(queue);
	ARG_UNUSED(opaque);

	return MIN(max, SIM_VIRTIO_QUEUE);
}

int sim_virtio_init(void)
{
	int err;

	if (!device_is_ready(virtio)) {
		LOG_ERR("no virtio device");
		return -ENODEV;
	}
	err = virtio_commit_feature_bits(virtio);
	if (err == 0) {
		err = virtio_init_virtqueues(virtio, QUEUES, queue_size, NULL);
	}
	if (err != 0) {
		LOG_ERR("cannot set up the virtio device: %d", err);
		return err;
	}
	virtio_finalize_init(virtio);

	ARRAY_FOR_EACH_PTR(in, msg) {
		err = offer(msg);
		if (err != 0) {
			return err;
		}
	}
	virtio_notify_virtqueue(virtio, QUEUE_TO_NODE);

	return 0;
}

int sim_virtio_node(void)
{
	return (int)sys_read32((mem_addr_t)virtio_get_device_specific_config(virtio, NULL));
}

int sim_virtio_send(const struct sim_virtio_msg *msg, k_timeout_t timeout)
{
	struct virtq_buf buf = {.len = sizeof(*msg)};
	int err = k_mem_slab_alloc(&out, &buf.addr, timeout);

	if (err != 0) {
		return (err == -ENOMEM) ? -EBUSY : err;
	}
	*(struct sim_virtio_msg *)buf.addr = *msg;

	/* A buffer comes back after its descriptor: where there is a buffer, there is one of those */
	err = virtq_add_buffer_chain(virtio_get_virtqueue(virtio, QUEUE_TO_BACKEND), &buf, 1, 1, on_sent,
				     buf.addr, K_NO_WAIT);
	if (err != 0) {
		k_mem_slab_free(&out, buf.addr);
		return err;
	}
	virtio_notify_virtqueue(virtio, QUEUE_TO_BACKEND);

	return 0;
}

int sim_virtio_recv(struct sim_virtio_msg *msg, k_timeout_t timeout)
{
	struct sim_virtio_msg *from;
	int err = k_msgq_get(&arrived, &from, timeout);

	if (err != 0) {
		return err;
	}
	*msg = *from;

	err = offer(from);
	if (err != 0) {
		LOG_ERR("a buffer is lost: %d", err);
	}
	virtio_notify_virtqueue(virtio, QUEUE_TO_NODE);

	return 0;
}
