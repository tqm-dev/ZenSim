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
 * The messages between a node and the simulation backend over virtio (renode/SimVirtio.cs), and the queues they go
 * through. What they mean: sim_backend/device_emulation/sim_frontend_api.yaml; the backend's side is
 * sim_backend/device_emulation/virtio_link.py. Of one length, all little endian.
 */

#ifndef ZEN_SIM_VIRTIO_H_
#define ZEN_SIM_VIRTIO_H_

#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

/* Changes with any change below */
#define SIM_VIRTIO_VERSION 2U

enum sim_virtio_type {
	/* To the backend */
	SIM_VIRTIO_SESSION = 1,    /* w[0]: SIM_VIRTIO_VERSION, w[1]: how many SIM_VIRTIO_DEVICE follow */
	SIM_VIRTIO_DEVICE = 2,     /* kind, device_id, channel; w[0]: 0, or for a GPIO line on a virtio,gpio device
				    * the address of that: it takes and sends the messages of the line (flags: ACTIVE_LOW)
				    */
	SIM_VIRTIO_STEPPER = 3,    /* flags: ENABLED, POSITIVE; w[0]: count, w[1]: microstep, d[1]: interval ns */
	SIM_VIRTIO_PWM = 4,        /* d[0]: period ns, d[1]: pulse ns */
	SIM_VIRTIO_GPIO_OUTPUT = 5, /* flags: ACTIVE */
	/* To the node */
	SIM_VIRTIO_SESSION_OK = 16,
	SIM_VIRTIO_CLOSED = 17,    /* start again with a session message */
	SIM_VIRTIO_ERROR = 18,     /* w[0]: as an HTTP status; device_id, channel: of what was refused. Its text is in the
				    * backend's log
				    */
	SIM_VIRTIO_INPUT = 19,     /* kind (hall, gpio_input); flags: ACTIVE; w[0]: edges */
	SIM_VIRTIO_SAMPLE = 20,    /* kind (a motion sensor); flags: VALID; w[0]: count, w[1] on: the values */
	/* From the device to the backend: the node started again */
	SIM_VIRTIO_RESET = 32,
	/* From here on: for tests */
	SIM_VIRTIO_TEST = 64,
};

/* kind */
enum sim_virtio_kind {
	SIM_VIRTIO_KIND_STEPPER = 1,
	SIM_VIRTIO_KIND_SERVO = 2,
	SIM_VIRTIO_KIND_ESC = 3,
	SIM_VIRTIO_KIND_MOTOR = 4,
	SIM_VIRTIO_KIND_HALL = 5,
	SIM_VIRTIO_KIND_GPIO_INPUT = 6,
	SIM_VIRTIO_KIND_GPIO_OUTPUT = 7,
	SIM_VIRTIO_KIND_IMU = 8,           /* values: acceleration x y z, turn rate x y z */
	SIM_VIRTIO_KIND_OPTICAL_FLOW = 9,  /* values: distance, velocity x y */
	SIM_VIRTIO_KIND_MAGNETOMETER = 10, /* values: field x y z */
	SIM_VIRTIO_KIND_POSITION = 11,     /* values: place x y z */
	SIM_VIRTIO_KIND_ENCODER = 12,      /* values: position */
};

/* flags */
#define SIM_VIRTIO_ACTIVE   BIT(0)
#define SIM_VIRTIO_VALID    BIT(0)
#define SIM_VIRTIO_ENABLED  BIT(0)
#define SIM_VIRTIO_POSITIVE BIT(1)
#define SIM_VIRTIO_ACTIVE_LOW BIT(2)

struct sim_virtio_msg {
	uint8_t type;
	/* The device fills it in */
	uint8_t node;
	uint8_t kind;
	uint8_t flags;
	uint16_t device_id;
	/* -1: none (a motion sensor) */
	int16_t channel;
	union {
		uint32_t w[8];
		uint64_t d[4];
	};
};

BUILD_ASSERT(sizeof(struct sim_virtio_msg) == 40);

/* Messages on the way to the backend at most, and for the node before it takes them (more wait in the device) */
#define SIM_VIRTIO_QUEUE 32

/* Set the device up. Once, from a thread */
int sim_virtio_init(void);

/* The number of this node, from 1 */
int sim_virtio_node(void);

/* Send a message: -EAGAIN or -EBUSY when there is no room in time. From an interrupt: with K_NO_WAIT */
int sim_virtio_send(const struct sim_virtio_msg *msg, k_timeout_t timeout);

/* The next message of the backend: -EAGAIN or -ENOMSG when there is none in time. From one thread */
int sim_virtio_recv(struct sim_virtio_msg *msg, k_timeout_t timeout);

#endif /* ZEN_SIM_VIRTIO_H_ */
