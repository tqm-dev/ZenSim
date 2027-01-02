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
/*
 * Link to the simulation backend (sim_backend/device_emulation/sim_frontend_api.yaml), over the node's virtio device
 * (include/zen/sim_virtio.h), which says which node this is: no network is needed.
 *
 * The backend has the peripherals of each node apart: the node declares its devices when a session starts. The
 * zen,sim-backend node of the devicetree gives the device ids, which count within the node: nodes that run one build
 * have the same. The devices marked master-node-only (those of the machine as a whole) are left out on all but node 0.
 *
 * A device is one of Zephyr's peripherals, which the devicetree gives a device id: a GPIO, PWM or stepper
 * controller, or a sensor. What the application has on a controller (its zen,servo, zen,gpio-input ... nodes)
 * is on its channels (a PWM channel, a GPIO pin, a motor), and each message says which.
 *
 * - PWM and steppers: their drivers (sim_pwm.c, sim_stepper.c) send each change, when it is made.
 * - GPIO: the pins are on a virtio,gpio device, with Zephyr's own driver of it. It sends and takes their messages
 *   (renode/SimVirtio.cs); here they are only declared.
 * - Motion sensors (imu, optical_flow, magnetometer, position, encoder): each sample goes to the device of the
 *   sensor (sim_sensors.c), whose data-ready trigger tells the application, in the link thread.
 *
 * A session lasts until the backend closes it or is another one.
 */

#include <errno.h>

#include <zen/sim_sensors.h>
#include <zen/sim_virtio.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

#include "sim_link.h"

LOG_MODULE_REGISTER(sim_link, CONFIG_ZEN_SIM_FRONTEND_LOG_LEVEL);

#define LINK_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(zen_sim_backend)

#define NO_CHANNEL (-1)

/* What the node has: each on a channel of a controller, or a sensor */
struct link_dev {
	const char *name;
	enum sim_virtio_kind kind;
	/* The controller, or the sensor. A stepper: its zen,sim-stepper-ctrl */
	const struct device *dev;
	/* A GPIO line: the address of its virtio,gpio device */
	uintptr_t virtio_gpio;
	bool active_low;
	/* The peripheral it is on (a sensor: is), as the ordinal of its devicetree node */
	uint32_t ord;
	/* On a controller: which of its channels; NO_CHANNEL: a sensor */
	int32_t channel;
};

/* n: the devicetree node of what is on a channel, or of a sensor */

#define ON_PWM(n, k)                                                                               \
	{.name = DT_NODE_FULL_NAME(n),                                                             \
	 .kind = (k),                                                                              \
	 .dev = DEVICE_DT_GET(DT_PWMS_CTLR(n)),                                                    \
	 .ord = DT_DEP_ORD(DT_PWMS_CTLR(n)),                                                       \
	 .channel = DT_PWMS_CHANNEL(n)},
#define ON_GPIO(n, k)                                                                              \
	{.name = DT_NODE_FULL_NAME(n),                                                             \
	 .kind = (k),                                                                              \
	 .dev = DEVICE_DT_GET(DT_GPIO_CTLR(n, gpios)),                                             \
	 .virtio_gpio = COND_CODE_1(DT_NODE_HAS_COMPAT(DT_GPIO_CTLR(n, gpios), virtio_gpio),       \
				    (DT_REG_ADDR(DT_PARENT(DT_GPIO_CTLR(n, gpios)))), (0)),        \
	 .active_low = (DT_GPIO_FLAGS(n, gpios) & GPIO_ACTIVE_LOW) != 0,                           \
	 .ord = DT_DEP_ORD(DT_GPIO_CTLR(n, gpios)),                                                \
	 .channel = DT_GPIO_PIN(n, gpios)},
/* The motors of a stepper controller are the nodes in it */
#define ON_STEPPER(n)                                                                              \
	{.name = DT_NODE_FULL_NAME(n),                                                             \
	 .kind = SIM_VIRTIO_KIND_STEPPER,                                                          \
	 .dev = DEVICE_DT_GET(DT_PHANDLE(n, stepper_ctrl)),                                        \
	 .ord = DT_DEP_ORD(DT_PARENT(DT_PHANDLE(n, stepper_ctrl))),                                \
	 .channel = DT_NODE_CHILD_IDX(DT_PHANDLE(n, stepper_ctrl))},
#define SENSOR(n, k)                                                                               \
	{.name = DT_NODE_FULL_NAME(n),                                                             \
	 .kind = (k),                                                                              \
	 .dev = DEVICE_DT_GET(n),                                                                  \
	 .ord = DT_DEP_ORD(n),                                                                     \
	 .channel = NO_CHANNEL},

static const struct link_dev devs[] = {
	DT_FOREACH_STATUS_OKAY(zen_stepper, ON_STEPPER)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_servo, ON_PWM, SIM_VIRTIO_KIND_SERVO)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_esc, ON_PWM, SIM_VIRTIO_KIND_ESC)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_motor, ON_PWM, SIM_VIRTIO_KIND_MOTOR)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_hall_sensor, ON_GPIO, SIM_VIRTIO_KIND_HALL)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_gpio_input, ON_GPIO, SIM_VIRTIO_KIND_GPIO_INPUT)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_gpio_output, ON_GPIO, SIM_VIRTIO_KIND_GPIO_OUTPUT)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_sim_imu, SENSOR, SIM_VIRTIO_KIND_IMU)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_sim_optical_flow, SENSOR, SIM_VIRTIO_KIND_OPTICAL_FLOW)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_sim_magnetometer, SENSOR, SIM_VIRTIO_KIND_MAGNETOMETER)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_sim_position, SENSOR, SIM_VIRTIO_KIND_POSITION)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_sim_encoder, SENSOR, SIM_VIRTIO_KIND_ENCODER)
};

/* The peripherals that are devices of the backend: the children of zen,sim-backend */
struct link_peripheral {
	/* Its devicetree node's ordinal, as in link_dev */
	uint32_t ord;
	/* Device id, within the node */
	uint32_t id;
	/* Not on the other nodes */
	bool master_only;
};

#define PERIPHERAL(child) DT_PHANDLE(child, device)
#define IS_A(child, compat) DT_NODE_HAS_COMPAT(PERIPHERAL(child), compat)

#define PERIPHERAL_CHECK(child)                                                                    \
	BUILD_ASSERT(IS_A(child, zen_sim_pwm) || IS_A(child, virtio_gpio) ||                       \
			     IS_A(child, zen_sim_stepper_controller) || IS_A(child, zen_sim_imu) || \
			     IS_A(child, zen_sim_optical_flow) ||                                  \
			     IS_A(child, zen_sim_magnetometer) || IS_A(child, zen_sim_position) || \
			     IS_A(child, zen_sim_encoder),                                         \
		     DT_NODE_FULL_NAME(child) ": device must be a zen,sim-pwm, virtio,gpio, "      \
					      "zen,sim-stepper-controller, zen,sim-imu, "          \
					      "zen,sim-optical-flow, zen,sim-magnetometer, "       \
					      "zen,sim-position or zen,sim-encoder node");         \
	BUILD_ASSERT(DT_PROP(child, device_id) >= 0 && DT_PROP(child, device_id) <= UINT16_MAX,    \
		     DT_NODE_FULL_NAME(child) ": device-id must be from 0 to 65535");

#define LINK_PERIPHERAL(child)                                                                     \
	{.ord = DT_DEP_ORD(PERIPHERAL(child)),                                                     \
	 .id = DT_PROP(child, device_id),                                                          \
	 .master_only = DT_PROP(child, master_node_only)},

DT_FOREACH_CHILD_STATUS_OKAY(LINK_NODE, PERIPHERAL_CHECK)

static const struct link_peripheral peripherals[] = {
	DT_FOREACH_CHILD_STATUS_OKAY(LINK_NODE, LINK_PERIPHERAL)};

/* The peripheral of each of devs; NULL: the backend has none for it, or not on this node (init_devices) */
static const struct link_peripheral *on[ARRAY_SIZE(devs)];

static atomic_t in_session;

static struct sim_virtio_msg message(size_t i, enum sim_virtio_type type)
{
	return (struct sim_virtio_msg){.type = type,
				       .kind = devs[i].kind,
				       .device_id = (uint16_t)on[i]->id,
				       .channel = (int16_t)devs[i].channel};
}

int sim_link_send(const struct device *dev, uint32_t channel, struct sim_virtio_msg *m)
{
	if (atomic_get(&in_session) == 0) {
		return 0;
	}
	ARRAY_FOR_EACH(devs, i) {
		if ((devs[i].dev == dev) && (on[i] != NULL) && (devs[i].channel == (int32_t)channel)) {
			m->kind = devs[i].kind;
			m->device_id = (uint16_t)on[i]->id;
			m->channel = (int16_t)channel;
			return sim_virtio_send(m, K_NO_WAIT);
		}
	}

	return 0;
}

/* The backend's devices start from where the parts are and its outputs off: send where ours are */
static void send_outputs(void)
{
	ARRAY_FOR_EACH(devs, i) {
		int err;

		if (on[i] == NULL) {
			continue;
		}
		do {
			err = 0;
			if (IS_ENABLED(CONFIG_ZEN_SIM_STEPPER) && (devs[i].kind == SIM_VIRTIO_KIND_STEPPER)) {
				err = sim_stepper_send(devs[i].dev);
			} else if (IS_ENABLED(CONFIG_ZEN_SIM_PWM) &&
				   ((devs[i].kind == SIM_VIRTIO_KIND_SERVO) ||
				    (devs[i].kind == SIM_VIRTIO_KIND_ESC) ||
				    (devs[i].kind == SIM_VIRTIO_KIND_MOTOR))) {
				err = sim_pwm_send(devs[i].dev, (uint32_t)devs[i].channel);
			}
			if (err == -EBUSY) {
				k_sleep(K_TICKS(1));
			}
		} while (err == -EBUSY);
	}
}

/* A sample for the sensor's device */
static void take_sample(const struct sim_virtio_msg *m)
{
	const int32_t *values = (const int32_t *)&m->w[1];
	const int32_t count = (int32_t)m->w[0];

	ARRAY_FOR_EACH(devs, i) {
		const struct device *dev = devs[i].dev;

		if ((devs[i].kind != m->kind) || (on[i] == NULL) || (on[i]->id != m->device_id)) {
			continue;
		}
		if (!IS_ENABLED(CONFIG_ZEN_SIM_SENSORS)) {
			return;
		}
		switch (m->kind) {
		case SIM_VIRTIO_KIND_IMU:
			sim_imu_sample(dev, count, &values[0], &values[3]);
			return;
		case SIM_VIRTIO_KIND_OPTICAL_FLOW:
			sim_optical_flow_sample(dev, (m->flags & SIM_VIRTIO_VALID) != 0U, values[0], &values[1]);
			return;
		case SIM_VIRTIO_KIND_MAGNETOMETER:
			sim_magnetometer_sample(dev, values);
			return;
		case SIM_VIRTIO_KIND_POSITION:
			sim_position_sample(dev, values);
			return;
		case SIM_VIRTIO_KIND_ENCODER:
			sim_encoder_sample(dev, values[0]);
			return;
		default:
			break;
		}
	}
	LOG_WRN("a sample of kind %u for device %u, which is not one of this node", m->kind, m->device_id);
}

static int declare(void)
{
	struct sim_virtio_msg m = {.type = SIM_VIRTIO_SESSION, .w = {SIM_VIRTIO_VERSION}};
	int err;

	ARRAY_FOR_EACH(on, i) {
		m.w[1] += (on[i] != NULL) ? 1U : 0U;
	}
	err = sim_virtio_send(&m, K_FOREVER);
	ARRAY_FOR_EACH(devs, i) {
		if ((err != 0) || (on[i] == NULL)) {
			continue;
		}
		m = message(i, SIM_VIRTIO_DEVICE);
		m.flags = devs[i].active_low ? SIM_VIRTIO_ACTIVE_LOW : 0U;
		m.w[0] = (uint32_t)devs[i].virtio_gpio;
		err = sim_virtio_send(&m, K_FOREVER);
	}

	return err;
}

static int init_devices(void)
{
	int err = sim_virtio_init();
	int node;

	if (err != 0) {
		return err;
	}
	node = sim_virtio_node();
	ARRAY_FOR_EACH(devs, i) {
		const struct link_peripheral *is_on = NULL;

		ARRAY_FOR_EACH(peripherals, p) {
			if (peripherals[p].ord == devs[i].ord) {
				is_on = &peripherals[p];
			}
		}
		if (is_on == NULL) {
			LOG_WRN("%s: its controller has no device-id in the zen,sim-backend node", devs[i].name);
		} else if ((node != 0) && is_on->master_only) {
			LOG_INF("node %d: %s is not on this node", node, devs[i].name);
		} else {
			on[i] = is_on;
			if (devs[i].channel == NO_CHANNEL) {
				LOG_INF("node %d: %s is device %u", node, devs[i].name, is_on->id);
			} else {
				LOG_INF("node %d: %s is device %u channel %d", node, devs[i].name, is_on->id,
					devs[i].channel);
			}
		}
	}

	return 0;
}

static void link_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	struct sim_virtio_msg m;
	int err = init_devices();

	if (err == 0) {
		err = declare();
	}
	while (err == 0) {
		err = sim_virtio_recv(&m, K_FOREVER);
		if (err != 0) {
			break;
		}
		switch (m.type) {
		case SIM_VIRTIO_SESSION_OK:
			LOG_INF("node %d: session with the backend", sim_virtio_node());
			atomic_set(&in_session, 1);
			send_outputs();
			break;
		case SIM_VIRTIO_SAMPLE:
			take_sample(&m);
			break;
		case SIM_VIRTIO_ERROR:
			/* Of a session that it refuses, too: that is so until the build or the machine is another */
			LOG_ERR("backend: device %u channel %d: refused (%u), see its log", m.device_id, m.channel,
				m.w[0]);
			break;
		case SIM_VIRTIO_CLOSED:
			/* The next backend, or this one again, gets the node's devices anew */
			if (atomic_clear(&in_session) != 0) {
				LOG_WRN("session closed");
			}
			err = declare();
			break;
		default:
			LOG_WRN("unexpected message %u", m.type);
			break;
		}
	}
	LOG_ERR("no link to the backend: %d", err);
}

K_THREAD_DEFINE(sim_link, CONFIG_ZEN_SIM_FRONTEND_STACK_SIZE, link_thread, NULL, NULL, NULL,
		K_LOWEST_APPLICATION_THREAD_PRIO, 0, 0);
