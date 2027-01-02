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
 * Link to the simulation backend (sim_backend/device_emulation/sim_frontend_api.yaml, /abstract_device/ws).
 *
 * One WebSocket to the backend, which has the peripherals of each node apart: the node says which node
 * it is and declares its devices in a session message, and the session lasts as long as the connection.
 * The zen,sim-backend node of the devicetree gives the device ids, which count within the node: nodes that
 * run one build have the same. Which node this is comes from the last octet of its IPv4 address (the
 * node id). The devices marked master-node-only (those of the machine as a whole) are left out on all
 * but node 1.
 *
 * A device is one of Zephyr's peripherals, which the devicetree gives a device id: a GPIO, PWM or stepper
 * controller, or a sensor. What the application has on a controller (its zen,servo, zen,gpio-input ... nodes)
 * is on its channels (a PWM channel, a GPIO pin, a motor), and each message says which.
 *
 * - Stepper motors: what the fake drivers were told, as the backend's abstract stepper (enabled,
 *   direction, micro-step, the count of pulses on the step line and the time between them). Sent
 *   only when one changes, as sim_frontend tells; while a motor moves at a constant interval the
 *   backend counts the pulses from the time itself.
 * - Servos: the period and pulse width of the signal the application sets on the fake PWM, in
 *   nanoseconds, when one changes.
 * - ESCs (a brushless motor's) and motors (a DC motor's driver): as the servos; of the signals
 *   waiting to be sent, only the last.
 * - GPIO outputs: the level the application sets (gpio-emul calls a callback on each change of
 *   an output pin), as active or not.
 * - Hall sensors and GPIO inputs: each hall or gpio_input message sets the level of the GPIO input
 *   (gpio-emul), as the sensor or the switch would: the application gets its interrupt callbacks
 *   as from it.
 *
 * - Motion sensors (imu, optical_flow, magnetometer, position, encoder): each sample goes to the device of the sensor (sim_sensors.c),
 *   whose data-ready trigger tells the application, in the link thread.
 *
 * Threads: the link thread connects and reads the backend's messages; the sender thread sends the
 * updates queued by the observers. A mutex keeps their sends apart (a pong from the link thread).
 */

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <zen/sim_frontend.h>
#include <zen/sim_sensors.h>
#include <zephyr/data/json.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/socket.h>
#include <zephyr/net/websocket.h>

LOG_MODULE_REGISTER(sim_link, CONFIG_ZEN_SIM_FRONTEND_LOG_LEVEL);

#define LINK_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(zen_sim_backend)

#define WS_PATH    "/abstract_device/ws"
/* Time for the handshake and for the answer to the session message */
#define RESPONSE_MS 2000
/* Time to send one message */
#define SEND_MS    1000
/* Before trying again after the backend could not be reached */
#define RETRY_MS   1000

/* What the node has: each on a channel of a controller, or a sensor */

enum link_type {
	LINK_STEPPER,
	LINK_SERVO,
	LINK_ESC,
	LINK_MOTOR,
	LINK_HALL,
	LINK_GPIO_IN,
	LINK_IMU,
	LINK_FLOW,
	LINK_MAG,
	LINK_POSITION,
	LINK_ENCODER,
	LINK_GPIO_OUT,
};

/* The types of the backend's channels and sensors. An input's is also the message that sets its level
 * (BE to FE)
 */
static const char *const type_names[] = {
	[LINK_STEPPER] = "stepper",
	[LINK_SERVO] = "servo",
	[LINK_ESC] = "esc",
	[LINK_MOTOR] = "motor",
	[LINK_HALL] = "hall",
	[LINK_GPIO_IN] = "gpio_input",
	[LINK_IMU] = "imu",
	[LINK_FLOW] = "optical_flow",
	[LINK_MAG] = "magnetometer",
	[LINK_POSITION] = "position",
	[LINK_ENCODER] = "encoder",
	[LINK_GPIO_OUT] = "gpio_output",
};

struct link_dev {
	const char *name;
	enum link_type type;
	/* Stepper */
	const struct device *driver;
	const struct device *ctrl;
	/* Servo, ESC or motor, and the cycles per second of its PWM (the fake PWM's frequency) */
	struct pwm_dt_spec pwm;
	uint64_t pwm_hz;
	/* Hall sensor, GPIO input or GPIO output */
	struct gpio_dt_spec gpio;
	/* Motion sensor */
	const struct device *sensor;
	/* The peripheral it is on (a sensor: is), as the ordinal of its devicetree node */
	uint32_t ord;
	/* On a controller: which of its channels; NO_CHANNEL: a sensor */
	int32_t channel;
};

#define NO_CHANNEL (-1)

/* n: the devicetree node of what is on a channel, or of a sensor */

#define ON_PWM(n, kind)                                                                            \
	{.name = DT_NODE_FULL_NAME(n),                                                             \
	 .type = (kind),                                                                           \
	 .pwm = PWM_DT_SPEC_GET(n),                                                                \
	 .pwm_hz = DT_PROP_OR(DT_PWMS_CTLR(n), frequency, 0),                                      \
	 .ord = DT_DEP_ORD(DT_PWMS_CTLR(n)),                                                       \
	 .channel = DT_PWMS_CHANNEL(n)},
#define ON_GPIO(n, kind)                                                                           \
	{.name = DT_NODE_FULL_NAME(n),                                                             \
	 .type = (kind),                                                                           \
	 .gpio = GPIO_DT_SPEC_GET(n, gpios),                                                       \
	 .ord = DT_DEP_ORD(DT_GPIO_CTLR(n, gpios)),                                                \
	 .channel = DT_GPIO_PIN(n, gpios)},
/* The motors of a stepper controller are the nodes in it */
#define ON_STEPPER(n)                                                                              \
	{.name = DT_NODE_FULL_NAME(n),                                                             \
	 .type = LINK_STEPPER,                                                                     \
	 .driver = DEVICE_DT_GET(DT_PHANDLE(n, stepper_driver)),                                   \
	 .ctrl = DEVICE_DT_GET(DT_PHANDLE(n, stepper_ctrl)),                                       \
	 .ord = DT_DEP_ORD(DT_PARENT(DT_PHANDLE(n, stepper_ctrl))),                                \
	 .channel = DT_NODE_CHILD_IDX(DT_PHANDLE(n, stepper_ctrl))},
#define SENSOR(n, kind)                                                                            \
	{.name = DT_NODE_FULL_NAME(n),                                                             \
	 .type = (kind),                                                                           \
	 .sensor = DEVICE_DT_GET(n),                                                               \
	 .ord = DT_DEP_ORD(n),                                                                     \
	 .channel = NO_CHANNEL},

static const struct link_dev devs[] = {
	DT_FOREACH_STATUS_OKAY(zen_stepper, ON_STEPPER)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_servo, ON_PWM, LINK_SERVO)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_esc, ON_PWM, LINK_ESC)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_motor, ON_PWM, LINK_MOTOR)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_hall_sensor, ON_GPIO, LINK_HALL)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_gpio_input, ON_GPIO, LINK_GPIO_IN)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_gpio_output, ON_GPIO, LINK_GPIO_OUT)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_sim_imu, SENSOR, LINK_IMU)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_sim_optical_flow, SENSOR, LINK_FLOW)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_sim_magnetometer, SENSOR, LINK_MAG)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_sim_position, SENSOR, LINK_POSITION)
	DT_FOREACH_STATUS_OKAY_VARGS(zen_sim_encoder, SENSOR, LINK_ENCODER)
};

/* The peripherals that are devices of the backend: the children of zen,sim-backend */
struct link_peripheral {
	const char *name;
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
	BUILD_ASSERT(IS_A(child, zephyr_fake_pwm) || IS_A(child, zephyr_gpio_emul) ||              \
			     IS_A(child, zen_sim_stepper_controller) || IS_A(child, zen_sim_imu) ||   \
			     IS_A(child, zen_sim_optical_flow) ||                                  \
			     IS_A(child, zen_sim_magnetometer) || IS_A(child, zen_sim_position) || \
			     IS_A(child, zen_sim_encoder),                                         \
		     DT_NODE_FULL_NAME(child) ": device must be a zephyr,fake-pwm, zephyr,gpio-emul, "     \
					      "zen,sim-stepper-controller, zen,sim-imu, "          \
					      "zen,sim-optical-flow, zen,sim-magnetometer, "       \
					      "zen,sim-position or zen,sim-encoder node");         \
	BUILD_ASSERT(DT_PROP(child, device_id) >= 0,                                               \
		     DT_NODE_FULL_NAME(child) ": device-id must be from 0");

#define LINK_PERIPHERAL(child)                                                                     \
	{.name = DT_NODE_FULL_NAME(PERIPHERAL(child)),                                             \
	 .ord = DT_DEP_ORD(PERIPHERAL(child)),                                                     \
	 .id = DT_PROP(child, device_id),                                                          \
	 .master_only = DT_PROP(child, master_node_only)},

DT_FOREACH_CHILD_STATUS_OKAY(LINK_NODE, PERIPHERAL_CHECK)

static const struct link_peripheral peripherals[] = {
	DT_FOREACH_CHILD_STATUS_OKAY(LINK_NODE, LINK_PERIPHERAL)};

/* The peripheral of each of devs; NULL: the backend has none for it (init_devices) */
static const struct link_peripheral *on[ARRAY_SIZE(devs)];

/* Which node this is, from 1 */
static int node;

static uint32_t device_id(size_t i)
{
	return on[i]->id;
}

/* The type of the device that devs[i] is, or is on */
static const char *device_type(size_t i)
{
	switch (devs[i].type) {
	case LINK_SERVO:
	case LINK_ESC:
	case LINK_MOTOR:
		return "pwm";
	case LINK_HALL:
	case LINK_GPIO_IN:
	case LINK_GPIO_OUT:
		return "gpio";
	default:
		return type_names[devs[i].type];
	}
}

/* The device is one of this node's */
static bool is_mine(size_t i)
{
	return (on[i] != NULL) && ((node == 1) || !on[i]->master_only);
}

/* The connection: the WebSocket while a session is current, else -1. Its lock also keeps the
 * sends of the two threads apart.
 */
static K_MUTEX_DEFINE(ws_lock);
static int ws_sock = -1;

static int ws_send(int sock, const char *text)
{
	int ret = websocket_send_msg(sock, (const uint8_t *)text, strlen(text),
				     WEBSOCKET_OPCODE_DATA_TEXT, true, true, SEND_MS);

	return (ret < 0) ? ret : 0;
}

/*
 * The state of an output device at one time. The backend counts a stepper's pulses since its last
 * count with the settings (enabled, direction, micro-step) of that last message: so each change of
 * the settings goes as a snapshot of its own, in the order they were taken. Snapshots between two
 * changes only move the count on: of those, only the last one waiting is kept. So with an ESC's or a
 * motor's signal. Each change of a servo's signal or a GPIO output goes, in order.
 */
struct settings {
	uint16_t microstep;
	bool enabled;
	bool positive;
};

struct snap {
	/* Stepper */
	uint32_t pulses;
	uint64_t interval_ns; /* 0: no pulses */
	struct settings set;
	/* Servo, ESC, motor */
	uint64_t period_ns;
	uint64_t pulse_ns;
	/* GPIO output */
	bool active;
	uint8_t dev;
	/* A stepper's settings are those of the snapshot before it: a later one may take its place */
	bool same;
};

/* Protects the queue and sent */
static K_MUTEX_DEFINE(snap_lock);
static K_CONDVAR_DEFINE(snap_ready);
static struct snap queue[CONFIG_ZEN_SIM_FRONTEND_QUEUE_SIZE];
static size_t queue_head;
static size_t queue_len;
/* The last snapshot of each device queued to be sent */
static struct {
	struct snap s;
	bool known;
} sent[ARRAY_SIZE(devs)];
static bool lost;

static bool is_pwm(size_t i)
{
	return (devs[i].type == LINK_SERVO) || (devs[i].type == LINK_ESC) ||
	       (devs[i].type == LINK_MOTOR);
}

/* Of the signals waiting to be sent, only the last counts */
static bool last_counts(size_t i)
{
	return (devs[i].type == LINK_ESC) || (devs[i].type == LINK_MOTOR);
}

static bool same_settings(const struct settings *a, const struct settings *b)
{
	return (a->microstep == b->microstep) && (a->enabled == b->enabled) &&
	       (a->positive == b->positive);
}

/* The last snapshot of device dev waiting in the queue, or NULL */
static struct snap *queued_last(uint8_t dev)
{
	for (size_t k = queue_len; k > 0U; k--) {
		struct snap *s = &queue[(queue_head + k - 1U) % ARRAY_SIZE(queue)];

		if (s->dev == dev) {
			return s;
		}
	}

	return NULL;
}

/* Nothing the backend would see differently from s. A stepper: the same settings and interval,
 * and while stopped the same count (while it moves the count runs on as the backend counts it).
 * A GPIO output: the same level.
 */
static bool same_as_sent(const struct snap *s)
{
	const struct snap *p = &sent[s->dev].s;

	if (!sent[s->dev].known) {
		return false;
	}
	if (devs[s->dev].type == LINK_GPIO_OUT) {
		return s->active == p->active;
	}
	if (is_pwm(s->dev)) {
		return (s->period_ns == p->period_ns) && (s->pulse_ns == p->pulse_ns);
	}

	return same_settings(&s->set, &p->set) && (s->interval_ns == p->interval_ns) &&
	       ((s->interval_ns != 0U) || (s->pulses == p->pulses));
}

/* The state of output device i now */
static int take_snapshot(size_t i, struct snap *s)
{
	*s = (struct snap){.dev = (uint8_t)i};

	/* Without gpio-emul there are no GPIO devices (PERIPHERAL_CHECK) */
	if (IS_ENABLED(CONFIG_GPIO_EMUL) && (devs[i].type == LINK_GPIO_OUT)) {
		const struct gpio_dt_spec *g = &devs[i].gpio;
		gpio_flags_t flags = 0;
		int level;

		/* A pin the application has not made an output yet drives nothing */
		if ((gpio_emul_flags_get(g->port, g->pin, &flags) != 0) ||
		    ((flags & GPIO_OUTPUT) == 0U)) {
			return 0;
		}
		level = gpio_emul_output_get(g->port, g->pin);
		if (level < 0) {
			return level;
		}
		s->active = (level != 0) != ((g->dt_flags & GPIO_ACTIVE_LOW) != 0U);
		return 0;
	}

	if (is_pwm(i)) {
		const struct pwm_dt_spec *p = &devs[i].pwm;
		struct sim_frontend_pwm pwm;
		/* Not from the driver: an observer must not call the fakes */
		int err = sim_frontend_get_pwm(p->dev, p->channel, &pwm);

		if (err != 0) {
			return err;
		}
		s->period_ns = (uint64_t)pwm.period_cycles * NSEC_PER_SEC / devs[i].pwm_hz;
		s->pulse_ns = (uint64_t)pwm.pulse_cycles * NSEC_PER_SEC / devs[i].pwm_hz;
		return 0;
	}

	struct sim_frontend_driver driver;
	struct sim_frontend_ctrl ctrl;

	if ((sim_frontend_get_driver(devs[i].driver, &driver) != 0) ||
	    (sim_frontend_get_ctrl(devs[i].ctrl, &ctrl) != 0)) {
		return -EINVAL;
	}
	s->pulses = ctrl.pulses;
	s->interval_ns = ctrl.moving ? ctrl.microstep_interval_ns : 0U;
	s->set = (struct settings){
		.microstep = (uint16_t)driver.micro_step_res,
		.enabled = driver.enabled,
		.positive = (ctrl.direction > 0),
	};

	return 0;
}

/* Queue the state of output device i if it changed; with force, even if not */
static void queue_snapshot(size_t i, bool force)
{
	struct snap s;
	struct snap *last;

	k_mutex_lock(&snap_lock, K_FOREVER);

	if (take_snapshot(i, &s) != 0) {
		LOG_ERR("%s: cannot read its state", devs[i].name);
		goto out;
	}
	if (is_pwm(i) && (s.period_ns == 0U)) {
		/* No signal yet: the application has not set one */
		goto out;
	}
	if (!force && same_as_sent(&s)) {
		goto out;
	}
	s.same = (devs[i].type == LINK_STEPPER) && sent[i].known &&
		 same_settings(&s.set, &sent[i].s.set);
	sent[i].s = s;
	sent[i].known = true;

	last = queued_last(s.dev);
	if ((last != NULL) && ((s.same && last->same) || last_counts(i))) {
		/* Neither is a change: the count only moved on. Or the last signal counts */
		*last = s;
	} else if (queue_len < ARRAY_SIZE(queue)) {
		queue[(queue_head + queue_len) % ARRAY_SIZE(queue)] = s;
		queue_len++;
		k_condvar_signal(&snap_ready);
	} else if (!lost) {
		lost = true;
		LOG_ERR("queue full: a change of %s is lost, the backend is off", devs[i].name);
	}

out:
	k_mutex_unlock(&snap_lock);
}

static bool is_output(size_t i)
{
	return ((devs[i].type == LINK_STEPPER) || is_pwm(i) || (devs[i].type == LINK_GPIO_OUT)) &&
	       is_mine(i);
}

static void queue_outputs(bool force)
{
	ARRAY_FOR_EACH(devs, i) {
		if (is_output(i)) {
			queue_snapshot(i, force);
		}
	}
}

/* Observer of the fake stepper drivers and the fake PWM (which channel changed it does not say:
 * every servo, ESC and motor on the device is looked at, the unchanged ones are not sent)
 */
static void on_change(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	ARRAY_FOR_EACH(devs, i) {
		if (!is_mine(i)) {
			continue;
		}
		if (((devs[i].type == LINK_STEPPER) &&
		     ((devs[i].driver == dev) || (devs[i].ctrl == dev))) ||
		    (is_pwm(i) && (devs[i].pwm.dev == dev))) {
			queue_snapshot(i, false);
		}
	}
}

/* GPIO outputs: gpio-emul calls these when the application sets an output pin */

static struct gpio_callback out_cbs[ARRAY_SIZE(devs)];

static void outputs_changed(struct k_work *work)
{
	ARG_UNUSED(work);

	ARRAY_FOR_EACH(devs, i) {
		if ((devs[i].type == LINK_GPIO_OUT) && is_mine(i)) {
			queue_snapshot(i, false);
		}
	}
}

static K_WORK_DEFINE(outputs_work, outputs_changed);

static void on_output(const struct device *port, struct gpio_callback *cb, gpio_port_pins_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(pins);

	if (k_is_in_isr()) {
		/* The queue's lock is a mutex: from a thread, later (a short pulse may be lost) */
		k_work_submit(&outputs_work);
	} else {
		queue_snapshot((size_t)(cb - out_cbs), false);
	}
}

/* Messages to the backend */

static int format_session(char *buf, size_t size)
{
	const char *sep = "";
	size_t n = snprintk(buf, size, "{\"type\":\"session\",\"node\":%d,\"devices\":[", node);

	ARRAY_FOR_EACH(peripherals, p) {
		const char *end = NULL;

		ARRAY_FOR_EACH(devs, i) {
			if ((on[i] != &peripherals[p]) || !is_mine(i)) {
				continue;
			}
			if (end == NULL) {
				n += snprintk(buf + n, size - MIN(n, size),
					      "%s{\"device_id\":%u,\"type\":\"%s\"", sep,
					      device_id(i), device_type(i));
				sep = ",";
			}
			if (devs[i].channel == NO_CHANNEL) {
				end = "}";
				continue;
			}
			n += snprintk(buf + n, size - MIN(n, size),
				      "%s{\"channel\":%d,\"type\":\"%s\"}",
				      (end == NULL) ? ",\"channels\":[" : ",", devs[i].channel,
				      type_names[devs[i].type]);
			end = "]}";
		}
		if (end != NULL) {
			n += snprintk(buf + n, size - MIN(n, size), "%s", end);
		}
	}
	n += snprintk(buf + n, size - MIN(n, size), "]}");

	return (n < size) ? 0 : -ENOMEM;
}

static void format_snapshot(char *buf, size_t size, const struct snap *s)
{
	if (devs[s->dev].type == LINK_GPIO_OUT) {
		snprintk(buf, size, "{\"type\":\"gpio_output\",\"device_id\":%u,\"channel\":%d,\"active\":%s}",
			 device_id(s->dev), devs[s->dev].channel, s->active ? "true" : "false");
		return;
	}
	if (is_pwm(s->dev)) {
		snprintk(buf, size,
			 "{\"type\":\"pwm\",\"device_id\":%u,\"channel\":%d,\"period_ns\":%llu,"
			 "\"pulse_ns\":%llu}",
			 device_id(s->dev), devs[s->dev].channel, (unsigned long long)s->period_ns,
			 (unsigned long long)s->pulse_ns);
		return;
	}

	snprintk(buf, size,
		 "{\"type\":\"stepper\",\"device_id\":%u,\"channel\":%d,\"enabled\":%s,"
		 "\"direction\":\"%s\",\"microstep\":%u,\"step\":{\"count\":%u,\"interval_ns\":%llu}}",
		 device_id(s->dev), devs[s->dev].channel, s->set.enabled ? "true" : "false",
		 s->set.positive ? "positive" : "negative", s->set.microstep, s->pulses,
		 (unsigned long long)s->interval_ns);
}

/* The longest text of a snapshot (format_snapshot), and how many go in one message at most */
#define SNAP_TEXT 200
#define SEND_MANY 4

/* The sender thread: the queued snapshots, those waiting together in one message (an array), while a
 * session is current (a new session sends every output again, so what goes without one is not missed)
 */
static void sender_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		static struct snap s[SEND_MANY];
		static char text[(SEND_MANY * (SNAP_TEXT + 1)) + 2];
		size_t many = 0U;
		size_t n = 0U;
		int err = 0;

		k_mutex_lock(&snap_lock, K_FOREVER);
		while (queue_len == 0U) {
			(void)k_condvar_wait(&snap_ready, &snap_lock, K_FOREVER);
		}
		while ((queue_len > 0U) && (many < ARRAY_SIZE(s))) {
			s[many] = queue[queue_head];
			many++;
			queue_head = (queue_head + 1U) % ARRAY_SIZE(queue);
			queue_len--;
		}
		k_mutex_unlock(&snap_lock);

		for (size_t k = 0U; k < many; k++) {
			if (many > 1U) {
				text[n++] = (k == 0U) ? '[' : ',';
			}
			format_snapshot(&text[n], SNAP_TEXT, &s[k]);
			n += strlen(&text[n]);
		}
		if (many > 1U) {
			text[n++] = ']';
			text[n] = '\0';
		}

		k_mutex_lock(&ws_lock, K_FOREVER);
		if (ws_sock >= 0) {
			err = ws_send(ws_sock, text);
		}
		k_mutex_unlock(&ws_lock);

		if (err != 0) {
			/* The link thread sees the connection go and connects again */
			LOG_WRN("%s: not sent (%d)", devs[s[0].dev].name, err);
		} else {
			LOG_DBG("%s", text);
		}
	}
}

K_THREAD_DEFINE(sim_link_sender, CONFIG_ZEN_SIM_FRONTEND_STACK_SIZE, sender_thread, NULL, NULL,
		NULL, K_LOWEST_APPLICATION_THREAD_PRIO, 0, SYS_FOREVER_MS);

/* Messages from the backend */

struct be_msg {
	const char *type;
	const char *session;
	int32_t keepalive_ms;
	int32_t device_id;
	int32_t channel;
	bool active;
	int32_t edges;
	const char *reason;
	const char *detail;
	/* Motion sensors: samples since the start of the session, and the values in millionths */
	int32_t count;
	int32_t accel[3];
	size_t accel_len;
	int32_t gyro[3];
	size_t gyro_len;
	bool valid;
	int32_t distance;
	int32_t velocity[2];
	size_t velocity_len;
	int32_t field[3];
	size_t field_len;
	int32_t place[3];
	size_t place_len;
	int32_t position;
};

static const struct json_obj_descr be_msg_descr[] = {
	JSON_OBJ_DESCR_PRIM(struct be_msg, type, JSON_TOK_STRING),
	JSON_OBJ_DESCR_PRIM(struct be_msg, session, JSON_TOK_STRING),
	JSON_OBJ_DESCR_PRIM(struct be_msg, keepalive_ms, JSON_TOK_NUMBER),
	JSON_OBJ_DESCR_PRIM(struct be_msg, device_id, JSON_TOK_NUMBER),
	JSON_OBJ_DESCR_PRIM(struct be_msg, channel, JSON_TOK_NUMBER),
	JSON_OBJ_DESCR_PRIM(struct be_msg, active, JSON_TOK_TRUE),
	JSON_OBJ_DESCR_PRIM(struct be_msg, edges, JSON_TOK_NUMBER),
	JSON_OBJ_DESCR_PRIM(struct be_msg, reason, JSON_TOK_STRING),
	JSON_OBJ_DESCR_PRIM(struct be_msg, detail, JSON_TOK_STRING),
	JSON_OBJ_DESCR_PRIM(struct be_msg, count, JSON_TOK_NUMBER),
	JSON_OBJ_DESCR_ARRAY(struct be_msg, accel, 3, accel_len, JSON_TOK_NUMBER),
	JSON_OBJ_DESCR_ARRAY(struct be_msg, gyro, 3, gyro_len, JSON_TOK_NUMBER),
	JSON_OBJ_DESCR_PRIM(struct be_msg, valid, JSON_TOK_TRUE),
	JSON_OBJ_DESCR_PRIM(struct be_msg, distance, JSON_TOK_NUMBER),
	JSON_OBJ_DESCR_ARRAY(struct be_msg, velocity, 2, velocity_len, JSON_TOK_NUMBER),
	JSON_OBJ_DESCR_ARRAY(struct be_msg, field, 3, field_len, JSON_TOK_NUMBER),
	JSON_OBJ_DESCR_ARRAY(struct be_msg, place, 3, place_len, JSON_TOK_NUMBER),
	JSON_OBJ_DESCR_PRIM(struct be_msg, position, JSON_TOK_NUMBER),
};

#define HAS(field_index) BIT(field_index)
enum {
	F_TYPE,
	F_SESSION,
	F_KEEPALIVE,
	F_DEVICE_ID,
	F_CHANNEL,
	F_ACTIVE,
	F_EDGES,
	F_REASON,
	F_DETAIL,
	F_COUNT,
	F_ACCEL,
	F_GYRO,
	F_VALID,
	F_DISTANCE,
	F_VELOCITY,
	F_FIELD,
	F_PLACE,
	F_POSITION,
};

/* Read one text message into buf (cut at its size, NUL-terminated); answer the pings on the way.
 * Returns its length, -EAGAIN when nothing came for timeout_ms, or another negative error when
 * the connection is gone.
 */
static int recv_text(int sock, char *buf, size_t size, int32_t timeout_ms)
{
	size_t len = 0;
	k_timepoint_t end = sys_timepoint_calc(K_MSEC(timeout_ms));

	for (;;) {
		uint32_t type = 0;
		uint64_t remaining = 0;
		uint8_t scratch[32];
		uint8_t *into = (len < size - 1U) ? (uint8_t *)buf + len : scratch;
		size_t room = (len < size - 1U) ? (size - 1U - len) : sizeof(scratch);
		int32_t left = (int32_t)k_ticks_to_ms_ceil32(
			sys_timepoint_timeout(end).ticks);
		int ret = websocket_recv_msg(sock, into, room, &type, &remaining,
					     (len > 0U) ? RESPONSE_MS : left);

		if (ret < 0) {
			return ret;
		}
		if ((type & WEBSOCKET_FLAG_CLOSE) != 0U) {
			return -ENOTCONN;
		}
		if ((type & WEBSOCKET_FLAG_PING) != 0U) {
			if (remaining == 0U) {
				k_mutex_lock(&ws_lock, K_FOREVER);
				(void)websocket_send_msg(sock, into, ret, WEBSOCKET_OPCODE_PONG, true,
							 true, SEND_MS);
				k_mutex_unlock(&ws_lock);
			}
			continue;
		}
		if ((type & WEBSOCKET_FLAG_PONG) != 0U) {
			continue;
		}
		if (into != (uint8_t *)scratch) {
			len += (size_t)ret;
		}
		if (remaining == 0U) {
			buf[len] = '\0';
			return (int)len;
		}
	}
}

static bool parse(char *text, size_t len, struct be_msg *m, int64_t *fields)
{
	*m = (struct be_msg){0};
	*fields = json_obj_parse(text, len, be_msg_descr, ARRAY_SIZE(be_msg_descr), m);

	return (*fields >= 0) && ((*fields & HAS(F_TYPE)) != 0);
}

/* A hall or gpio_input message: the level of an input of that type (LINK_HALL, LINK_GPIO_IN) */
static void on_input(enum link_type type, const struct be_msg *m, int64_t fields)
{
	const int64_t needed = HAS(F_DEVICE_ID) | HAS(F_CHANNEL) | HAS(F_ACTIVE) | HAS(F_EDGES);

	if (!IS_ENABLED(CONFIG_GPIO_EMUL)) {
		LOG_ERR("%s message without a GPIO input", type_names[type]);
		return;
	}
	if ((fields & needed) != needed) {
		LOG_ERR("%s: unexpected message", type_names[type]);
		return;
	}

	ARRAY_FOR_EACH(devs, i) {
		if ((devs[i].type != type) || !is_mine(i) ||
		    (device_id(i) != (uint32_t)m->device_id) || (devs[i].channel != m->channel)) {
			continue;
		}

		/* The level on the pin: what the sensor's or the switch's output does when active */
		bool level = m->active != ((devs[i].gpio.dt_flags & GPIO_ACTIVE_LOW) != 0U);
		int err = gpio_emul_input_set(devs[i].gpio.port, devs[i].gpio.pin, level);

		if (err != 0) {
			LOG_ERR("%s: cannot set the input: %d", devs[i].name, err);
		} else {
			LOG_INF("%s (device %d channel %d): %s, edges %d: input %d", devs[i].name,
				m->device_id, m->channel, m->active ? "active" : "inactive", m->edges,
				gpio_pin_get_dt(&devs[i].gpio));
		}
		return;
	}

	LOG_WRN("%s message for device %d channel %d, which is not a %s of this node",
		type_names[type], m->device_id, m->channel, type_names[type]);
}

/* An imu, optical_flow, magnetometer, position or encoder message: a sample for the sensor's device */
static void on_sample(enum link_type type, const struct be_msg *m, int64_t fields)
{
	int64_t needed = HAS(F_DEVICE_ID) | HAS(F_COUNT);
	bool whole;

	if (type == LINK_IMU) {
		needed |= HAS(F_ACCEL) | HAS(F_GYRO);
		whole = (m->accel_len == 3U) && (m->gyro_len == 3U);
	} else if (type == LINK_FLOW) {
		needed |= HAS(F_VALID) | HAS(F_DISTANCE) | HAS(F_VELOCITY);
		whole = (m->velocity_len == 2U);
	} else if (type == LINK_MAG) {
		needed |= HAS(F_FIELD);
		whole = (m->field_len == 3U);
	} else if (type == LINK_POSITION) {
		needed |= HAS(F_PLACE);
		whole = (m->place_len == 3U);
	} else {
		needed |= HAS(F_POSITION);
		whole = true;
	}
	if (((fields & needed) != needed) || !whole) {
		LOG_ERR("%s: unexpected message", type_names[type]);
		return;
	}

	ARRAY_FOR_EACH(devs, i) {
		if ((devs[i].type != type) || !is_mine(i) ||
		    (device_id(i) != (uint32_t)m->device_id)) {
			continue;
		}
		if (type == LINK_IMU) {
			sim_imu_sample(devs[i].sensor, m->count, m->accel, m->gyro);
		} else if (type == LINK_FLOW) {
			sim_optical_flow_sample(devs[i].sensor, m->valid, m->distance, m->velocity);
		} else if (type == LINK_MAG) {
			sim_magnetometer_sample(devs[i].sensor, m->field);
		} else if (type == LINK_POSITION) {
			sim_position_sample(devs[i].sensor, m->place);
		} else {
			sim_encoder_sample(devs[i].sensor, m->position);
		}
		return;
	}

	LOG_WRN("%s message for device %d, which is not one of this node", type_names[type],
		m->device_id);
}

/* Which node this is, from 1 */
static int find_node(void)
{
	for (;;) {
		struct net_if *iface = net_if_get_default();
		struct net_in_addr *addr =
			(iface != NULL) ? net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED)
					: NULL;

		if (addr != NULL) {
			return (int)addr->s4_addr[3] - CONFIG_ZEN_SIM_FRONTEND_FIRST_NODE_ID + 1;
		}
		k_sleep(K_MSEC(100));
	}
}

/*
 * Make the pin an input, so that a level can be set on it before the application configures it. A pin
 * that the application has configured already stays as it is: gpio-emul would drop its interrupt.
 */
static int input_init(const struct gpio_dt_spec *gpio)
{
	gpio_flags_t flags = 0;
	int err;

	/* Without gpio-emul there are no GPIO devices (PERIPHERAL_CHECK) */
	if (!IS_ENABLED(CONFIG_GPIO_EMUL)) {
		return -ENOTSUP;
	}

	/* Not between the application's calls */
	k_sched_lock();
	err = gpio_emul_flags_get(gpio->port, gpio->pin, &flags);
	if ((err == 0) && ((flags & GPIO_INPUT) == 0U)) {
		err = gpio_pin_configure_dt(gpio, GPIO_INPUT);
	}
	k_sched_unlock();

	return err;
}

static int init_devices(void)
{
	node = find_node();

	if (node < 1) {
		LOG_ERR("the node id is below the lowest (CONFIG_ZEN_SIM_FRONTEND_FIRST_NODE_ID)");
		return -EINVAL;
	}

	ARRAY_FOR_EACH(devs, i) {
		ARRAY_FOR_EACH(peripherals, p) {
			if (peripherals[p].ord == devs[i].ord) {
				on[i] = &peripherals[p];
			}
		}
	}

	ARRAY_FOR_EACH(devs, i) {
		int err = 0;

		if (on[i] == NULL) {
			LOG_WRN("%s: its controller has no device-id in the zen,sim-backend node",
				devs[i].name);
			continue;
		}
		if (!is_mine(i)) {
			LOG_INF("node %d: %s is not on this node", node, devs[i].name);
			continue;
		}
		if ((devs[i].type == LINK_HALL) || (devs[i].type == LINK_GPIO_IN)) {
			err = input_init(&devs[i].gpio);
		} else if (devs[i].type == LINK_GPIO_OUT) {
			/* The application configures the pin: only watch it */
			gpio_init_callback(&out_cbs[i], on_output, BIT(devs[i].gpio.pin));
			err = gpio_add_callback(devs[i].gpio.port, &out_cbs[i]);
		}
		if (err != 0) {
			LOG_ERR("%s: cannot set up its pin: %d", devs[i].name, err);
			return err;
		}
		if (devs[i].channel == NO_CHANNEL) {
			LOG_INF("node %d: %s is device %u", node, devs[i].name, device_id(i));
		} else {
			LOG_INF("node %d: %s is device %u channel %d", node, devs[i].name,
				device_id(i), devs[i].channel);
		}
	}

	return 0;
}

/* The connection */

static int tcp_connect(void)
{
	struct net_sockaddr_in addr = {
		.sin_family = NET_AF_INET,
		.sin_port = net_htons(CONFIG_ZEN_SIM_FRONTEND_BACKEND_PORT),
	};
	int sock;
	int one = 1;

	if (zsock_inet_pton(NET_AF_INET, CONFIG_ZEN_SIM_FRONTEND_BACKEND_ADDR, &addr.sin_addr) != 1) {
		return -EINVAL;
	}

	sock = zsock_socket(NET_AF_INET, NET_SOCK_STREAM, NET_IPPROTO_TCP);
	if (sock < 0) {
		return -errno;
	}

	if (zsock_connect(sock, (struct net_sockaddr *)&addr, sizeof(addr)) < 0) {
		int err = -errno;

		zsock_close(sock);
		return err;
	}

	/* A message in one segment, at once */
	(void)zsock_setsockopt(sock, NET_IPPROTO_TCP, ZSOCK_TCP_NODELAY, &one, sizeof(one));

	return sock;
}

/* The WebSocket library keeps reading into this buffer while connected */
static uint8_t ws_buf[512];
/* A message from the backend */
static char rx[512];

/* Connect and start a session. Returns the WebSocket and its keepalive, or a negative error;
 * *tcp is the socket under it (to close after the WebSocket).
 */
static int open_session(int *tcp, int32_t *keepalive_ms)
{
	char host[40];
	char text[64 + (ARRAY_SIZE(devs) * 96)];
	struct websocket_request req = {
		.host = host,
		.url = WS_PATH,
		.tmp_buf = ws_buf,
		.tmp_buf_len = sizeof(ws_buf),
	};
	struct be_msg m;
	int64_t fields;
	int sock;
	int ret;

	snprintk(host, sizeof(host), "%s:%d", CONFIG_ZEN_SIM_FRONTEND_BACKEND_ADDR,
		 CONFIG_ZEN_SIM_FRONTEND_BACKEND_PORT);

	*tcp = tcp_connect();
	if (*tcp < 0) {
		return *tcp;
	}

	sock = websocket_connect(*tcp, &req, RESPONSE_MS, NULL);
	if (sock < 0) {
		zsock_close(*tcp);
		return sock;
	}

	ret = format_session(text, sizeof(text));
	if (ret == 0) {
		ret = ws_send(sock, text);
	}
	if (ret == 0) {
		ret = recv_text(sock, rx, sizeof(rx), RESPONSE_MS);
	}
	if (ret >= 0) {
		if (!parse(rx, (size_t)ret, &m, &fields)) {
			LOG_ERR("session: unexpected answer");
			ret = -EBADMSG;
		} else if (strcmp(m.type, "error") == 0) {
			LOG_ERR("session refused: %s", (fields & HAS(F_DETAIL)) ? m.detail : "?");
			ret = -EPERM;
		} else if ((strcmp(m.type, "session") != 0) ||
			   ((fields & (HAS(F_SESSION) | HAS(F_KEEPALIVE))) !=
			    (HAS(F_SESSION) | HAS(F_KEEPALIVE)))) {
			LOG_ERR("session: unexpected answer %s", m.type);
			ret = -EBADMSG;
		} else {
			LOG_INF("session %s with the backend %s", m.session, host);
			*keepalive_ms = m.keepalive_ms;
			return sock;
		}
	}

	websocket_disconnect(sock);
	zsock_close(*tcp);
	return ret;
}

/* Read the backend's messages until the session ends. Returns the reason it was closed ("" when
 * the connection went).
 */
static const char *run_session(int sock, int32_t keepalive_ms)
{
	static char reason[16];

	reason[0] = '\0';

	for (;;) {
		struct be_msg m;
		int64_t fields;
		/* The backend sends at least a keepalive every keepalive_ms */
		int ret = recv_text(sock, rx, sizeof(rx), 3 * keepalive_ms);

		if (ret == -EAGAIN) {
			LOG_WRN("nothing from the backend for %d ms: connecting again",
				3 * keepalive_ms);
			return reason;
		}
		if (ret < 0) {
			LOG_WRN("connection to the backend gone (%d)", ret);
			return reason;
		}
		if (!parse(rx, (size_t)ret, &m, &fields)) {
			LOG_ERR("unexpected message: %s", rx);
			continue;
		}

		if (strcmp(m.type, "hall") == 0) {
			on_input(LINK_HALL, &m, fields);
		} else if (strcmp(m.type, "gpio_input") == 0) {
			on_input(LINK_GPIO_IN, &m, fields);
		} else if (IS_ENABLED(CONFIG_ZEN_SIM_SENSORS) && (strcmp(m.type, "imu") == 0)) {
			on_sample(LINK_IMU, &m, fields);
		} else if (IS_ENABLED(CONFIG_ZEN_SIM_SENSORS) &&
			   (strcmp(m.type, "optical_flow") == 0)) {
			on_sample(LINK_FLOW, &m, fields);
		} else if (IS_ENABLED(CONFIG_ZEN_SIM_SENSORS) &&
			   (strcmp(m.type, "magnetometer") == 0)) {
			on_sample(LINK_MAG, &m, fields);
		} else if (IS_ENABLED(CONFIG_ZEN_SIM_SENSORS) &&
			   (strcmp(m.type, "position") == 0)) {
			on_sample(LINK_POSITION, &m, fields);
		} else if (IS_ENABLED(CONFIG_ZEN_SIM_SENSORS) &&
			   (strcmp(m.type, "encoder") == 0)) {
			on_sample(LINK_ENCODER, &m, fields);
		} else if (strcmp(m.type, "error") == 0) {
			if ((fields & HAS(F_DEVICE_ID)) != 0) {
				LOG_ERR("backend: device %d: %s", m.device_id,
					(fields & HAS(F_DETAIL)) ? m.detail : "?");
			} else {
				LOG_ERR("backend: %s", (fields & HAS(F_DETAIL)) ? m.detail : "?");
			}
		} else if (strcmp(m.type, "session_closed") == 0) {
			strncpy(reason, (fields & HAS(F_REASON)) ? m.reason : "unknown",
				sizeof(reason) - 1U);
			reason[sizeof(reason) - 1U] = '\0';
			LOG_WRN("session closed: %s", reason);
			return reason;
		} else if (strcmp(m.type, "keepalive") != 0) {
			LOG_DBG("message %s ignored", m.type);
		}
	}
}

static void link_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	unsigned int failures = 0U;

	if (init_devices() != 0) {
		LOG_ERR("no link to the backend");
		return;
	}

	sim_frontend_set_observer(on_change, NULL);
	k_thread_start(sim_link_sender);

	for (;;) {
		int tcp;
		int32_t keepalive_ms;
		int sock = open_session(&tcp, &keepalive_ms);
		const char *reason;

		if (sock < 0) {
			/* Once, then every minute: the backend may simply not be up yet */
			if ((failures % 60U) == 0U) {
				LOG_WRN("backend %s:%d: no session (%d), trying again",
					CONFIG_ZEN_SIM_FRONTEND_BACKEND_ADDR,
					CONFIG_ZEN_SIM_FRONTEND_BACKEND_PORT, sock);
			}
			failures++;
			k_sleep(K_MSEC(RETRY_MS));
			continue;
		}
		failures = 0U;

		k_mutex_lock(&ws_lock, K_FOREVER);
		ws_sock = sock;
		k_mutex_unlock(&ws_lock);

		/* The backend's devices start from where the parts are and its outputs off: send
		 * where ours are, changed or not
		 */
		queue_outputs(true);

		reason = run_session(sock, keepalive_ms);

		k_mutex_lock(&ws_lock, K_FOREVER);
		ws_sock = -1;
		websocket_disconnect(sock);
		k_mutex_unlock(&ws_lock);
		zsock_close(tcp);

		if (strcmp(reason, "replaced") == 0) {
			/* Another frontend took these devices: leave them to it */
			LOG_ERR("another connection took the place of this node: link stopped");
			return;
		}
		k_sleep(K_MSEC(RETRY_MS));
	}
}

K_THREAD_DEFINE(sim_link, CONFIG_ZEN_SIM_FRONTEND_STACK_SIZE, link_thread, NULL, NULL, NULL,
		K_LOWEST_APPLICATION_THREAD_PRIO, 0, 0);
