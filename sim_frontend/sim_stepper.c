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
 * Stepper motors of the simulation: the power stage (zen,sim-stepper-driver: on or off, micro-steps) and the motion
 * controller (zen,sim-stepper-ctrl). The controller counts the pulses on its step line from the time, at a constant
 * interval; the simulation backend gets each change of the motor's state, with the count up to it, and counts the
 * pulses in between by itself.
 */

#include <errno.h>

#include <zen/sim_frontend.h>
#include <zephyr/drivers/stepper/stepper.h>
#include <zephyr/drivers/stepper/stepper_ctrl.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "sim_link.h"

LOG_MODULE_REGISTER(sim_stepper, CONFIG_ZEN_SIM_FRONTEND_LOG_LEVEL);

struct driver_data {
	struct sim_frontend_driver state;
	/* The controller whose steps it takes; NULL: none */
	const struct device *ctrl;
};

struct ctrl_config {
	const struct device *driver;
	/* Its place in the zen,sim-stepper-controller */
	uint32_t channel;
};

struct ctrl_data {
	const struct device *dev;
	/* The position and the pulses are as of since */
	struct sim_frontend_ctrl state;
	int64_t since;     /* ticks */
	int64_t remaining; /* steps, of a move */
	bool endless;
	struct k_work_delayable work;
	stepper_ctrl_event_callback_t callback;
	void *user_data;
};

/* Protects all the data above but dev, ctrl and work: a motor's state is in two devices */
static struct k_spinlock lock;

/* Steps done since data->since */
static int64_t steps_done(const struct ctrl_data *data)
{
	int64_t steps;

	if (!data->state.moving) {
		return 0;
	}
	steps = (int64_t)(k_ticks_to_ns_floor64(k_uptime_ticks() - data->since) /
			  data->state.microstep_interval_ns);

	return data->endless ? steps : MIN(steps, data->remaining);
}

static int32_t position_now(const struct ctrl_data *data)
{
	/* Wraps like the counter of a real controller */
	return (int32_t)(uint32_t)(data->state.position + (data->state.direction * steps_done(data)));
}

/* Fold the progress into the position and restart the time base */
static void rebase(struct ctrl_data *data)
{
	int64_t steps = steps_done(data);

	data->state.position = position_now(data);
	data->state.pulses += (uint32_t)steps;
	data->remaining -= steps;
	data->since = k_uptime_ticks();
}

static void schedule(struct ctrl_data *data)
{
	if (data->state.moving && !data->endless) {
		k_work_reschedule(&data->work,
				  K_TICKS(k_ns_to_ticks_ceil64((uint64_t)data->remaining *
							       data->state.microstep_interval_ns)));
	}
}

/* The motor's state for the backend, with the lock */
static int send(const struct device *ctrl)
{
	const struct ctrl_config *config = ctrl->config;
	const struct ctrl_data *data = ctrl->data;
	const struct driver_data *driver = config->driver->data;
	struct sim_virtio_msg m = {
		.type = SIM_VIRTIO_STEPPER,
		.flags = (driver->state.enabled ? SIM_VIRTIO_ENABLED : 0U) |
			 ((data->state.direction > 0) ? SIM_VIRTIO_POSITIVE : 0U),
	};

	m.w[0] = data->state.pulses + (uint32_t)steps_done(data);
	m.w[1] = (uint32_t)driver->state.micro_step_res;
	m.d[1] = data->state.moving ? data->state.microstep_interval_ns : 0U;

	return sim_link_send(ctrl, config->channel, &m);
}

/* After a change, without the lock: a motor whose state did not get through is not where the application takes it to be */
static int report(const struct device *dev, int err)
{
	if (err != 0) {
		LOG_ERR("%s: a change is not sent (%d)", dev->name, err);
	}

	return err;
}

/* The power stage */

static int set_enabled(const struct device *dev, bool enabled)
{
	struct driver_data *data = dev->data;
	bool changed = false;
	int err = 0;

	K_SPINLOCK(&lock) {
		changed = (data->state.enabled != enabled);
		data->state.enabled = enabled;
		if (changed && (data->ctrl != NULL)) {
			err = send(data->ctrl);
		}
	}
	if (changed) {
		LOG_INF("%s: %s", dev->name, enabled ? "enabled" : "disabled");
	}

	return report(dev, err);
}

static int driver_enable(const struct device *dev)
{
	return set_enabled(dev, true);
}

static int driver_disable(const struct device *dev)
{
	return set_enabled(dev, false);
}

static int driver_set_res(const struct device *dev, const enum stepper_micro_step_resolution res)
{
	struct driver_data *data = dev->data;
	bool changed = false;
	int err = 0;

	K_SPINLOCK(&lock) {
		changed = (data->state.micro_step_res != res);
		data->state.micro_step_res = res;
		if (changed && (data->ctrl != NULL)) {
			err = send(data->ctrl);
		}
	}
	if (changed) {
		LOG_INF("%s: 1/%d step", dev->name, (int)res);
	}

	return report(dev, err);
}

static int driver_get_res(const struct device *dev, enum stepper_micro_step_resolution *res)
{
	const struct driver_data *data = dev->data;

	K_SPINLOCK(&lock) {
		*res = data->state.micro_step_res;
	}

	return 0;
}

static DEVICE_API(stepper, driver_api) = {
	.enable = driver_enable,
	.disable = driver_disable,
	.set_micro_step_res = driver_set_res,
	.get_micro_step_res = driver_get_res,
};

/* The motion controller */

/* Without the lock: the callback may call the driver */
static void tell(struct ctrl_data *data, enum stepper_ctrl_event event)
{
	stepper_ctrl_event_callback_t callback;
	void *user_data;

	K_SPINLOCK(&lock) {
		callback = data->callback;
		user_data = data->user_data;
	}
	if (callback != NULL) {
		callback(data->dev, event, user_data);
	}
}

static void work_handler(struct k_work *work)
{
	struct ctrl_data *data = CONTAINER_OF(k_work_delayable_from_work(work), struct ctrl_data, work);
	bool completed = false;
	int err = 0;

	K_SPINLOCK(&lock) {
		/* The move may have been stopped or replaced while this was pending */
		if (data->state.moving && !data->endless) {
			rebase(data);
			if (data->remaining == 0) {
				data->state.moving = false;
				completed = true;
				err = send(data->dev);
			} else {
				schedule(data);
			}
		}
	}
	if (completed) {
		LOG_INF("%s: move completed", data->dev->name);
		(void)report(data->dev, err);
		tell(data, STEPPER_CTRL_EVENT_STEPS_COMPLETED);
	}
}

static int ctrl_set_event_cb(const struct device *dev, stepper_ctrl_event_callback_t callback, void *user_data)
{
	struct ctrl_data *data = dev->data;

	K_SPINLOCK(&lock) {
		data->callback = callback;
		data->user_data = user_data;
	}

	return 0;
}

static int ctrl_set_interval(const struct device *dev, const uint64_t interval_ns)
{
	struct ctrl_data *data = dev->data;
	bool changed = false;
	int err = 0;

	if (interval_ns == 0U) {
		return -EINVAL;
	}
	K_SPINLOCK(&lock) {
		changed = (data->state.microstep_interval_ns != interval_ns);
		if (changed) {
			rebase(data);
			data->state.microstep_interval_ns = interval_ns;
			schedule(data);
			if (data->state.moving) {
				err = send(dev);
			}
		}
	}
	if (changed) {
		LOG_INF("%s: %llu ns per step", dev->name, (unsigned long long)interval_ns);
	}

	return report(dev, err);
}

static int ctrl_configure_ramp(const struct device *dev, const struct stepper_ctrl_ramp *ramp)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(ramp);

	/* Constant speed only */
	return -ENOSYS;
}

static int ctrl_set_position(const struct device *dev, const int32_t position)
{
	struct ctrl_data *data = dev->data;

	K_SPINLOCK(&lock) {
		rebase(data);
		data->state.position = position;
		schedule(data);
	}
	LOG_INF("%s: reference position %d", dev->name, position);

	return 0;
}

static int ctrl_get_position(const struct device *dev, int32_t *position)
{
	const struct ctrl_data *data = dev->data;

	K_SPINLOCK(&lock) {
		*position = position_now(data);
	}

	return 0;
}

static int ctrl_is_moving(const struct device *dev, bool *moving)
{
	const struct ctrl_data *data = dev->data;

	K_SPINLOCK(&lock) {
		*moving = data->state.moving;
	}

	return 0;
}

/* With the lock. Sends the state if the direction, or whether it moves, is another than before */
static int set_motion(struct ctrl_data *data, int8_t direction, bool moving)
{
	bool changed = (data->state.direction != direction) || (data->state.moving != moving);

	data->state.direction = direction;
	data->state.moving = moving;

	return changed ? send(data->dev) : 0;
}

static int start_move(const struct device *dev, int32_t value, bool absolute)
{
	struct ctrl_data *data = dev->data;
	int64_t steps = 0;
	int32_t from = 0;
	bool ready = false;
	int err = 0;

	K_SPINLOCK(&lock) {
		ready = (data->state.microstep_interval_ns != 0U);
		if (!ready) {
			K_SPINLOCK_BREAK;
		}
		rebase(data);
		from = data->state.position;
		steps = absolute ? ((int64_t)value - from) : value;
		data->remaining = (steps < 0) ? -steps : steps;
		data->endless = false;
		/* A move of 0 steps keeps the direction */
		err = set_motion(data, (steps < 0) ? -1 : (steps > 0) ? 1 : data->state.direction, steps != 0);
		schedule(data);
	}
	if (!ready) {
		LOG_ERR("%s: step interval not set", dev->name);
		return -EINVAL;
	}
	LOG_INF("%s: move %d -> %lld", dev->name, from, (long long)(from + steps));
	if (steps == 0) {
		tell(data, STEPPER_CTRL_EVENT_STEPS_COMPLETED);
	}

	return report(dev, err);
}

static int ctrl_move_by(const struct device *dev, const int32_t steps)
{
	return start_move(dev, steps, false);
}

static int ctrl_move_to(const struct device *dev, const int32_t position)
{
	return start_move(dev, position, true);
}

static int ctrl_run(const struct device *dev, const enum stepper_ctrl_direction direction)
{
	struct ctrl_data *data = dev->data;
	bool ready = false;
	int err = 0;

	K_SPINLOCK(&lock) {
		ready = (data->state.microstep_interval_ns != 0U);
		if (!ready) {
			K_SPINLOCK_BREAK;
		}
		rebase(data);
		data->endless = true;
		err = set_motion(data, (direction == STEPPER_CTRL_DIRECTION_POSITIVE) ? 1 : -1, true);
	}
	if (!ready) {
		LOG_ERR("%s: step interval not set", dev->name);
		return -EINVAL;
	}
	LOG_INF("%s: run %d", dev->name, (int)direction);

	return report(dev, err);
}

static int ctrl_stop(const struct device *dev)
{
	struct ctrl_data *data = dev->data;
	int32_t position = 0;
	int err = 0;

	K_SPINLOCK(&lock) {
		rebase(data);
		err = set_motion(data, data->state.direction, false);
		position = data->state.position;
	}
	LOG_INF("%s: stopped at %d", dev->name, position);
	tell(data, STEPPER_CTRL_EVENT_STOPPED);

	return report(dev, err);
}

static DEVICE_API(stepper_ctrl, ctrl_api) = {
	.set_reference_position = ctrl_set_position,
	.get_actual_position = ctrl_get_position,
	.set_event_cb = ctrl_set_event_cb,
	.set_microstep_interval = ctrl_set_interval,
	.configure_ramp = ctrl_configure_ramp,
	.move_by = ctrl_move_by,
	.move_to = ctrl_move_to,
	.run = ctrl_run,
	.stop = ctrl_stop,
	.is_moving = ctrl_is_moving,
};

static int ctrl_init(const struct device *dev)
{
	const struct ctrl_config *config = dev->config;
	struct ctrl_data *data = dev->data;
	struct driver_data *driver = config->driver->data;

	data->dev = dev;
	k_work_init_delayable(&data->work, work_handler);
	driver->ctrl = dev;

	return 0;
}

int sim_stepper_send(const struct device *ctrl)
{
	int err = 0;

	K_SPINLOCK(&lock) {
		err = send(ctrl);
	}

	return err;
}

int sim_frontend_get_driver(const struct device *dev, struct sim_frontend_driver *state)
{
	const struct driver_data *data = dev->data;

	if (dev->api != &driver_api) {
		return -EINVAL;
	}
	K_SPINLOCK(&lock) {
		*state = data->state;
	}

	return 0;
}

int sim_frontend_get_ctrl(const struct device *dev, struct sim_frontend_ctrl *state)
{
	const struct ctrl_data *data = dev->data;

	if (dev->api != &ctrl_api) {
		return -EINVAL;
	}
	K_SPINLOCK(&lock) {
		*state = data->state;
		state->position = position_now(data);
		state->pulses = data->state.pulses + (uint32_t)steps_done(data);
	}

	return 0;
}

#define SIM_STEPPER_DRIVER(node)                                                                   \
	static struct driver_data _CONCAT(driver_data_, DT_DEP_ORD(node)) = {                      \
		.state.micro_step_res = DT_PROP(node, micro_step_res),                             \
	};                                                                                         \
	DEVICE_DT_DEFINE(node, NULL, NULL, &_CONCAT(driver_data_, DT_DEP_ORD(node)), NULL,         \
			 POST_KERNEL, CONFIG_STEPPER_INIT_PRIORITY, &driver_api);

#define SIM_STEPPER_CTRL(node)                                                                     \
	BUILD_ASSERT(DT_NODE_HAS_COMPAT(DT_PARENT(node), zen_sim_stepper_controller),              \
		     DT_NODE_FULL_NAME(node) ": must be in a zen,sim-stepper-controller");         \
	static const struct ctrl_config _CONCAT(ctrl_config_, DT_DEP_ORD(node)) = {                \
		.driver = DEVICE_DT_GET(DT_PHANDLE(node, stepper_driver)),                         \
		.channel = DT_NODE_CHILD_IDX(node),                                                \
	};                                                                                         \
	static struct ctrl_data _CONCAT(ctrl_data_, DT_DEP_ORD(node)) = {.state.direction = 1};    \
	DEVICE_DT_DEFINE(node, ctrl_init, NULL, &_CONCAT(ctrl_data_, DT_DEP_ORD(node)),            \
			 &_CONCAT(ctrl_config_, DT_DEP_ORD(node)), POST_KERNEL,                    \
			 CONFIG_STEPPER_INIT_PRIORITY, &ctrl_api);

DT_FOREACH_STATUS_OKAY(zen_sim_stepper_driver, SIM_STEPPER_DRIVER)
DT_FOREACH_STATUS_OKAY(zen_sim_stepper_ctrl, SIM_STEPPER_CTRL)
