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

#include <errno.h>

#include <zen/sim_frontend.h>
#include <zephyr/device.h>
#include <zephyr/drivers/pwm/pwm_fake.h>
#include <zephyr/drivers/stepper/stepper_ctrl.h>
#include <zephyr/fff.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "stepper_fake.h"

LOG_MODULE_REGISTER(sim_frontend, CONFIG_ZEN_SIM_FRONTEND_LOG_LEVEL);

#define PWM_COMPAT    zephyr_fake_pwm
#define DRIVER_COMPAT zephyr_fake_stepper_driver
#define CTRL_COMPAT   zephyr_fake_stepper_ctrl

DEFINE_FFF_GLOBALS;

/* All fakes are shared by the instances of a compatible: the device tells them apart. */

struct pwm_sim {
	const struct device *dev;
	struct sim_frontend_pwm channels[SIM_FRONTEND_PWM_CHANNELS];
};

struct driver_sim {
	const struct device *dev;
	struct sim_frontend_driver state;
};

struct ctrl_sim {
	const struct device *dev;
	/* The position is as of since */
	struct sim_frontend_ctrl state;
	int64_t since;     /* ticks */
	int64_t remaining; /* steps, position mode only */
	bool endless;
	struct k_work_delayable work;
	stepper_ctrl_event_callback_t callback;
	void *user_data;
};

#define SIM_INIT(node) {.dev = DEVICE_DT_GET(node)},

/* Protects everything below except the dev and work members */
static struct k_spinlock lock;

static struct pwm_sim pwms[] = {DT_FOREACH_STATUS_OKAY(PWM_COMPAT, SIM_INIT)};
static struct driver_sim drivers[] = {DT_FOREACH_STATUS_OKAY(DRIVER_COMPAT, SIM_INIT)};
static struct ctrl_sim ctrls[] = {DT_FOREACH_STATUS_OKAY(CTRL_COMPAT, SIM_INIT)};

static sim_frontend_observer_t observer;
static void *observer_data;

#define DEFINE_FIND(type, array)                                                                   \
	static struct type *find_##type(const struct device *dev)                                  \
	{                                                                                          \
		ARRAY_FOR_EACH_PTR(array, sim) {                                                   \
			if (sim->dev == dev) {                                                     \
				return sim;                                                        \
			}                                                                          \
		}                                                                                  \
		return NULL;                                                                       \
	}

DEFINE_FIND(pwm_sim, pwms)
DEFINE_FIND(driver_sim, drivers)
DEFINE_FIND(ctrl_sim, ctrls)

/* Time from sim->since until a number of steps is done */
static int64_t steps_to_ticks(const struct ctrl_sim *sim, int64_t steps)
{
	return (int64_t)k_ns_to_ticks_ceil64((uint64_t)steps * sim->state.microstep_interval_ns);
}

/* Steps done since sim->since */
static int64_t steps_done(const struct ctrl_sim *sim)
{
	uint64_t elapsed_ns;
	int64_t steps;

	if (!sim->state.moving) {
		return 0;
	}

	elapsed_ns = k_ticks_to_ns_floor64(k_uptime_ticks() - sim->since);
	steps = (int64_t)(elapsed_ns / sim->state.microstep_interval_ns);

	return sim->endless ? steps : MIN(steps, sim->remaining);
}

static int32_t position_now(const struct ctrl_sim *sim)
{
	/* Wraps like the counter of a real controller */
	return (int32_t)(uint32_t)(sim->state.position + (sim->state.direction * steps_done(sim)));
}

/* Fold the progress into the position and restart the time base */
static void motion_rebase(struct ctrl_sim *sim)
{
	int64_t steps = steps_done(sim);

	sim->state.position = position_now(sim);
	sim->state.pulses += (uint32_t)steps;
	sim->remaining -= steps;
	sim->since = k_uptime_ticks();
}

static void motion_schedule(struct ctrl_sim *sim)
{
	if (sim->state.moving && !sim->endless) {
		k_work_reschedule(&sim->work, K_TICKS(steps_to_ticks(sim, sim->remaining)));
	}
}

/* Set the direction and whether it moves: true if either changed. Call with the lock. */
static __maybe_unused bool set_motion(struct ctrl_sim *sim, int8_t direction, bool moving)
{
	bool changed = (sim->state.direction != direction) || (sim->state.moving != moving);

	sim->state.direction = direction;
	sim->state.moving = moving;

	return changed;
}

/* Only after a change of a value held here: the same value again is not one */
static void notify_observer(const struct device *dev)
{
	sim_frontend_observer_t callback;
	void *user_data;

	K_SPINLOCK(&lock) {
		callback = observer;
		user_data = observer_data;
	}

	if (callback != NULL) {
		callback(dev, user_data);
	}
}

/* Call without the lock: the callback may call back into the driver */
static void notify_ctrl(struct ctrl_sim *sim, enum stepper_ctrl_event event)
{
	stepper_ctrl_event_callback_t callback;
	void *user_data;

	K_SPINLOCK(&lock) {
		callback = sim->callback;
		user_data = sim->user_data;
	}

	if (callback != NULL) {
		callback(sim->dev, event, user_data);
	}
}

static void motion_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct ctrl_sim *sim = CONTAINER_OF(dwork, struct ctrl_sim, work);
	bool completed = false;

	K_SPINLOCK(&lock) {
		/* The move may have been stopped or replaced while this was pending */
		if (sim->state.moving && !sim->endless) {
			motion_rebase(sim);
			if (sim->remaining == 0) {
				sim->state.moving = false;
				completed = true;
			} else {
				motion_schedule(sim);
			}
		}
	}

	if (completed) {
		LOG_INF("%s: move completed", sim->dev->name);
		notify_observer(sim->dev);
		notify_ctrl(sim, STEPPER_CTRL_EVENT_STEPS_COMPLETED);
	}
}

/* PWM */

#ifdef CONFIG_PWM_FAKE
static int hook_pwm_set_cycles(const struct device *dev, uint32_t channel, uint32_t period,
			       uint32_t pulse, pwm_flags_t flags)
{
	struct pwm_sim *sim = find_pwm_sim(dev);
	struct sim_frontend_pwm *ch;
	bool changed = false;

	if ((sim == NULL) || (channel >= SIM_FRONTEND_PWM_CHANNELS)) {
		return -EINVAL;
	}

	K_SPINLOCK(&lock) {
		ch = &sim->channels[channel];
		changed = (ch->period_cycles != period) || (ch->pulse_cycles != pulse) ||
			  (ch->flags != flags);
		ch->period_cycles = period;
		ch->pulse_cycles = pulse;
		ch->flags = flags;
	}

	if (changed) {
		LOG_INF("%s ch%u: %u/%u cycles, flags 0x%x", dev->name, channel, pulse, period,
			flags);
		notify_observer(dev);
	}

	return 0;
}

#endif /* CONFIG_PWM_FAKE */

#ifdef CONFIG_FAKE_STEPPER

/* Stepper driver */

static int set_enabled(const struct device *dev, bool enabled)
{
	struct driver_sim *sim = find_driver_sim(dev);
	bool changed = false;

	K_SPINLOCK(&lock) {
		changed = (sim->state.enabled != enabled);
		sim->state.enabled = enabled;
	}

	if (changed) {
		LOG_INF("%s: %s", dev->name, enabled ? "enabled" : "disabled");
		notify_observer(dev);
	}

	return 0;
}

static int hook_enable(const struct device *dev)
{
	return set_enabled(dev, true);
}

static int hook_disable(const struct device *dev)
{
	return set_enabled(dev, false);
}

static int hook_set_micro_step_res(const struct device *dev,
				   enum stepper_micro_step_resolution res)
{
	struct driver_sim *sim = find_driver_sim(dev);
	bool changed = false;

	K_SPINLOCK(&lock) {
		changed = (sim->state.micro_step_res != res);
		sim->state.micro_step_res = res;
	}

	if (changed) {
		LOG_INF("%s: 1/%d step", dev->name, (int)res);
		notify_observer(dev);
	}

	return 0;
}

static int hook_get_micro_step_res(const struct device *dev,
				   enum stepper_micro_step_resolution *res)
{
	struct driver_sim *sim = find_driver_sim(dev);

	K_SPINLOCK(&lock) {
		*res = sim->state.micro_step_res;
	}

	return 0;
}

/* Stepper motion controller */

static int hook_set_ctrl_event_cb(const struct device *dev, stepper_ctrl_event_callback_t callback,
				  void *user_data)
{
	struct ctrl_sim *sim = find_ctrl_sim(dev);

	K_SPINLOCK(&lock) {
		sim->callback = callback;
		sim->user_data = user_data;
	}

	return 0;
}

static int hook_set_microstep_interval(const struct device *dev, uint64_t interval_ns)
{
	struct ctrl_sim *sim = find_ctrl_sim(dev);
	bool changed = false;

	if (interval_ns == 0U) {
		return -EINVAL;
	}

	K_SPINLOCK(&lock) {
		changed = (sim->state.microstep_interval_ns != interval_ns);
		if (changed) {
			motion_rebase(sim);
			sim->state.microstep_interval_ns = interval_ns;
			motion_schedule(sim);
		}
	}

	if (changed) {
		LOG_INF("%s: %llu ns per step", dev->name, (unsigned long long)interval_ns);
		notify_observer(dev);
	}

	return 0;
}

static int hook_configure_ramp(const struct device *dev, const struct stepper_ctrl_ramp *ramp)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(ramp);

	/* Constant speed only */
	return -ENOSYS;
}

static int hook_set_reference_position(const struct device *dev, int32_t position)
{
	struct ctrl_sim *sim = find_ctrl_sim(dev);
	bool changed = false;

	K_SPINLOCK(&lock) {
		motion_rebase(sim);
		changed = (sim->state.position != position);
		sim->state.position = position;
		motion_schedule(sim);
	}

	if (changed) {
		LOG_INF("%s: reference position %d", dev->name, position);
		notify_observer(dev);
	}

	return 0;
}

static int hook_get_actual_position(const struct device *dev, int32_t *position)
{
	struct ctrl_sim *sim = find_ctrl_sim(dev);

	K_SPINLOCK(&lock) {
		*position = position_now(sim);
	}

	return 0;
}

static int hook_is_moving(const struct device *dev, bool *moving)
{
	struct ctrl_sim *sim = find_ctrl_sim(dev);

	K_SPINLOCK(&lock) {
		*moving = sim->state.moving;
	}

	return 0;
}

static int start_move(struct ctrl_sim *sim, int32_t value, bool absolute)
{
	int64_t steps = 0;
	int32_t from = 0;
	bool changed = false;
	int err = 0;

	K_SPINLOCK(&lock) {
		if (sim->state.microstep_interval_ns == 0U) {
			err = -EINVAL;
			K_SPINLOCK_BREAK;
		}

		motion_rebase(sim);
		from = sim->state.position;
		steps = absolute ? ((int64_t)value - from) : value;

		/* A move of 0 steps keeps the direction */
		changed = set_motion(sim, (steps < 0) ? -1 : (steps > 0) ? 1 : sim->state.direction,
				     steps != 0);
		sim->remaining = (steps < 0) ? -steps : steps;
		sim->endless = false;
		motion_schedule(sim);
	}

	if (err != 0) {
		LOG_ERR("%s: step interval not set", sim->dev->name);
		return err;
	}

	LOG_INF("%s: move %d -> %lld", sim->dev->name, from, (long long)(from + steps));
	if (changed) {
		notify_observer(sim->dev);
	}

	if (steps == 0) {
		notify_ctrl(sim, STEPPER_CTRL_EVENT_STEPS_COMPLETED);
	}

	return 0;
}

static int hook_move_by(const struct device *dev, int32_t steps)
{
	return start_move(find_ctrl_sim(dev), steps, false);
}

static int hook_move_to(const struct device *dev, int32_t position)
{
	return start_move(find_ctrl_sim(dev), position, true);
}

static int hook_run(const struct device *dev, enum stepper_ctrl_direction direction)
{
	struct ctrl_sim *sim = find_ctrl_sim(dev);
	bool changed = false;
	int err = 0;

	K_SPINLOCK(&lock) {
		if (sim->state.microstep_interval_ns == 0U) {
			err = -EINVAL;
			K_SPINLOCK_BREAK;
		}

		motion_rebase(sim);
		changed = set_motion(
			sim, (direction == STEPPER_CTRL_DIRECTION_POSITIVE) ? 1 : -1, true);
		sim->endless = true;
	}

	if (err != 0) {
		LOG_ERR("%s: step interval not set", dev->name);
		return err;
	}

	LOG_INF("%s: run %d", dev->name, (int)direction);
	if (changed) {
		notify_observer(dev);
	}

	return 0;
}

static int hook_stop(const struct device *dev)
{
	struct ctrl_sim *sim = find_ctrl_sim(dev);
	int32_t position = 0;
	bool changed = false;

	K_SPINLOCK(&lock) {
		motion_rebase(sim);
		changed = set_motion(sim, sim->state.direction, false);
		position = sim->state.position;
	}

	LOG_INF("%s: stopped at %d", dev->name, position);
	if (changed) {
		notify_observer(dev);
	}
	notify_ctrl(sim, STEPPER_CTRL_EVENT_STOPPED);

	return 0;
}

#endif /* CONFIG_FAKE_STEPPER */

void sim_frontend_install(void)
{
#ifdef CONFIG_PWM_FAKE
	fake_pwm_set_cycles_fake.custom_fake = hook_pwm_set_cycles;
#endif

#ifdef CONFIG_FAKE_STEPPER
	fake_stepper_driver_enable_fake.custom_fake = hook_enable;
	fake_stepper_driver_disable_fake.custom_fake = hook_disable;
	fake_stepper_driver_set_micro_step_res_fake.custom_fake = hook_set_micro_step_res;
	fake_stepper_driver_get_micro_step_res_fake.custom_fake = hook_get_micro_step_res;

	fake_stepper_ctrl_set_event_cb_fake.custom_fake = hook_set_ctrl_event_cb;
	fake_stepper_ctrl_set_microstep_interval_fake.custom_fake = hook_set_microstep_interval;
	fake_stepper_ctrl_configure_ramp_fake.custom_fake = hook_configure_ramp;
	fake_stepper_ctrl_set_reference_position_fake.custom_fake = hook_set_reference_position;
	fake_stepper_ctrl_get_actual_position_fake.custom_fake = hook_get_actual_position;
	fake_stepper_ctrl_is_moving_fake.custom_fake = hook_is_moving;
	fake_stepper_ctrl_move_by_fake.custom_fake = hook_move_by;
	fake_stepper_ctrl_move_to_fake.custom_fake = hook_move_to;
	fake_stepper_ctrl_run_fake.custom_fake = hook_run;
	fake_stepper_ctrl_stop_fake.custom_fake = hook_stop;
#endif
}

int sim_frontend_get_pwm(const struct device *dev, uint32_t channel,
			 struct sim_frontend_pwm *state)
{
	const struct pwm_sim *sim = find_pwm_sim(dev);

	if ((sim == NULL) || (channel >= SIM_FRONTEND_PWM_CHANNELS)) {
		return -EINVAL;
	}

	K_SPINLOCK(&lock) {
		*state = sim->channels[channel];
	}

	return 0;
}

int sim_frontend_get_driver(const struct device *dev, struct sim_frontend_driver *state)
{
	const struct driver_sim *sim = find_driver_sim(dev);

	if (sim == NULL) {
		return -EINVAL;
	}

	K_SPINLOCK(&lock) {
		*state = sim->state;
	}

	return 0;
}

int sim_frontend_get_ctrl(const struct device *dev, struct sim_frontend_ctrl *state)
{
	const struct ctrl_sim *sim = find_ctrl_sim(dev);

	if (sim == NULL) {
		return -EINVAL;
	}

	K_SPINLOCK(&lock) {
		*state = sim->state;
		state->position = position_now(sim);
		state->pulses = sim->state.pulses + (uint32_t)steps_done(sim);
	}

	return 0;
}

void sim_frontend_set_observer(sim_frontend_observer_t callback, void *user_data)
{
	K_SPINLOCK(&lock) {
		observer = callback;
		observer_data = user_data;
	}
}

static int sim_frontend_init(void)
{
	ARRAY_FOR_EACH_PTR(drivers, sim) {
		sim->state.micro_step_res = STEPPER_MICRO_STEP_1;
	}

	ARRAY_FOR_EACH_PTR(ctrls, sim) {
		sim->state.direction = 1;
		k_work_init_delayable(&sim->work, motion_work_handler);
	}

	sim_frontend_install();

	return 0;
}

/* After the fake drivers, whose POST_KERNEL init installs its own custom fakes */
SYS_INIT(sim_frontend_init, APPLICATION, 0);
