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

#ifndef ZEN_SIM_FRONTEND_H_
#define ZEN_SIM_FRONTEND_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/stepper/stepper.h>

/*
 * Values intercepted from the fake drivers, per fake device. Functions that take a device
 * return -EINVAL if it is not a fake of the matching type.
 */

/** Channels per fake PWM device. */
#define SIM_FRONTEND_PWM_CHANNELS 16U

struct sim_frontend_pwm {
	uint32_t period_cycles;
	uint32_t pulse_cycles;
	pwm_flags_t flags;
};

struct sim_frontend_driver {
	enum stepper_micro_step_resolution micro_step_res;
	bool enabled;
};

struct sim_frontend_ctrl {
	uint64_t microstep_interval_ns;
	int32_t position;
	/** Micro-steps made since boot in either direction: the pulses on the step line. Wraps. */
	uint32_t pulses;
	/** Direction of the last move or run: 1 or -1 */
	int8_t direction;
	bool moving;
};

/**
 * Called in thread context with the fake device after a driver call or the end of a move changed
 * one of its values held here (a call that sets the value it already has is no change). The
 * position and the pulses of a moving controller are not changes: they follow from the time and
 * the interval, and sim_frontend_get_ctrl() gives them at any time. Must not call the fake
 * drivers.
 */
typedef void (*sim_frontend_observer_t)(const struct device *dev, void *user_data);

/** Install the hooks in the fakes. Done at boot; only needed again after RESET_FAKE(). */
void sim_frontend_install(void);

int sim_frontend_get_pwm(const struct device *dev, uint32_t channel,
			 struct sim_frontend_pwm *state);

int sim_frontend_get_driver(const struct device *dev, struct sim_frontend_driver *state);

/** The position is the one at the time of the call. */
int sim_frontend_get_ctrl(const struct device *dev, struct sim_frontend_ctrl *state);

/** Set the observer. NULL removes it. */
void sim_frontend_set_observer(sim_frontend_observer_t callback, void *user_data);

#endif /* ZEN_SIM_FRONTEND_H_ */
