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
 * PWM controller of the simulation (zen,sim-pwm): each change of a channel's signal goes to the simulation backend, in
 * nanoseconds.
 */

#include <errno.h>

#include <zen/sim_frontend.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "sim_link.h"

#define DT_DRV_COMPAT zen_sim_pwm

LOG_MODULE_REGISTER(sim_pwm, CONFIG_ZEN_SIM_FRONTEND_LOG_LEVEL);

struct sim_pwm_config {
	uint32_t frequency;
};

struct sim_pwm_data {
	struct k_spinlock lock;
	struct sim_frontend_pwm channels[SIM_FRONTEND_PWM_CHANNELS];
};

static int send(const struct device *dev, uint32_t channel, const struct sim_frontend_pwm *s)
{
	const struct sim_pwm_config *config = dev->config;
	struct sim_virtio_msg m = {
		.type = SIM_VIRTIO_PWM,
		.d = {(uint64_t)s->period_cycles * NSEC_PER_SEC / config->frequency,
		      (uint64_t)s->pulse_cycles * NSEC_PER_SEC / config->frequency},
	};

	return sim_link_send(dev, channel, &m);
}

static int set_cycles(const struct device *dev, uint32_t channel, uint32_t period, uint32_t pulse,
		      pwm_flags_t flags)
{
	struct sim_pwm_data *data = dev->data;
	struct sim_frontend_pwm s = {.period_cycles = period, .pulse_cycles = pulse};
	bool changed = false;
	int err = 0;

	if (channel >= SIM_FRONTEND_PWM_CHANNELS || period == 0U) {
		return -EINVAL;
	}
	if ((flags & PWM_POLARITY_INVERTED) != 0U) {
		return -ENOTSUP;
	}

	K_SPINLOCK(&data->lock) {
		struct sim_frontend_pwm *now = &data->channels[channel];

		changed = (now->period_cycles != period) || (now->pulse_cycles != pulse);
		if (changed) {
			err = send(dev, channel, &s);
		}
		if (err == 0) {
			*now = s;
		}
	}
	if (err != 0) {
		LOG_ERR("%s ch%u: not sent (%d)", dev->name, channel, err);
	} else if (changed) {
		LOG_INF("%s ch%u: %u/%u cycles", dev->name, channel, pulse, period);
	}

	return err;
}

static int get_cycles_per_sec(const struct device *dev, uint32_t channel, uint64_t *cycles)
{
	const struct sim_pwm_config *config = dev->config;

	if (channel >= SIM_FRONTEND_PWM_CHANNELS) {
		return -EINVAL;
	}
	*cycles = config->frequency;

	return 0;
}

static DEVICE_API(pwm, sim_pwm_api) = {
	.set_cycles = set_cycles,
	.get_cycles_per_sec = get_cycles_per_sec,
};

int sim_pwm_send(const struct device *dev, uint32_t channel)
{
	struct sim_pwm_data *data = dev->data;
	int err = 0;

	K_SPINLOCK(&data->lock) {
		/* Else no signal yet: the application has not set one */
		if (data->channels[channel].period_cycles != 0U) {
			err = send(dev, channel, &data->channels[channel]);
		}
	}

	return err;
}

int sim_frontend_get_pwm(const struct device *dev, uint32_t channel, struct sim_frontend_pwm *state)
{
	struct sim_pwm_data *data;

	if ((dev->api != &sim_pwm_api) || (channel >= SIM_FRONTEND_PWM_CHANNELS)) {
		return -EINVAL;
	}
	data = dev->data;
	K_SPINLOCK(&data->lock) {
		*state = data->channels[channel];
	}

	return 0;
}

#define SIM_PWM(n)                                                                                 \
	BUILD_ASSERT(DT_INST_PROP(n, frequency) > 0, "zen,sim-pwm: frequency must be over 0");      \
	static const struct sim_pwm_config config_##n = {.frequency = DT_INST_PROP(n, frequency)}; \
	static struct sim_pwm_data data_##n;                                                       \
	DEVICE_DT_INST_DEFINE(n, NULL, NULL, &data_##n, &config_##n, POST_KERNEL,                  \
			      CONFIG_PWM_INIT_PRIORITY, &sim_pwm_api);

DT_INST_FOREACH_STATUS_OKAY(SIM_PWM)
