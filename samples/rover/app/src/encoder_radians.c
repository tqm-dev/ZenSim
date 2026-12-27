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

/* zen,encoder-radians: Cerebri takes the rotation of the wheels' encoder in radians, as the driver of the B3RB's
 * (nxp,qdec-s32) gives it. The sensor API, and so the simulated encoder, has degrees.
 */

#define DT_DRV_COMPAT zen_encoder_radians

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>

struct encoder_radians_config {
	const struct device *encoder;
};

static int fetch(const struct device *dev, enum sensor_channel chan)
{
	const struct encoder_radians_config *config = dev->config;

	return sensor_sample_fetch_chan(config->encoder, chan);
}

static int get(const struct device *dev, enum sensor_channel chan, struct sensor_value *val)
{
	const struct encoder_radians_config *config = dev->config;
	struct sensor_value degrees;
	int ret;

	if (chan != SENSOR_CHAN_ROTATION) {
		return -ENOTSUP;
	}
	ret = sensor_channel_get(config->encoder, chan, &degrees);
	if (ret != 0) {
		return ret;
	}
	return sensor_value_from_double(val, sensor_value_to_double(&degrees) * (3.14159265358979 / 180.0));
}

static DEVICE_API(sensor, encoder_radians_api) = {
	.sample_fetch = fetch,
	.channel_get = get,
};

#define ENCODER_RADIANS(n)                                                                         \
	static const struct encoder_radians_config config_##n = {                                  \
		.encoder = DEVICE_DT_GET(DT_INST_PHANDLE(n, encoder)),                             \
	};                                                                                         \
	SENSOR_DEVICE_DT_INST_DEFINE(n, NULL, NULL, NULL, &config_##n, POST_KERNEL,                \
				     CONFIG_SENSOR_INIT_PRIORITY, &encoder_radians_api);

DT_INST_FOREACH_STATUS_OKAY(ENCODER_RADIANS)
