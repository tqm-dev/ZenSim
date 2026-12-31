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
#include <string.h>

#include <zen/sim_sensors.h>
#include <zephyr/kernel.h>

/* The values of a sample: accel and gyro, distance and velocity, or field (millionths), or position
 * (counts)
 */
struct sample {
	int32_t count;
	bool valid;
	int32_t v[6];
};

struct sim_sensor_data {
	struct k_spinlock lock;
	struct sample latest;  /* from the backend */
	struct sample fetched; /* sensor_sample_fetch() */
	sensor_trigger_handler_t handler;
	const struct sensor_trigger *trigger;
};

static void new_sample(const struct device *dev, const struct sample *s)
{
	struct sim_sensor_data *data = dev->data;
	sensor_trigger_handler_t handler;
	const struct sensor_trigger *trigger;

	K_SPINLOCK(&data->lock) {
		data->latest = *s;
		handler = data->handler;
		trigger = data->trigger;
	}
	if (handler != NULL) {
		handler(dev, trigger);
	}
}

void sim_imu_sample(const struct device *dev, int32_t count, const int32_t accel[3],
		    const int32_t gyro[3])
{
	struct sample s = {.count = count, .valid = true};

	memcpy(&s.v[0], accel, 3 * sizeof(int32_t));
	memcpy(&s.v[3], gyro, 3 * sizeof(int32_t));
	new_sample(dev, &s);
}

void sim_optical_flow_sample(const struct device *dev, bool valid, int32_t distance,
			     const int32_t velocity[2])
{
	struct sample s = {.valid = valid, .v = {distance, velocity[0], velocity[1]}};

	new_sample(dev, &s);
}

void sim_magnetometer_sample(const struct device *dev, const int32_t field[3])
{
	struct sample s = {.valid = true};

	memcpy(s.v, field, 3 * sizeof(int32_t));
	new_sample(dev, &s);
}

void sim_position_sample(const struct device *dev, const int32_t place[3])
{
	struct sample s = {.valid = true};

	memcpy(s.v, place, 3 * sizeof(int32_t));
	new_sample(dev, &s);
}

void sim_encoder_sample(const struct device *dev, int32_t position)
{
	struct sample s = {.valid = true, .v = {position}};

	new_sample(dev, &s);
}

static int fetch(const struct device *dev, enum sensor_channel chan)
{
	struct sim_sensor_data *data = dev->data;
	int ret = 0;

	ARG_UNUSED(chan);

	K_SPINLOCK(&data->lock) {
		if (data->latest.valid) {
			data->fetched = data->latest;
		} else {
			ret = -ENODATA;
		}
	}

	return ret;
}

static void put(struct sensor_value *val, const int32_t *micro, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		(void)sensor_value_from_micro(&val[i], micro[i]);
	}
}

static int imu_get(const struct device *dev, enum sensor_channel chan, struct sensor_value *val)
{
	const struct sim_sensor_data *data = dev->data;

	switch ((int)chan) {
	case SENSOR_CHAN_ACCEL_XYZ:
		put(val, &data->fetched.v[0], 3);
		return 0;
	case SENSOR_CHAN_GYRO_XYZ:
		put(val, &data->fetched.v[3], 3);
		return 0;
	case SIM_SENSOR_CHAN_COUNT:
		*val = (struct sensor_value){.val1 = data->fetched.count};
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int flow_get(const struct device *dev, enum sensor_channel chan, struct sensor_value *val)
{
	const struct sim_sensor_data *data = dev->data;

	switch ((int)chan) {
	case SENSOR_CHAN_DISTANCE:
		put(val, &data->fetched.v[0], 1);
		return 0;
	case SIM_SENSOR_CHAN_VELOCITY_XY:
		put(val, &data->fetched.v[1], 2);
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int mag_get(const struct device *dev, enum sensor_channel chan, struct sensor_value *val)
{
	const struct sim_sensor_data *data = dev->data;

	if (chan != SENSOR_CHAN_MAGN_XYZ) {
		return -ENOTSUP;
	}
	put(val, &data->fetched.v[0], 3);
	return 0;
}

static int position_get(const struct device *dev, enum sensor_channel chan, struct sensor_value *val)
{
	const struct sim_sensor_data *data = dev->data;

	if ((int)chan != SIM_SENSOR_CHAN_PLACE_XYZ) {
		return -ENOTSUP;
	}
	put(val, &data->fetched.v[0], 3);
	return 0;
}

struct sim_encoder_config {
	uint32_t counts_per_rev;
};

static int encoder_get(const struct device *dev, enum sensor_channel chan, struct sensor_value *val)
{
	const struct sim_sensor_data *data = dev->data;
	const struct sim_encoder_config *config = dev->config;

	if (chan != SENSOR_CHAN_ROTATION) {
		return -ENOTSUP;
	}
	return sensor_value_from_micro(val, data->fetched.v[0] * 360000000LL / config->counts_per_rev);
}

static int trigger_set(const struct device *dev, const struct sensor_trigger *trig,
		       sensor_trigger_handler_t handler)
{
	struct sim_sensor_data *data = dev->data;

	if (trig->type != SENSOR_TRIG_DATA_READY) {
		return -ENOTSUP;
	}
	K_SPINLOCK(&data->lock) {
		data->handler = handler;
		data->trigger = trig;
	}

	return 0;
}

static DEVICE_API(sensor, imu_api) = {
	.sample_fetch = fetch,
	.channel_get = imu_get,
	.trigger_set = trigger_set,
};

static DEVICE_API(sensor, flow_api) = {
	.sample_fetch = fetch,
	.channel_get = flow_get,
	.trigger_set = trigger_set,
};

static DEVICE_API(sensor, mag_api) = {
	.sample_fetch = fetch,
	.channel_get = mag_get,
	.trigger_set = trigger_set,
};

static DEVICE_API(sensor, position_api) = {
	.sample_fetch = fetch,
	.channel_get = position_get,
	.trigger_set = trigger_set,
};

static DEVICE_API(sensor, encoder_api) = {
	.sample_fetch = fetch,
	.channel_get = encoder_get,
	.trigger_set = trigger_set,
};

#define SIM_SENSOR(node, config, api)                                                              \
	static struct sim_sensor_data _CONCAT(sim_sensor_data_, DT_DEP_ORD(node));                             \
	SENSOR_DEVICE_DT_DEFINE(node, NULL, NULL, &_CONCAT(sim_sensor_data_, DT_DEP_ORD(node)), config,        \
				POST_KERNEL, CONFIG_SENSOR_INIT_PRIORITY, api);

#define SIM_IMU(node)  SIM_SENSOR(node, NULL, &imu_api)
#define SIM_FLOW(node) SIM_SENSOR(node, NULL, &flow_api)
#define SIM_MAG(node)  SIM_SENSOR(node, NULL, &mag_api)
#define SIM_POSITION(node) SIM_SENSOR(node, NULL, &position_api)
#define SIM_ENCODER(node)                                                                          \
	static const struct sim_encoder_config _CONCAT(sim_encoder_config_, DT_DEP_ORD(node)) = {  \
		.counts_per_rev = DT_PROP(node, counts_per_revolution),                            \
	};                                                                                         \
	SIM_SENSOR(node, &_CONCAT(sim_encoder_config_, DT_DEP_ORD(node)), &encoder_api)

DT_FOREACH_STATUS_OKAY(zen_sim_imu, SIM_IMU)
DT_FOREACH_STATUS_OKAY(zen_sim_optical_flow, SIM_FLOW)
DT_FOREACH_STATUS_OKAY(zen_sim_magnetometer, SIM_MAG)
DT_FOREACH_STATUS_OKAY(zen_sim_position, SIM_POSITION)
DT_FOREACH_STATUS_OKAY(zen_sim_encoder, SIM_ENCODER)
