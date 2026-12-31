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
 * Simulated motion sensors: sensor drivers (Zephyr's sensor API) whose samples come from the
 * simulation backend (sim_link.c). All have the data-ready trigger; its handler runs in the link's
 * thread, so it should only wake another one.
 *
 * zen,sim-imu: SENSOR_CHAN_ACCEL_XYZ (m/s^2, at rest +g upwards) and SENSOR_CHAN_GYRO_XYZ (rad/s), and
 * SIM_SENSOR_CHAN_COUNT.
 * zen,sim-optical-flow: SENSOR_CHAN_DISTANCE (m, along the sensor's -z) and
 * SIM_SENSOR_CHAN_VELOCITY_XY (m/s, the sensor's own along its x and y). sensor_sample_fetch() gives
 * -ENODATA while there is nothing within its range.
 * zen,sim-magnetometer: SENSOR_CHAN_MAGN_XYZ (G).
 * zen,sim-position: SIM_SENSOR_CHAN_PLACE_XYZ (m, in the world of the simulation).
 * zen,sim-encoder: SENSOR_CHAN_ROTATION (degrees), over all the turns.
 */

#ifndef ZEN_SIM_SENSORS_H_
#define ZEN_SIM_SENSORS_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>

enum sim_sensor_channel {
	/* One value: the number of the sample (val1), counted from the start of the link's session.
	 * Two samples are the difference times the sensor's period apart
	 */
	SIM_SENSOR_CHAN_COUNT = SENSOR_CHAN_PRIV_START,
	/* Two values */
	SIM_SENSOR_CHAN_VELOCITY_XY,
	/* Three values */
	SIM_SENSOR_CHAN_PLACE_XYZ,
};

/* For the link: a new sample. In millionths (um/s^2, urad/s, um, um/s, uG) */
void sim_imu_sample(const struct device *dev, int32_t count, const int32_t accel[3],
		    const int32_t gyro[3]);
void sim_optical_flow_sample(const struct device *dev, bool valid, int32_t distance,
			     const int32_t velocity[2]);
void sim_magnetometer_sample(const struct device *dev, const int32_t field[3]);
void sim_position_sample(const struct device *dev, const int32_t place[3]);
/* In counts */
void sim_encoder_sample(const struct device *dev, int32_t position);

#endif /* ZEN_SIM_SENSORS_H_ */
