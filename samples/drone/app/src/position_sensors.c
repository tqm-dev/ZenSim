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
 * What Cerebri's estimator needs besides the IMU, from the simulated sensors, at each sample of the range
 * finder and optical flow sensor:
 *
 *   topic_magnetic_field: the magnetometer's
 *   topic_odometry_ethernet: the place (Cerebri has it from cameras round the room, over Ethernet). x and y are
 *     the position sensor's, the same for all the drones; the height is the range
 *
 * With no floor in the sensor's range, the height goes on with the velocity Cerebri estimates.
 */

#define DT_DRV_COMPAT zen_position_sensors

#include <zen/sim_sensors.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <synapse_topic_list.h>

LOG_MODULE_REGISTER(position_sensors, CONFIG_PILOT_LOG_LEVEL);

static const struct device *const flow = DEVICE_DT_GET(DT_INST_PHANDLE(0, flow));
static const struct device *const mag = DEVICE_DT_GET(DT_INST_PHANDLE(0, magnetometer));

static const struct device *const position = DEVICE_DT_GET(DT_INST_PHANDLE(0, position));

static K_SEM_DEFINE(sampled, 0, 1);

static void on_flow(const struct device *dev, const struct sensor_trigger *trigger)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(trigger);

	k_sem_give(&sampled);
}

/* v of the body's frame in the world's */
static void to_world(const synapse_pb_Quaternion *q, const double v[3], double out[3])
{
	const double t[3] = {
		2.0 * ((q->y * v[2]) - (q->z * v[1])),
		2.0 * ((q->z * v[0]) - (q->x * v[2])),
		2.0 * ((q->x * v[1]) - (q->y * v[0])),
	};

	out[0] = v[0] + (q->w * t[0]) + ((q->y * t[2]) - (q->z * t[1]));
	out[1] = v[1] + (q->w * t[1]) + ((q->z * t[0]) - (q->x * t[2]));
	out[2] = v[2] + (q->w * t[2]) + ((q->x * t[1]) - (q->y * t[0]));
}

static void publish_field(void)
{
	static synapse_pb_MagneticField msg = {
		.has_stamp = true,
		.frame_id = "base_link",
		.has_magnetic_field = true,
	};
	struct sensor_value field[3];

	if ((sensor_sample_fetch(mag) != 0) ||
	    (sensor_channel_get(mag, SENSOR_CHAN_MAGN_XYZ, field) != 0)) {
		return;
	}
	msg.magnetic_field.x = sensor_value_to_double(&field[0]);
	msg.magnetic_field.y = sensor_value_to_double(&field[1]);
	msg.magnetic_field.z = sensor_value_to_double(&field[2]);
	stamp_msg(&msg.stamp, k_uptime_ticks());
	(void)zros_topic_publish(&topic_magnetic_field, &msg);
}

/* dt: s since the last one */
static void publish_place(double dt)
{
	static synapse_pb_Odometry msg = {
		.has_stamp = true,
		.frame_id = "odom",
		.child_frame_id = "base_link",
		.has_pose = true,
		.pose = {
			.has_position = true,
			.has_orientation = true,
			.orientation = {.w = 1.0},
		},
	};
	static synapse_pb_Odometry estimate;
	struct sensor_value range;
	struct sensor_value at[3];
	double body[3];
	double world[3];
	bool floor;

	if ((sensor_sample_fetch(position) != 0) ||
	    (sensor_channel_get(position, (enum sensor_channel)SIM_SENSOR_CHAN_PLACE_XYZ, at) != 0)) {
		return;
	}
	if ((zros_topic_read(&topic_odometry_estimator, &estimate) != 0) || !estimate.has_pose) {
		/* Not running yet: level */
		estimate = (synapse_pb_Odometry){.pose.orientation.w = 1.0};
	}
	body[0] = estimate.twist.linear.x;
	body[1] = estimate.twist.linear.y;
	body[2] = estimate.twist.linear.z;

	floor = (sensor_sample_fetch(flow) == 0) &&
		(sensor_channel_get(flow, SENSOR_CHAN_DISTANCE, &range) == 0);
	msg.pose.position.x = sensor_value_to_double(&at[0]);
	msg.pose.position.y = sensor_value_to_double(&at[1]);
	if (floor) {
		const synapse_pb_Quaternion *q = &estimate.pose.orientation;

		/* The range is along the body's -z */
		msg.pose.position.z = sensor_value_to_double(&range) *
				      (1.0 - (2.0 * ((q->x * q->x) + (q->y * q->y))));
	} else {
		to_world(&estimate.pose.orientation, body, world);
		msg.pose.position.z += world[2] * dt;
	}
	stamp_msg(&msg.stamp, k_uptime_ticks());
	(void)zros_topic_publish(&topic_odometry_ethernet, &msg);
}

static void position_sensors_thread(void *p1, void *p2, void *p3)
{
	static const struct sensor_trigger trigger = {
		.type = SENSOR_TRIG_DATA_READY,
		.chan = SENSOR_CHAN_ALL,
	};
	int64_t last = 0;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	if (!device_is_ready(mag) || !device_is_ready(flow) || !device_is_ready(position) ||
	    (sensor_trigger_set(flow, &trigger, on_flow) != 0)) {
		LOG_ERR("%s, %s, %s: not ready", mag->name, flow->name, position->name);
		return;
	}

	for (;;) {
		int64_t now;

		(void)k_sem_take(&sampled, K_FOREVER);
		now = k_uptime_ticks();
		publish_field();
		/* No step after a break (the link's) */
		publish_place(MIN((double)(now - last) / CONFIG_SYS_CLOCK_TICKS_PER_SEC, 0.1));
		last = now;
	}
}

/* With Cerebri's own sensors: above its control loops */
K_THREAD_DEFINE(position_sensors, 3072, position_sensors_thread, NULL, NULL, NULL, 2, 0, 0);
