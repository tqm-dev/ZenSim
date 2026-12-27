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
 * The driver: gives Cerebri the channels of a radio receiver (its alias rc, input events) from the buttons, and
 * the course of its automatic mode, which Cerebri takes from a computer on its Ethernet.
 *
 * The first button arms the motor. Forward, back, left and right drive in Cerebri's manual mode
 * (MODE_ACTUATORS: the sticks are the speed and the steering), also out of the course.
 */

#define DT_DRV_COMPAT zen_driver

#include <math.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <synapse_topic_list.h>

#include "course.h"
#include "input_mapping.h"

LOG_MODULE_REGISTER(driver, CONFIG_DRIVER_LOG_LEVEL);

/* Full sticks in the manual mode: m/s, rad */
#define FULL_SPEED (CONFIG_CEREBRI_B3RB_MAX_VELOCITY_MM_S / 1000.0f)
#define FULL_STEER (CONFIG_CEREBRI_B3RB_MAX_TURN_ANGLE_MRAD / 1000.0f)

/* A channel's value (-1 to 1) as an input event (Cerebri's drivers/sense/rc) */
#define RC_CENTER 1024
#define RC_SCALE  784.0f

#define PERIOD_MS 20

/* From the button to the start of the course: Cerebri changes the mode meanwhile */
#define COURSE_DELAY_NS (200 * (int64_t)NSEC_PER_MSEC)

enum button {
	FORWARD,
	BACK,
	LEFT,
	RIGHT,
	COURSE,
	STOP,
	BUTTONS,
};

#define BUTTON(node, prop, idx) GPIO_DT_SPEC_GET(DT_PHANDLE_BY_IDX(node, prop, idx), gpios)

static const struct gpio_dt_spec buttons[] = {DT_INST_FOREACH_PROP_ELEM_SEP(0, buttons, BUTTON, (,))};
BUILD_ASSERT(ARRAY_SIZE(buttons) == BUTTONS);

#define MILLI(prop) ((float)DT_INST_PROP(0, prop) / 1000.0f)

static const float speed = MILLI(speed_mm_s);
static const float steer = MILLI(steer_mrad);

BUILD_ASSERT(DT_INST_PROP(0, speed_mm_s) <= CONFIG_CEREBRI_B3RB_MAX_VELOCITY_MM_S);
BUILD_ASSERT(DT_INST_PROP(0, steer_mrad) <= CONFIG_CEREBRI_B3RB_MAX_TURN_ANGLE_MRAD);

enum state {
	STOPPED, /* the motor is disarmed */
	MANUAL,
	ON_COURSE,
};

static const char *const state_names[] = {
	[STOPPED] = "stopped",
	[MANUAL] = "driven by the buttons",
	[ON_COURSE] = "on the course",
};

static enum state state;
static int64_t course_end; /* uptime, ns */

static int64_t now_ns(void)
{
	return k_uptime_get() * NSEC_PER_MSEC;
}

static bool held(enum button b)
{
	return gpio_pin_get_dt(&buttons[b]) > 0;
}

/* -1, 0 or 1 */
static float pair(enum button more, enum button less)
{
	return (float)held(more) - (float)held(less);
}

static void enter(enum state to)
{
	if (to != state) {
		LOG_INF("%s", state_names[to]);
	}
	state = to;
}

/* From where Cerebri's estimator has the rover now */
static bool start_course(void)
{
	static synapse_pb_BezierTrajectory course;
	static synapse_pb_Odometry estimate;
	const int64_t at = now_ns() + COURSE_DELAY_NS;

	/* Without samples of the sensors yet, the orientation is all 0 */
	if ((zros_topic_read(&topic_odometry_estimator, &estimate) != 0) || !estimate.has_stamp ||
	    ((estimate.pose.orientation.w == 0.0) && (estimate.pose.orientation.z == 0.0))) {
		LOG_WRN("no estimate of the place yet");
		return false;
	}
	course_end = course_make(&course, &estimate.pose, (double)MILLI(course_radius_mm),
				 (double)MILLI(course_speed_mm_s), at);
	return zros_topic_publish(&topic_bezier_trajectory_ethernet, &course) == 0;
}

static void drive(void)
{
	if (held(STOP)) {
		enter(STOPPED);
	} else if (held(FORWARD) || held(BACK) || held(LEFT) || held(RIGHT)) {
		enter(MANUAL);
	} else if (held(COURSE) && (state != ON_COURSE)) {
		if (start_course()) {
			enter(ON_COURSE);
		}
	} else if ((state == ON_COURSE) && (now_ns() > course_end)) {
		LOG_INF("the course is done");
		enter(STOPPED);
	}
}

static void send(const struct device *dev, int channel, float value, bool last)
{
	(void)input_report_abs(dev, (uint16_t)(channel + 1),
			       RC_CENTER + (int32_t)lroundf(CLAMP(value, -1.0f, 1.0f) * RC_SCALE), last,
			       K_FOREVER);
}

static void driver_thread(void *p1, void *p2, void *p3)
{
	const struct device *const dev = DEVICE_DT_INST_GET(0);

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	ARRAY_FOR_EACH_PTR(buttons, b) {
		if (!gpio_is_ready_dt(b) || (gpio_pin_configure_dt(b, GPIO_INPUT) != 0)) {
			LOG_ERR("%s pin %u: not ready", b->port->name, b->pin);
			return;
		}
	}
	LOG_INF("ready: %s", state_names[state]);

	for (;;) {
		drive();

		send(dev, CH_RIGHT_STICK_RIGHT,
		     (state == MANUAL) ? (pair(RIGHT, LEFT) * steer / FULL_STEER) : 0.0f, false);
		send(dev, CH_LEFT_STICK_UP,
		     (state == MANUAL) ? (pair(FORWARD, BACK) * speed / FULL_SPEED) : 0.0f, false);
		/* Switch A: armed; B up and C: up the manual mode, down the automatic one; D up: the sticks
		 * drive in the manual mode
		 */
		send(dev, CH_SWA_DOWN, (state != STOPPED) ? 1.0f : -1.0f, false);
		send(dev, CH_SWB_DOWN, -1.0f, false);
		send(dev, CH_SWC_DOWN, (state == ON_COURSE) ? 1.0f : -1.0f, false);
		send(dev, CH_SWD_DOWN, -1.0f, true);
		k_msleep(PERIOD_MS);
	}
}

/* Below Cerebri's control loops, above the link to the backend */
K_THREAD_DEFINE(driver, 3072, driver_thread, NULL, NULL, NULL, 5, 0, 0);

/* What Cerebri looks up as its receiver */
DEVICE_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL, CONFIG_INPUT_INIT_PRIORITY, NULL);
