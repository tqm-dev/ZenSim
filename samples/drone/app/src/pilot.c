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
 * The pilot: gives Cerebri the channels of a radio receiver (its alias rc, input events) from the buttons.
 *
 * It flies in Cerebri's velocity mode, where the sticks are speeds and Cerebri holds the place and the
 * height with them centred. What the pilot adds: arming, climbing to a height at the takeoff, limits of
 * the height, and stopping the motors after the landing.
 */

#define DT_DRV_COMPAT zen_pilot

#include <math.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>

#include <synapse_topic_list.h>

#include "input_mapping.h"

LOG_MODULE_REGISTER(pilot, CONFIG_PILOT_LOG_LEVEL);

/* Full sticks in the velocity mode (cyecca's rdd2.py, derive_input_velocity): m/s, m/s, rad/s */
#define FULL_SPEED 2.0f
#define FULL_CLIMB 1.0f
#define FULL_TURN  1.0471976f

/* A channel's value (-1 to 1) as an input event (Cerebri's drivers/sense/rc) */
#define RC_CENTER 1024
#define RC_SCALE  784.0f

#define PERIOD_MS 20
#define PERIOD_S  (PERIOD_MS / 1000.0f)

/* Before the takeoff: Cerebri's estimator starts anew, then the motors are armed */
#define SETTLE_S      0.6f
#define ARMING_S      0.4f
/* 1/s: slows the climb near its end */
#define HEIGHT_P      2.0f
#define MIN_HEIGHT    0.3f
/* m: so low is on the ground, and landed after this long */
#define GROUND_HEIGHT 0.02f
#define LANDED_S      0.3f
#define LANDING_SPEED 0.35f
/* m: a change of the height in one step that no flight makes: the drone was moved by hand */
#define JUMP          0.3f
/* The cosine of the tilt of a drone that has turned over */
#define FALLEN        0.5f
/* The position sensors are gone when none came for so long */
#define SENSORS_MS    200

enum button {
	TAKE_OFF,
	LAND,
	FORWARD,
	BACK,
	LEFT,
	RIGHT,
	TURN_LEFT,
	TURN_RIGHT,
	UP,
	DOWN,
	BUTTONS,
};

#define BUTTON(node, prop, idx) GPIO_DT_SPEC_GET(DT_PHANDLE_BY_IDX(node, prop, idx), gpios)

static const struct gpio_dt_spec buttons[] = {DT_INST_FOREACH_PROP_ELEM_SEP(0, buttons, BUTTON, (,))};
BUILD_ASSERT(ARRAY_SIZE(buttons) == BUTTONS);

#define MILLI(prop) ((float)DT_INST_PROP(0, prop) / 1000.0f)

static const float takeoff_height = MILLI(takeoff_height_mm);
static const float max_height = MILLI(max_height_mm);
static const float move_speed = MILLI(speed_mm_s);
static const float climb_speed = MILLI(climb_mm_s);
static const float turn_speed = MILLI(turn_mrad_s);

enum state {
	ON_GROUND,
	SETTLING,
	ARMING,
	CLIMBING, /* to the takeoff height */
	FLYING,
	LANDING,
};

static const char *const state_names[] = {
	[ON_GROUND] = "on the ground", [SETTLING] = "settling", [ARMING] = "arming",
	[CLIMBING] = "climbing",       [FLYING] = "flying",     [LANDING] = "landing",
};

static struct {
	enum state state;
	float since;  /* s in the state (LANDING: on the ground) */
	float ground; /* the sensor's height on the ground, m */
	float height; /* above that */
	float goal;   /* the height Cerebri holds, above the ground */
	float level;  /* the cosine of the tilt */
	bool upright; /* standing still on its feet */
} p;

static bool held(enum button b)
{
	return gpio_pin_get_dt(&buttons[b]) > 0;
}

/* -1, 0 or 1 */
static float pair(enum button more, enum button less)
{
	return (float)held(more) - (float)held(less);
}

static void enter(enum state state)
{
	LOG_INF("%s (height %d mm)", state_names[state], (int)(p.height * 1000.0f));
	p.state = state;
	p.since = 0.0f;
}

static void send(const struct device *dev, int channel, float value, bool last)
{
	(void)input_report_abs(dev, (uint16_t)(channel + 1),
			       RC_CENTER + (int32_t)lroundf(CLAMP(value, -1.0f, 1.0f) * RC_SCALE), last,
			       K_FOREVER);
}

/* Reads what the pilot needs to know. False without fresh samples of the height */
static bool look(void)
{
	static synapse_pb_Odometry place;
	static synapse_pb_Odometry estimate;
	static synapse_pb_Vector3 goal;
	static synapse_pb_Imu imu;
	const synapse_pb_Quaternion *q = &estimate.pose.orientation;
	int64_t at;

	if ((zros_topic_read(&topic_odometry_ethernet, &place) != 0) ||
	    (zros_topic_read(&topic_odometry_estimator, &estimate) != 0) ||
	    (zros_topic_read(&topic_position_sp, &goal) != 0) ||
	    (zros_topic_read(&topic_imu, &imu) != 0)) {
		return false;
	}
	at = (place.stamp.seconds * MSEC_PER_SEC) + (place.stamp.nanos / NSEC_PER_MSEC);
	if (!place.has_stamp || ((k_uptime_get() - at) > SENSORS_MS)) {
		return false;
	}

	if (p.state <= SETTLING) {
		p.ground = (float)place.pose.position.z;
	}
	p.height = (float)place.pose.position.z - p.ground;
	p.goal = (float)goal.z - p.ground;
	p.level = 1.0f - (2.0f * (float)((q->x * q->x) + (q->y * q->y)));
	p.upright = imu.linear_acceleration.z > 9.0;
	return true;
}

/* The estimator starts from the magnetic field and level: what it had before may be wrong, when the drone
 * was turned over or moved by hand
 */
static void estimator(const char *command)
{
	if (shell_execute_cmd(NULL, command) != 0) {
		LOG_ERR("%s: failed", command);
	}
}

/* One step. Returns the climb stick, m/s; the drone is armed in the states from ARMING on */
static float fly(void)
{
	const float before = p.height;
	const bool seen = look();

	p.since += PERIOD_S;
	if (p.state >= ARMING) {
		if (!seen) {
			LOG_WRN("no samples of the height: motors off");
			enter(ON_GROUND);
		} else if ((fabsf(p.height - before) > JUMP) || (p.level < FALLEN)) {
			LOG_WRN("moved by hand or turned over: motors off");
			enter(ON_GROUND);
		}
	}

	switch (p.state) {
	case ON_GROUND:
		if (seen && held(TAKE_OFF) && !held(LAND) && p.upright) {
			estimator("rdd2_estimate stop");
			enter(SETTLING);
		}
		return 0.0f;
	case SETTLING:
		if (p.since < SETTLE_S) {
			/* It stops at its next sample of the IMU, well within this */
			if ((p.since >= (SETTLE_S / 4.0f)) && ((p.since - PERIOD_S) < (SETTLE_S / 4.0f))) {
				estimator("rdd2_estimate start");
			}
		} else {
			enter(ARMING);
		}
		return 0.0f;
	case ARMING:
		if (p.since > ARMING_S) {
			enter(CLIMBING);
		}
		return 0.0f;
	case CLIMBING:
		if (held(LAND)) {
			enter(LANDING);
		} else if (p.goal > (takeoff_height - 0.01f)) {
			enter(FLYING);
		}
		return MIN(HEIGHT_P * (takeoff_height - p.goal), climb_speed);
	case FLYING:
		if (held(LAND)) {
			enter(LANDING);
		}
		return CLAMP(pair(UP, DOWN) * climb_speed, HEIGHT_P * (MIN_HEIGHT - p.goal),
			     HEIGHT_P * (max_height - p.goal));
	case LANDING:
		if (p.height > GROUND_HEIGHT) {
			p.since = 0.0f;
		} else if (p.since > LANDED_S) {
			enter(ON_GROUND);
		}
		if (held(TAKE_OFF) && !held(LAND)) {
			enter(CLIMBING);
		}
		return -LANDING_SPEED;
	}

	return 0.0f;
}

static void pilot_thread(void *p1, void *p2, void *p3)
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
	LOG_INF("ready: %s", state_names[p.state]);

	for (;;) {
		const float climb = fly();
		const bool armed = p.state >= ARMING;
		const float steer = (p.state >= CLIMBING) ? 1.0f : 0.0f;

		send(dev, CH_RIGHT_STICK_RIGHT, steer * pair(RIGHT, LEFT) * move_speed / FULL_SPEED, false);
		send(dev, CH_RIGHT_STICK_UP, steer * pair(FORWARD, BACK) * move_speed / FULL_SPEED, false);
		send(dev, CH_LEFT_STICK_UP, climb / FULL_CLIMB, false);
		send(dev, CH_LEFT_STICK_RIGHT, steer * pair(TURN_RIGHT, TURN_LEFT) * turn_speed / FULL_TURN,
		     false);
		/* Switch A: armed; B up and C: up the attitude mode, in the middle the velocity mode; D up:
		 * the sticks steer
		 */
		send(dev, CH_SWA_DOWN, armed ? 1.0f : -1.0f, false);
		send(dev, CH_SWB_DOWN, -1.0f, false);
		send(dev, CH_SWC_DOWN, armed ? 0.0f : -1.0f, false);
		send(dev, CH_SWD_DOWN, -1.0f, true);
		k_msleep(PERIOD_MS);
	}
}

/* Below Cerebri's control loops, above the link to the backend */
K_THREAD_DEFINE(pilot, 3072, pilot_thread, NULL, NULL, NULL, 5, 0, 0);

/* What Cerebri looks up as its receiver */
DEVICE_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL, CONFIG_INPUT_INIT_PRIORITY, NULL);
