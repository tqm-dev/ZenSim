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
 * The driver: gives Cerebri the channels of a radio receiver (its alias rc, input events) from the control
 * commands that come over the network (UDP, struct packet), and the course of its automatic mode, which Cerebri
 * takes from a computer on its Ethernet. It answers the sender with where the rover is (struct telemetry).
 *
 * The first command to drive arms the motor. A speed or a steering angle drives in Cerebri's manual mode
 * (MODE_ACTUATORS: the sticks are the speed and the steering), also out of the course. When the commands stop
 * coming, the rover stops.
 */

#define DT_DRV_COMPAT zen_driver

#include <errno.h>
#include <math.h>

#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>
#include <zephyr/sys/byteorder.h>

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

/* From the command to the start of the course: Cerebri changes the mode meanwhile */
#define COURSE_DELAY_NS (200 * (int64_t)NSEC_PER_MSEC)

/* The sender is gone when no command came for so long */
#define COMMAND_MS 500

/* A control command, big-endian (samples/rover/control/link.py sends it). It holds until the next one, for
 * COMMAND_MS at the most: the sender repeats it
 */
struct packet {
	uint32_t magic;
	uint32_t sequence;  /* one more in each */
	uint16_t action;    /* enum action */
	int16_t speed;      /* mm/s, forward */
	int16_t steer_left; /* mrad, of the front wheels */
} __packed;

#define PACKET_MAGIC 0x5a524331 /* "ZRC1" */

/* The answer to the last sender, big-endian, every TELEMETRY_STEPS steps while commands come. The place is
 * Cerebri's estimate, in its own frame, the heading counterclockwise from its x axis
 */
struct telemetry {
	uint32_t magic;
	uint32_t time;    /* ms, of the rover's clock */
	uint16_t state;   /* enum state */
	int16_t heading;  /* mrad */
	int32_t place[2]; /* mm */
} __packed;

#define TELEMETRY_MAGIC 0x5a525431 /* "ZRT1" */
#define TELEMETRY_STEPS 3

enum action {
	NO_ACTION,
	COURSE,
	STOP,
};

/* The last command. m/s, rad */
static struct {
	bool linked;
	int64_t at; /* ms */
	uint32_t sequence;
	struct sockaddr_in from;
	uint16_t action;
	float speed;
	float steer_left;
} cmd;

#define MILLI(prop) ((float)DT_INST_PROP(0, prop) / 1000.0f)

static const float max_speed = MILLI(max_speed_mm_s);
static const float max_steer = MILLI(max_steer_mrad);

BUILD_ASSERT(DT_INST_PROP(0, max_speed_mm_s) <= CONFIG_CEREBRI_B3RB_MAX_VELOCITY_MM_S);
BUILD_ASSERT(DT_INST_PROP(0, max_steer_mrad) <= CONFIG_CEREBRI_B3RB_MAX_TURN_ANGLE_MRAD);

enum state {
	STOPPED, /* the motor is disarmed */
	MANUAL,
	ON_COURSE,
};

static const char *const state_names[] = {
	[STOPPED] = "stopped",
	[MANUAL] = "driven by hand",
	[ON_COURSE] = "on the course",
};

static enum state state;
static int64_t course_end; /* uptime, ns */

static int64_t now_ns(void)
{
	return k_uptime_get() * NSEC_PER_MSEC;
}

static float milli(uint16_t field)
{
	return (float)(int16_t)sys_be16_to_cpu(field) / 1000.0f;
}

static void take(const struct packet *packet, const struct sockaddr_in *from)
{
	const uint32_t sequence = sys_be32_to_cpu(packet->sequence);
	const uint16_t action = sys_be16_to_cpu(packet->action);

	if (sys_be32_to_cpu(packet->magic) != PACKET_MAGIC) {
		return;
	}
	/* Overtaken on the way by a later one */
	if (cmd.linked && ((int32_t)(sequence - cmd.sequence) <= 0)) {
		return;
	}
	if (!cmd.linked) {
		LOG_INF("commands: coming");
	}
	cmd.linked = true;
	cmd.at = k_uptime_get();
	cmd.sequence = sequence;
	cmd.from = *from;
	/* STOP goes before what else came in the same step */
	cmd.action = MAX(cmd.action, (action <= STOP) ? action : NO_ACTION);
	cmd.speed = CLAMP(milli(packet->speed), -max_speed, max_speed);
	cmd.steer_left = CLAMP(milli(packet->steer_left), -max_steer, max_steer);
}

/* Takes the commands that came since the last step: the speed and steering of the last one, the action of any */
static void receive(int sock)
{
	union {
		struct packet packet;
		uint8_t bytes[sizeof(struct packet) + 1]; /* a longer one shows */
	} in;
	struct sockaddr_in from;
	socklen_t length = sizeof(from);
	ssize_t size;

	cmd.action = NO_ACTION;
	while ((size = zsock_recvfrom(sock, &in, sizeof(in), ZSOCK_MSG_DONTWAIT, (struct sockaddr *)&from,
				      &length)) >= 0) {
		if (size == sizeof(in.packet)) {
			take(&in.packet, &from);
		}
		length = sizeof(from);
	}
	if (cmd.linked && ((k_uptime_get() - cmd.at) > COMMAND_MS)) {
		LOG_WRN("commands: none for %d ms, stopping", COMMAND_MS);
		cmd.linked = false;
		cmd.action = STOP;
		cmd.speed = 0.0f;
		cmd.steer_left = 0.0f;
	}
}

static int open_socket(void)
{
	const struct sockaddr_in here = {
		.sin_family = AF_INET,
		.sin_port = htons(CONFIG_DRIVER_PORT),
		.sin_addr.s_addr = htonl(INADDR_ANY),
	};
	const int sock = zsock_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

	if (sock < 0) {
		return -errno;
	}
	if (zsock_bind(sock, (const struct sockaddr *)&here, sizeof(here)) != 0) {
		const int err = -errno;

		(void)zsock_close(sock);
		return err;
	}
	return sock;
}

static void enter(enum state to)
{
	if (to != state) {
		LOG_INF("%s", state_names[to]);
	}
	state = to;
}

static int32_t to_milli(double v)
{
	return (int32_t)sys_cpu_to_be32((uint32_t)lround(v * 1000.0));
}

static void answer(int sock)
{
	static synapse_pb_Odometry estimate;
	const synapse_pb_Quaternion *q = &estimate.pose.orientation;
	struct telemetry msg;
	double heading;

	if (zros_topic_read(&topic_odometry_estimator, &estimate) != 0) {
		return;
	}
	heading = atan2(2.0 * ((q->w * q->z) + (q->x * q->y)), 1.0 - (2.0 * ((q->y * q->y) + (q->z * q->z))));
	msg = (struct telemetry){
		.magic = sys_cpu_to_be32(TELEMETRY_MAGIC),
		.time = sys_cpu_to_be32(k_uptime_get_32()),
		.state = sys_cpu_to_be16(state),
		.heading = (int16_t)sys_cpu_to_be16((uint16_t)lround(heading * 1000.0)),
		.place = {to_milli(estimate.pose.position.x), to_milli(estimate.pose.position.y)},
	};
	/* One that does not get through is followed by the next */
	(void)zsock_sendto(sock, &msg, sizeof(msg), ZSOCK_MSG_DONTWAIT, (struct sockaddr *)&cmd.from,
			   sizeof(cmd.from));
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
	if (cmd.action == STOP) {
		enter(STOPPED);
	} else if ((cmd.speed != 0.0f) || (cmd.steer_left != 0.0f)) {
		enter(MANUAL);
	} else if ((cmd.action == COURSE) && (state != ON_COURSE)) {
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
	const int sock = open_socket();

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	if (sock < 0) {
		LOG_ERR("UDP port %d: %d", CONFIG_DRIVER_PORT, sock);
		return;
	}
	LOG_INF("ready: %s, commands on UDP port %d", state_names[state], CONFIG_DRIVER_PORT);

	for (int step = 0;; step++) {
		receive(sock);
		drive();

		send(dev, CH_RIGHT_STICK_RIGHT, (state == MANUAL) ? (-cmd.steer_left / FULL_STEER) : 0.0f, false);
		send(dev, CH_LEFT_STICK_UP, (state == MANUAL) ? (cmd.speed / FULL_SPEED) : 0.0f, false);
		/* Switch A: armed; B up and C: up the manual mode, down the automatic one; D up: the sticks
		 * drive in the manual mode
		 */
		send(dev, CH_SWA_DOWN, (state != STOPPED) ? 1.0f : -1.0f, false);
		send(dev, CH_SWB_DOWN, -1.0f, false);
		send(dev, CH_SWC_DOWN, (state == ON_COURSE) ? 1.0f : -1.0f, false);
		send(dev, CH_SWD_DOWN, -1.0f, true);
		if (cmd.linked && ((step % TELEMETRY_STEPS) == 0)) {
			answer(sock);
		}
		k_msleep(PERIOD_MS);
	}
}

/* Below Cerebri's control loops, above the link to the backend */
K_THREAD_DEFINE(driver, 4096, driver_thread, NULL, NULL, NULL, 5, 0, 0);

/* What Cerebri looks up as its receiver */
DEVICE_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL, CONFIG_INPUT_INIT_PRIORITY, NULL);
