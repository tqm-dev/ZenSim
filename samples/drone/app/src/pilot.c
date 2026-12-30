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
 * The pilot: gives Cerebri the channels of a radio receiver (its alias rc, input events) from the control
 * commands that come over the network (UDP, struct packet): on this board Ethernet, in place of Wi-Fi.
 *
 * It flies in Cerebri's velocity mode, where the sticks are speeds and Cerebri holds the place and the
 * height with them centred. What the pilot adds: arming, climbing to a height at the takeoff, limits of
 * the height and the speeds, holding the place when the commands stop coming, and stopping the motors after
 * the landing. It answers the sender with where the drone is (struct telemetry).
 */

#define DT_DRV_COMPAT zen_pilot

#include <errno.h>
#include <math.h>

#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/byteorder.h>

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
/* The sender is gone when no command came for so long: the sticks are centred */
#define COMMAND_MS    500

/* A control command, big-endian (samples/drone/control/server.py sends it). It holds until the next one, for
 * COMMAND_MS at the most: the sender repeats it
 */
struct packet {
	uint32_t magic;
	uint32_t sequence; /* one more in each */
	uint16_t action;   /* enum action */
	int16_t forward;   /* mm/s, in the drone's heading */
	int16_t left;      /* mm/s */
	int16_t up;        /* mm/s */
	int16_t turn_left; /* mrad/s */
} __packed;

#define PACKET_MAGIC 0x5a444331 /* "ZDC1" */

/* The answer to the last sender, big-endian, every TELEMETRY_STEPS steps while commands come. The places are
 * Cerebri's estimate, in its own frame (z: above the ground), the headings counterclockwise from its x axis.
 * The goals are what Cerebri holds the drone at
 */
struct telemetry {
	uint32_t magic;
	uint32_t time;     /* ms, of the drone's clock */
	uint16_t state;    /* enum state */
	int16_t heading;   /* mrad */
	int16_t goal_heading;
	int32_t place[3];  /* mm */
	int32_t goal[3];
} __packed;

#define TELEMETRY_MAGIC 0x5a445431 /* "ZDT1" */
#define TELEMETRY_STEPS 3

enum action {
	NO_ACTION,
	TAKE_OFF,
	LAND,
};

/* The last command. m/s, rad/s */
static struct {
	bool linked;
	int64_t at; /* ms */
	uint32_t sequence;
	struct sockaddr_in from;
	uint16_t action;
	float forward;
	float left;
	float up;
	float turn_left;
} cmd;

#define MILLI(prop) ((float)DT_INST_PROP(0, prop) / 1000.0f)

static const float takeoff_height = MILLI(takeoff_height_mm);
static const float max_height = MILLI(max_height_mm);
static const float move_speed = MILLI(max_speed_mm_s);
static const float climb_speed = MILLI(max_climb_mm_s);
static const float turn_speed = MILLI(max_turn_mrad_s);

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
	float place[2]; /* x and y, m */
	float goal_place[2];
	float heading; /* rad */
	float goal_heading;
	bool upright; /* standing still on its feet */
} p;

static float milli(uint16_t field)
{
	return (float)(int16_t)sys_be16_to_cpu(field) / 1000.0f;
}

static void take(const struct packet *packet, const struct sockaddr_in *from)
{
	const uint32_t sequence = sys_be32_to_cpu(packet->sequence);
	const uint16_t action = sys_be16_to_cpu(packet->action);
	float speed;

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
	if (action != NO_ACTION) {
		cmd.action = action;
	}
	cmd.forward = milli(packet->forward);
	cmd.left = milli(packet->left);
	speed = sqrtf((cmd.forward * cmd.forward) + (cmd.left * cmd.left));
	if (speed > move_speed) {
		cmd.forward *= move_speed / speed;
		cmd.left *= move_speed / speed;
	}
	cmd.up = CLAMP(milli(packet->up), -climb_speed, climb_speed);
	cmd.turn_left = CLAMP(milli(packet->turn_left), -turn_speed, turn_speed);
}

/* Takes the commands that came since the last step: the speeds of the last one, the action of any */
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
		LOG_WRN("commands: none for %d ms, holding the place", COMMAND_MS);
		cmd.linked = false;
		cmd.forward = 0.0f;
		cmd.left = 0.0f;
		cmd.up = 0.0f;
		cmd.turn_left = 0.0f;
	}
}

static int32_t to_milli(float v)
{
	return (int32_t)sys_cpu_to_be32((uint32_t)lroundf(v * 1000.0f));
}

static void answer(int sock)
{
	const struct telemetry msg = {
		.magic = sys_cpu_to_be32(TELEMETRY_MAGIC),
		.time = sys_cpu_to_be32(k_uptime_get_32()),
		.state = sys_cpu_to_be16(p.state),
		.heading = (int16_t)sys_cpu_to_be16((uint16_t)lroundf(p.heading * 1000.0f)),
		.goal_heading = (int16_t)sys_cpu_to_be16((uint16_t)lroundf(p.goal_heading * 1000.0f)),
		.place = {to_milli(p.place[0]), to_milli(p.place[1]), to_milli(p.height)},
		.goal = {to_milli(p.goal_place[0]), to_milli(p.goal_place[1]), to_milli(p.goal)},
	};

	/* One that does not get through is followed by the next */
	(void)zsock_sendto(sock, &msg, sizeof(msg), ZSOCK_MSG_DONTWAIT, (struct sockaddr *)&cmd.from,
			   sizeof(cmd.from));
}

static int open_socket(void)
{
	const struct sockaddr_in here = {
		.sin_family = AF_INET,
		.sin_port = htons(CONFIG_PILOT_PORT),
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

static float heading_of(double w, double x, double y, double z)
{
	return atan2f((float)(2.0 * ((w * z) + (x * y))), (float)(1.0 - (2.0 * ((y * y) + (z * z)))));
}

/* Reads what the pilot needs to know. False without fresh samples of the height */
static bool look(void)
{
	static synapse_pb_Odometry place;
	static synapse_pb_Odometry estimate;
	static synapse_pb_Vector3 goal;
	static synapse_pb_Quaternion goal_turn;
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
	p.place[0] = (float)estimate.pose.position.x;
	p.place[1] = (float)estimate.pose.position.y;
	p.goal_place[0] = (float)goal.x;
	p.goal_place[1] = (float)goal.y;
	p.heading = heading_of(q->w, q->x, q->y, q->z);
	if (zros_topic_read(&topic_orientation_sp, &goal_turn) == 0) {
		p.goal_heading = heading_of(goal_turn.w, goal_turn.x, goal_turn.y, goal_turn.z);
	}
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
		if (seen && (cmd.action == TAKE_OFF) && p.upright) {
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
		if (cmd.action == LAND) {
			enter(LANDING);
		} else if (p.goal > (takeoff_height - 0.01f)) {
			enter(FLYING);
		}
		return MIN(HEIGHT_P * (takeoff_height - p.goal), climb_speed);
	case FLYING:
		if (cmd.action == LAND) {
			enter(LANDING);
		}
		return CLAMP(cmd.up, HEIGHT_P * (MIN_HEIGHT - p.goal),
			     HEIGHT_P * (max_height - p.goal));
	case LANDING:
		if (p.height > GROUND_HEIGHT) {
			p.since = 0.0f;
		} else if (p.since > LANDED_S) {
			enter(ON_GROUND);
		}
		if (cmd.action == TAKE_OFF) {
			enter(CLIMBING);
		}
		return -LANDING_SPEED;
	}

	return 0.0f;
}

static void pilot_thread(void *p1, void *p2, void *p3)
{
	const struct device *const dev = DEVICE_DT_INST_GET(0);
	const int sock = open_socket();

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	if (sock < 0) {
		LOG_ERR("UDP port %d: %d", CONFIG_PILOT_PORT, sock);
		return;
	}
	LOG_INF("ready: %s, commands on UDP port %d", state_names[p.state], CONFIG_PILOT_PORT);

	for (int step = 0;; step++) {
		float climb;
		bool armed;
		float steer;

		receive(sock);
		climb = fly();
		armed = p.state >= ARMING;
		steer = (p.state >= CLIMBING) ? 1.0f : 0.0f;

		send(dev, CH_RIGHT_STICK_RIGHT, -steer * cmd.left / FULL_SPEED, false);
		send(dev, CH_RIGHT_STICK_UP, steer * cmd.forward / FULL_SPEED, false);
		send(dev, CH_LEFT_STICK_UP, climb / FULL_CLIMB, false);
		send(dev, CH_LEFT_STICK_RIGHT, -steer * cmd.turn_left / FULL_TURN, false);
		/* Switch A: armed; B up and C: up the attitude mode, in the middle the velocity mode; D up:
		 * the sticks steer
		 */
		send(dev, CH_SWA_DOWN, armed ? 1.0f : -1.0f, false);
		send(dev, CH_SWB_DOWN, -1.0f, false);
		send(dev, CH_SWC_DOWN, armed ? 0.0f : -1.0f, false);
		send(dev, CH_SWD_DOWN, -1.0f, true);
		if (cmd.linked && ((step % TELEMETRY_STEPS) == 0)) {
			answer(sock);
		}
		k_msleep(PERIOD_MS);
	}
}

/* Below Cerebri's control loops, above the link to the backend */
K_THREAD_DEFINE(pilot, 4096, pilot_thread, NULL, NULL, NULL, 5, 0, 0);

/* What Cerebri looks up as its receiver */
DEVICE_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL, CONFIG_INPUT_INIT_PRIORITY, NULL);
