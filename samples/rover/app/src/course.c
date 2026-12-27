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

#include "course.h"

#include <math.h>
#include <string.h>

#include <zephyr/sys/util.h>
#include <zephyr/sys/clock.h>

#define PI 3.14159265358979323846

/* m/s at the start and the end: with a speed of 0 the curve has no direction there */
#define END_SPEED 0.1

/* The points of a curve: the fifth degree is what Cerebri evaluates */
#define POINTS 6

/* The way ahead: the place, the heading and the speed at the end of the curve before */
struct way {
	synapse_pb_BezierTrajectory *course;
	int64_t at;
	double x;
	double y;
	double heading;
	double speed;
};

/* The points of one coordinate that give it the place, velocity and acceleration at both ends */
static void points(pb_size_t *count, double *p, double duration, const double from[3], const double to[3])
{
	const double v = duration / 5.0;
	const double a = duration * duration / 20.0;

	*count = POINTS;
	p[0] = from[0];
	p[1] = from[0] + (from[1] * v);
	p[2] = from[0] + (from[1] * 2.0 * v) + (from[2] * a);
	p[3] = to[0] - (to[1] * 2.0 * v) + (to[2] * a);
	p[4] = to[0] - (to[1] * v);
	p[5] = to[0];
}

/* One curve: `length` along a straight (turn 0) or an arc that turns by `turn`, up to `speed` at a constant
 * acceleration
 */
static void curve(struct way *w, double length, double turn, double speed)
{
	synapse_pb_BezierTrajectory_Curve *c = &w->course->curves[w->course->curves_count++];
	const double duration = 2.0 * length / (w->speed + speed);
	const double gain = (speed - w->speed) / duration;
	const double curvature = turn / length;
	const double heading = w->heading + turn;
	const double c0 = cos(w->heading);
	const double s0 = sin(w->heading);
	const double c1 = cos(heading);
	const double s1 = sin(heading);
	/* Across the path */
	const double a0 = w->speed * w->speed * curvature;
	const double a1 = speed * speed * curvature;
	const double x = w->x + ((turn == 0.0) ? (length * c0) : ((s1 - s0) / curvature));
	const double y = w->y + ((turn == 0.0) ? (length * s0) : ((c0 - c1) / curvature));

	points(&c->x_count, c->x, duration,
	       (const double[]){w->x, w->speed * c0, (gain * c0) - (a0 * s0)},
	       (const double[]){x, speed * c1, (gain * c1) - (a1 * s1)});
	points(&c->y_count, c->y, duration,
	       (const double[]){w->y, w->speed * s0, (gain * s0) + (a0 * c0)},
	       (const double[]){y, speed * s1, (gain * s1) + (a1 * c1)});

	w->x = x;
	w->y = y;
	w->heading = heading;
	w->speed = speed;
	w->at += (int64_t)(duration * (double)NSEC_PER_SEC);
	c->has_time_stop = true;
	c->time_stop.seconds = w->at / NSEC_PER_SEC;
	c->time_stop.nanos = (int32_t)(w->at % NSEC_PER_SEC);
}

int64_t course_make(synapse_pb_BezierTrajectory *course, const synapse_pb_Pose *start, double radius,
		    double speed, int64_t at)
{
	/* A circle in two curves: 135 degrees each */
	const double turn = 0.75 * PI;
	struct way w = {
		.course = course,
		.at = at,
		.x = start->position.x,
		.y = start->position.y,
		.heading = 2.0 * atan2(start->orientation.z, start->orientation.w),
		.speed = END_SPEED,
	};

	memset(course, 0, sizeof(*course));
	course->has_time_start = true;
	course->time_start.seconds = at / NSEC_PER_SEC;
	course->time_start.nanos = (int32_t)(at % NSEC_PER_SEC);

	curve(&w, radius, 0.0, speed);
	curve(&w, radius * turn, turn, speed);
	curve(&w, radius * turn, turn, speed);
	curve(&w, 2.0 * radius, 0.0, speed);
	curve(&w, radius * turn, -turn, speed);
	curve(&w, radius * turn, -turn, speed);
	curve(&w, radius, 0.0, END_SPEED);
	BUILD_ASSERT(ARRAY_SIZE(course->curves) >= 7);

	return w.at;
}
