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

#ifndef COURSE_H_
#define COURSE_H_

#include <stdint.h>

#include <synapse_pb/bezier_trajectory.pb.h>
#include <synapse_pb/odometry.pb.h>

/**
 * The course as Cerebri's automatic mode takes it (MODE_BEZIER): a figure of eight that starts and ends at
 * `start`, heading as the rover does there. From standstill to `speed` (m/s) on the first `radius` (m), a
 * circle to the left (270 degrees), straight on across the start, a circle to the right, and slower again on
 * the last `radius`.
 *
 * @param at uptime of the start, ns
 * @return uptime of the end, ns
 */
int64_t course_make(synapse_pb_BezierTrajectory *course, const synapse_pb_Pose *start, double radius,
		    double speed, int64_t at);

#endif /* COURSE_H_ */
