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
 * Cerebri's automatic mode compares the rover's heading with that of the course (position.c, se2_error): the
 * first counts on beyond half a turn, the second does not, and with a whole turn between them the error comes
 * out metres and turns too large. The linker puts this in front of se2_error (--wrap in CMakeLists.txt), so
 * that Cerebri's source stays as it is: the same heading of the course, within half a turn of the rover's.
 */

#include <math.h>

#include "app/b3rb/casadi/b3rb.h"

#define TURN 6.28318530717958647692

int __real_se2_error(const casadi_real **arg, casadi_real **res, casadi_int *iw, casadi_real *w, int mem);
int __wrap_se2_error(const casadi_real **arg, casadi_real **res, casadi_int *iw, casadi_real *w, int mem);

int __wrap_se2_error(const casadi_real **arg, casadi_real **res, casadi_int *iw, casadi_real *w, int mem)
{
	/* arg: the rover's and the course's x, y and heading */
	const casadi_real course[3] = {
		arg[1][0],
		arg[1][1],
		arg[0][2] + remainder(arg[1][2] - arg[0][2], TURN),
	};
	const casadi_real *wrapped[] = {arg[0], course};

	return __real_se2_error(wrapped, res, iw, w, mem);
}
