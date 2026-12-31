#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 Takuma Hayashi
#
# This file is part of ZenSim.
#
# This program is free software: you can redistribute it and/or modify it under the terms of the GNU Affero
# General Public License as published by the Free Software Foundation; either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
# implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero General Public
# License for more details.
#
# You should have received a copy of the GNU Affero General Public License along with this program. If not, see
# <https://www.gnu.org/licenses/>.
#
# The time of a node in Renode against a MuJoCo simulation that runs, stops, goes on and slows down
# (drive.py): run.sh [MuJoCo's timestep, 0.002]. Builds the test, needs no project running.

set -euo pipefail
cd "$(dirname "$0")/../../.."
export APP_DIR=./sim_frontend/tests/clock
# Any free one: the test does not use it, and ZenSim may be running
export NODE_UDP_PORTS=
STEP=${1:-0.002}
dc() { docker compose -p "zensim-clocktest-${STEP//./}" "$@"; }
OUT=$(mktemp -d)
trap 'dc --profile build down -v >/dev/null 2>&1; rm -r "$OUT"' EXIT

dc run --rm renode-sim-builder > "$OUT/build" 2>&1 || { tail -30 "$OUT/build"; exit 1; }
{ dc build sim-backend && dc up -d --no-deps renode-sim; } > "$OUT/up" 2>&1 || { cat "$OUT/up"; exit 1; }
dc run --rm --no-deps -v ./sim_frontend/tests/clock/drive.py:/drive.py:ro -e PYTHONPATH=/app \
	sim-backend python -B /drive.py "$STEP" 2> /dev/null | tee "$OUT/drive"
dc logs --no-log-prefix -t renode-sim > "$OUT/node"
python3 -I sim_frontend/tests/clock/check.py "$OUT/drive" "$OUT/node" "$STEP"
