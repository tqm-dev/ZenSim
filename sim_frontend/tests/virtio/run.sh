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
# The virtio queues between a node in Renode (SimVirtio.cs, sim_virtio.c) and the backend: messages both ways, full queues,
# a restart of the node and of the backend; twice, for the same result to the cycle. Needs no project running.

set -euo pipefail
cd "$(dirname "$0")/../../.."
export APP_DIR=./sim_frontend/tests/virtio
# Any free one: the test does not use it, and ZenSim may be running
export NODE_UDP_PORTS=
dc() { docker compose -p zensim-virtiotest "$@"; }
OUT=$(mktemp -d)
trap 'dc --profile build down -v >/dev/null 2>&1; rm -r "$OUT"' EXIT

dc run --rm renode-sim-builder > "$OUT/build" 2>&1 || { tail -30 "$OUT/build"; exit 1; }
dc build sim-backend > "$OUT/up" 2>&1 || { cat "$OUT/up"; exit 1; }
for try in 1 2; do
	dc up -d --no-deps --force-recreate renode-sim > "$OUT/up" 2>&1 || { cat "$OUT/up"; exit 1; }
	status=0
	dc run --rm --no-deps -v ./sim_frontend/tests/virtio/drive.py:/drive.py:ro -e PYTHONPATH=/app \
		sim-backend python -B /drive.py 2> "$OUT/err" | tee "$OUT/drive$try" || status=$?
	dc logs --no-log-prefix renode-sim > "$OUT/node"
	if [ $status != 0 ] || grep -q "FAIL\|ERROR" "$OUT/node"; then
		cat "$OUT/err" "$OUT/node"
		exit 1
	fi
done
[ "$(grep digest "$OUT/drive1")" = "$(grep digest "$OUT/drive2")" ] || { echo "FAIL: the two runs differ"; exit 1; }
echo "ok: both runs the same"
