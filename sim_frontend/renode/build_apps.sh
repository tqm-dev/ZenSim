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
# Builds the project's Zephyr application (/zen_zephyr) into its build-docker, for the renode-sim-builder
# container. When /zen_zephyr is no application itself (it has no CMakeLists.txt), each folder in it with one is an
# application of its own, for the nodes that run_nodes.sh gives it.

set -euo pipefail

cd /zen_zephyr
if [ -f CMakeLists.txt ]; then
	exec west build -p auto -d build-docker
fi

shopt -s nullglob
apps=(*/CMakeLists.txt)
[ ${#apps[@]} -gt 0 ] || { echo "error: no CMakeLists.txt in the application's folder or in one of its folders" >&2; exit 1; }
for app in "${apps[@]%/CMakeLists.txt}"; do
	echo "== $app"
	west build -p auto -d "$app/build-docker" "$app"
done
