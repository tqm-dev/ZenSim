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

# Builds the MuJoCo plugin zensim.magnets (magnets.cc) and puts it in the plugin folder of the MuJoCo of
# `python` (PYTHON: another one), which loads what is there at `import mujoco`. sim_backend's image
# does it as it is built. Needs g++.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
mujoco=$("${PYTHON:-python}" -c 'import mujoco; print(mujoco.__path__[0])')
library=$(ls "$mujoco"/libmujoco.so.*)
"${CXX:-g++}" -std=c++17 -O3 -Wall -Wextra -fPIC -shared -fopenmp -fno-math-errno -fvisibility=hidden \
    -I "$mujoco/include" -o "$mujoco/plugin/libzensim_magnets.so" "$here/magnets.cc" "$library"
echo "$mujoco/plugin/libzensim_magnets.so"
