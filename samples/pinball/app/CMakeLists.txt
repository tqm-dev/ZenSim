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

cmake_minimum_required(VERSION 3.28.0)

# The containers have sim_frontend next to the application; the repository has it three folders up
foreach(root ${CMAKE_CURRENT_LIST_DIR}/.. ${CMAKE_CURRENT_LIST_DIR}/../../..)
  if(EXISTS ${root}/sim_frontend/zephyr/module.yml)
    get_filename_component(SIM_ROOT ${root} ABSOLUTE)
    break()
  endif()
endforeach()
if(NOT SIM_ROOT)
  message(FATAL_ERROR "sim_frontend not found")
endif()

# The link to the simulation backend
list(APPEND ZEPHYR_EXTRA_MODULES ${SIM_ROOT}/sim_frontend)

# The version: ../VERSION
include(${SIM_ROOT}/sim_frontend/cmake/project_version.cmake)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(pinball)

target_sources(app PRIVATE src/main.c)
