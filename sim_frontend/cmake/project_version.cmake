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
# The application's version is that of its project (the 3D models and settings too, not only the application):
# the VERSION file in the folder above the application (Zephyr itself only looks in the application's folder). Include it before find_package(Zephyr). The file has Zephyr's
# format, and gives the same as a VERSION in the application: APP_VERSION_STRING and so on in
# <zephyr/app_version.h> (made by sim_frontend's CMakeLists.txt) and in Kconfig. Without the file, the
# application has no version.
#
# In the build container the project's folder is elsewhere: PROJECT_VERSION_FILE in the environment.

set(APP_VERSION_FILE $ENV{PROJECT_VERSION_FILE})
if(NOT APP_VERSION_FILE)
  cmake_path(SET APP_VERSION_FILE NORMALIZE ${CMAKE_SOURCE_DIR}/../VERSION)
endif()

if(EXISTS ${APP_VERSION_FILE})
  # The inputs of Zephyr's version.cmake
  set(VERSION_TYPE KERNEL APP)
  set(VERSION_FILE $ENV{ZEPHYR_BASE}/VERSION ${APP_VERSION_FILE})
else()
  unset(APP_VERSION_FILE)
endif()
