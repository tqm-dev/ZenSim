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

if(CONFIG_ZEN_SIM_FRONTEND)
  zephyr_library_named(zen_sim_frontend)
  zephyr_library_sources(sim_frontend.c)
  zephyr_library_sources_ifdef(CONFIG_ZEN_SIM_FRONTEND_LINK sim_link.c)
  zephyr_library_sources_ifdef(CONFIG_ZEN_SIM_FRONTEND_IPV4_FROM_MAC ipv4_from_mac.c)
  zephyr_library_sources_ifdef(CONFIG_ZEN_SIM_SENSORS sim_sensors.c)
  zephyr_include_directories(include)

  # stepper_fake.h is private to the driver directory; keep it out of the others' include path
  set_source_files_properties(
    sim_frontend.c
    PROPERTIES INCLUDE_DIRECTORIES ${ZEPHYR_BASE}/drivers/stepper
  )
endif()

# cmake/project_version.cmake: app_version.h, as Zephyr makes it from a VERSION in the application's folder
if(DEFINED APP_VERSION_FILE AND NOT TARGET app_version_h)
  set(app_version_h ${PROJECT_BINARY_DIR}/include/generated/zephyr/app_version.h)
  add_custom_command(
    OUTPUT ${app_version_h}
    COMMAND ${CMAKE_COMMAND} -DZEPHYR_BASE=${ZEPHYR_BASE}
      -DOUT_FILE=${app_version_h}
      -DVERSION_TYPE=APP
      -DVERSION_FILE=${APP_VERSION_FILE}
      -P ${ZEPHYR_BASE}/cmake/gen_version_h.cmake
    DEPENDS ${APP_VERSION_FILE})
  add_custom_target(app_version_h DEPENDS ${app_version_h})
  add_dependencies(zephyr_interface app_version_h)
endif()
