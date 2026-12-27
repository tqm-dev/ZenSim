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

zephyr_include_directories(${CEREBRI_DIR}/include)
# common.py makes its folder, but not those above it
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/lib/core/common)
add_subdirectory(${CEREBRI_DIR}/lib lib)
add_subdirectory(${CEREBRI_DIR}/drivers drivers)

# Of drivers/synapse/topic only the topics (CONFIG_CEREBRI_SYNAPSE_TOPIC is n): its shell commands are for an
# older shell API of Zephyr
set(topic_dir ${CEREBRI_DIR}/drivers/synapse/topic)
zephyr_include_directories(${topic_dir}/include)
zephyr_library_named(cerebri_topics)
zephyr_library_sources(${topic_dir}/src/synapse_topic_list.c)
add_dependencies(cerebri_topics synapse_pb)

# Its CMakeLists.txt expects to be a module's
set(ZEPHYR_CURRENT_MODULE_DIR ${MODULES_DIR}/zros)
add_subdirectory(${MODULES_DIR}/zros/zephyr zros)
