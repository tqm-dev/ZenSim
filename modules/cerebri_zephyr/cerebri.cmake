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
# For the applications that run CogniPilot Cerebri: include it before find_package(Zephyr). It adds Cerebri and
# its libraries, the submodules next to this folder, to ZEPHYR_EXTRA_MODULES. The commits are those of Cerebri's
# west.yml (nanopb: of Zephyr's).
#
# Sets MODULES_DIR, CEREBRI_DIR and CYECCA_PYTHON (a command: runs a script with cyecca, which generates the
# control laws' C)

set(MODULES_DIR ${CMAKE_CURRENT_LIST_DIR}/..)
cmake_path(NORMAL_PATH MODULES_DIR)
set(CEREBRI_DIR ${MODULES_DIR}/cerebri)

foreach(module cerebri zros zros_drivers synapse_pb cyecca nanopb)
  if(NOT EXISTS ${MODULES_DIR}/${module}/.git)
    message(FATAL_ERROR "modules/${module} is empty: run `git submodule update --init` in the repository")
  endif()
endforeach()

list(APPEND ZEPHYR_EXTRA_MODULES
  ${CMAKE_CURRENT_LIST_DIR}
  ${MODULES_DIR}/nanopb
  ${MODULES_DIR}/synapse_pb
  ${MODULES_DIR}/zros_drivers
)

# The Python packages of cyecca (Cerebri installs them with poetry), from PyPI at the application's first
# build, into its .cyecca-python (not in this repository)
set(requirements ${CMAKE_CURRENT_LIST_DIR}/cyecca-requirements.txt)
set(venv ${CMAKE_SOURCE_DIR}/.cyecca-python)
file(SHA256 ${requirements} wanted)
set(there)
if(EXISTS ${venv}/.installed)
  file(READ ${venv}/.installed there)
endif()
if(NOT there STREQUAL wanted)
  message(STATUS "Installing the Python packages of ${requirements}")
  find_program(VENV_PYTHON NAMES python3 REQUIRED)
  execute_process(COMMAND ${VENV_PYTHON} -m venv --clear ${venv} COMMAND_ERROR_IS_FATAL ANY)
  execute_process(
    COMMAND ${venv}/bin/python -m pip install -q --no-cache-dir --disable-pip-version-check -r ${requirements}
    COMMAND_ERROR_IS_FATAL ANY)
  file(WRITE ${venv}/.installed ${wanted})
endif()

# As Cerebri's scripts/cyecca_python does
set(CYECCA_PYTHON ${CMAKE_COMMAND} -E env PYTHONPATH=${MODULES_DIR}/cyecca ${venv}/bin/python)
