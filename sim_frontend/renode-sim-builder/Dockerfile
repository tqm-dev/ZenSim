# syntax=docker/dockerfile:1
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

# ---- renode-sim-builder: builds the application (mounted at /zen_zephyr) for mps2/an521/cpu0 (Cortex-M33 on Renode's mps2-an521) ----
# Can also build an application's tests for native_sim with the host's gcc.
FROM ghcr.io/zephyrproject-rtos/ci-base:v0.29.4

# zenoh-pico 1.9.0
ARG ZENOH_PICO_REVISION=e83d39b4415f6897e8d6c3b3b651ca88a05f4a17
# The commit the original zen app was built with
ARG ZEPHYR_REVISION=2773866e008f387b2cb9c07090bb84e3d113c515
# The Zephyr SDK of that Zephyr (its SDK_VERSION): its GNU toolchain for Arm only
ARG ZEPHYR_SDK_VERSION=1.0.1
ARG HOST_UID=1000
ARG HOST_GID=1000

ENV ZEPHYR_SDK_INSTALL_DIR=/opt/zephyr-sdk-${ZEPHYR_SDK_VERSION}
RUN cd /opt \
 && wget -q https://github.com/zephyrproject-rtos/sdk-ng/releases/download/v${ZEPHYR_SDK_VERSION}/zephyr-sdk-${ZEPHYR_SDK_VERSION}_linux-x86_64_minimal.tar.xz \
 && tar xf zephyr-sdk-${ZEPHYR_SDK_VERSION}_linux-x86_64_minimal.tar.xz \
 && rm zephyr-sdk-${ZEPHYR_SDK_VERSION}_linux-x86_64_minimal.tar.xz \
 && cd ${ZEPHYR_SDK_INSTALL_DIR} \
 && ./setup.sh -t arm-zephyr-eabi \
 && rm -rf hosttools

RUN install -d -o ${HOST_UID} -g ${HOST_GID} /zephyrproject /zen_zephyr
USER ${HOST_UID}:${HOST_GID}
ENV HOME=/tmp \
    ZEPHYR_BASE=/zephyrproject/zephyr \
    ZEPHYR_TOOLCHAIN_VARIANT=zephyr \
    BOARD=mps2/an521/cpu0

# The west modules needed: picolibc, cmsis_6 (Cortex-M), and mbedtls with tf-psa-crypto (PSA
# Crypto, for the WebSocket client of the Sim Frontend link: its handshake uses SHA-1). And
# hal_rpi_pico: for the applications whose real board has a Raspberry Pi chip
RUN git init -q ${ZEPHYR_BASE} \
 && cd ${ZEPHYR_BASE} \
 && git fetch -q --depth 1 https://github.com/zephyrproject-rtos/zephyr.git ${ZEPHYR_REVISION} \
 && git checkout -q FETCH_HEAD \
 && west init -l . \
 && west update --narrow -o=--depth=1 picolibc cmsis_6 mbedtls tf-psa-crypto hal_rpi_pico

# Modules that are not in the manifest of Zephyr, for the applications that name them in their
# ZEPHYR_EXTRA_MODULES (none is in a build by itself)
RUN git init -q /zephyrproject/modules/lib/zenoh-pico \
 && cd /zephyrproject/modules/lib/zenoh-pico \
 && git fetch -q --depth 1 https://github.com/eclipse-zenoh/zenoh-pico.git ${ZENOH_PICO_REVISION} \
 && git checkout -q FETCH_HEAD

WORKDIR /zen_zephyr
# build/ copied from the host has host paths in its cache, so use another directory
CMD ["west", "build", "-p", "auto", "-d", "build-docker"]
