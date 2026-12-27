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

# ---- renode-sim: runs the application's nodes (its scripts/run_nodes.sh): the zephyr.elf made by
# renode-sim-builder, each node a machine of one Renode (mps2-an521, Cortex-M33), connected by its switch ----
FROM ubuntu:24.04

# The portable package brings its own .NET; libicu74: for that .NET. iproute2: the TAP port; socat: the
# nodes' way to the simulation backend
ARG RENODE_VERSION=1.17.1
ARG RENODE_SHA256=ac94177678f0ad8f76f0a95bb1b8ad666b448d9a71545b1a06c80b3a847f8d9c
RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl iproute2 libicu74 socat util-linux \
 && rm -rf /var/lib/apt/lists/* \
 && curl -fsSLo /tmp/renode.tar.gz https://github.com/renode/renode/releases/download/v${RENODE_VERSION}/renode-${RENODE_VERSION}.linux-portable.tar.gz \
 && echo "${RENODE_SHA256}  /tmp/renode.tar.gz" | sha256sum -c \
 && mkdir /opt/renode \
 && tar xzf /tmp/renode.tar.gz -C /opt/renode --strip-components=1 \
 && rm /tmp/renode.tar.gz \
 && /opt/renode/renode --version

ARG HOST_UID=1000
ARG HOST_GID=1000
ENV NODE_UID=${HOST_UID} \
    NODE_GID=${HOST_GID} \
    PATH=/opt/renode:${PATH}

# Starts as root to make the TAP port; the nodes run as NODE_UID without capabilities
WORKDIR /zen_zephyr
ENTRYPOINT ["/zen_zephyr/scripts/run_nodes.sh"]
