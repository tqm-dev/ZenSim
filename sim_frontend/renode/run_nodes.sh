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
# Runs the nodes of an application in Renode: run_nodes.sh <number of nodes> [<UDP port of the nodes>]. The
# application's own scripts/run_nodes.sh, the entry point of the renode-sim container, calls it. "auto" for the
# number: as many as the machine has (model.nodes of its phy_model.yaml), which the backend says.
# The nodes all run the application in /zen_zephyr. For nodes with an application of their own each, give its folders
# in /zen_zephyr in place of the number, with commas: with "motors,sensors", node 1 (whose MAC address ends in 01)
# runs /zen_zephyr/motors and node 2 /zen_zephyr/sensors. A folder may come several times.
# All nodes are in one Renode, on its switch, so they have the same virtual time. That time only goes on
# when the simulation backend says so: it connects to Renode's external control server on CLOCK_PORT
# (sim_backend/device_emulation/renode_clock.py). Fails when Renode or the proxy exits. Needs root and
# its own network namespace.
#
# The nodes reach the simulation backend (BACKEND, host:port) at PROXY_ADDR:8000 on the switch,
# through a proxy on a TAP port of it: nothing else outside. With the nodes' UDP port, what comes
# to the container at UDP_PORT is passed on to that of node 1 (192.0.2.1), at UDP_PORT + 1 to node 2 and so on, and
# their answers back (docker-compose.yaml publishes the ports on the host).

set -euo pipefail

NODES=$1
NODE_PORT=${2:-}
HERE=$(dirname "$(readlink -f "$0")")
# As CONFIG_ZEN_SIM_FRONTEND_BACKEND_ADDR and _PORT
PROXY_ADDR=192.0.2.254
PROXY_PORT=8000
BACKEND=${BACKEND:-sim-backend:8000}
# As the port of the backend's RENODE_CLOCK
CLOCK_PORT=${CLOCK_PORT:-3456}
# As the first of the container's ports in docker-compose.yaml
UDP_PORT=${UDP_PORT:-5010}

# The build that each node runs, from node 1: one for all of them, or one each
elfs=()
if [[ $NODES =~ ^([0-9]+|auto)$ ]]; then
	elfs=(/zen_zephyr/build-docker/zephyr/zephyr.elf)
else
	IFS=, read -r -a apps <<< "$NODES"
	NODES=${#apps[@]}
	for app in "${apps[@]}"; do
		elfs+=("/zen_zephyr/$app/build-docker/zephyr/zephyr.elf")
	done
fi
for elf in "${elfs[@]}"; do
	[ -f "$elf" ] || { echo "error: no $elf: build the application first (--profile build)" >&2; exit 1; }
done

# The backend's answer to GET /api/nodes ({"count":2}), or nothing
node_count() {
	local line
	exec 4<>"/dev/tcp/${BACKEND%:*}/${BACKEND##*:}" || return 0
	printf 'GET /api/nodes HTTP/1.0\r\n\r\n' >&4
	while read -r -t 5 line <&4 || [ -n "$line" ]; do
		if [[ $line =~ ^\{\"count\":([0-9]+)\} ]]; then
			echo "${BASH_REMATCH[1]}"
			break
		fi
	done
}
if [ "$NODES" = auto ]; then
	echo "waiting for the backend, for the number of nodes"
	NODES=
	while [ -z "$NODES" ]; do
		NODES=$(node_count 2>/dev/null) && [ -n "$NODES" ] || sleep 1
	done
	echo "$NODES node(s)"
fi

# A restarted container has a new network namespace, so there is nothing to clean up first
ip tuntap add dev tap0 mode tap user "$NODE_UID"
ip link set tap0 addrgenmode none up
ip addr add "$PROXY_ADDR/24" dev tap0

as_node() {
	exec setpriv --reuid "$NODE_UID" --regid "$NODE_GID" --clear-groups \
		--bounding-set=-all --inh-caps=-all --no-new-privs "$@"
}

# Renode's files: the script made here, its settings and its cache
RUN=$(as_node mktemp -d)

# The nodes. The variables are global.*: those without it belong to the machine made last.
# The last byte of the MAC address is the node id: the node may make its IPv4 address 192.0.2.<id> from it
{
	cat <<-EOF
		include @$HERE/LAN91C111.cs
		include @$HERE/HostTap.cs
		emulation CreateSwitch "switch"
		emulation CreateHostTap "tap0" "tap"
		connector Connect host.tap switch
	EOF
	for ((id = 1; id <= NODES; id++)); do
		cat <<-EOF
			\$global.name="node$id"
			\$global.elf=@${elfs[id - 1]:-${elfs[0]}}
			\$global.mac="$(printf '02:00:5e:00:53:%02x' "$id")"
			include @$HERE/node.resc
		EOF
	done
	# The quantum: how often the nodes wait for each other, and so the most a packet between them takes.
	# AdvanceImmediately: Renode does not hold the virtual time back to real time itself.
	# The log: the consoles are at INFO (1); the server would write a line for each step
	cat <<-EOF
		emulation SetGlobalQuantum "0.001"
		emulation SetGlobalAdvanceImmediately true
		logLevel 1
		emulation CreateExternalControlServer "clock" $CLOCK_PORT
		logLevel 2 clock
	EOF
} | (as_node tee "$RUN/nodes.resc") > /dev/null

pids=()

# One connection to the backend for each connection of a node; from the switch only. Errors only
# (-d0): its warnings come with every connection
(as_node socat -d0 "TCP-LISTEN:$PROXY_PORT,bind=$PROXY_ADDR,reuseaddr,fork" "TCP:$BACKEND") \
	> >(exec sed -u "s/^/[proxy] /") 2>&1 &
pids+=($!)

# One process for each sender, for as long as it sends
if [ -n "$NODE_PORT" ]; then
	for ((id = 1; id <= NODES; id++)); do
		(as_node socat -d0 -T10 "UDP4-LISTEN:$((UDP_PORT + id - 1)),reuseaddr,fork" "UDP4:192.0.2.$id:$NODE_PORT") \
			> >(exec sed -u "s/^/[udp$id] /") 2>&1 &
		pids+=($!)
	done
fi

# Renode's console, where the errors of a script come out, ends Renode at the end of its input: an input
# that never ends
exec 3<> <(:)
# Of Renode's log, only the consoles, as "[node1 12.345s] text" with the node's virtual time, and what
# is a warning or worse
(as_node env -C "$RUN" HOME="$RUN" renode --disable-gui --console --plain -e "include @$RUN/nodes.resc") \
	<&3 > >(exec sed -unE -f "$HERE/log.sed") 2>&1 &
pids+=($!)

stop_node_count() {
	trap - TERM INT
	kill "${pids[@]}" 2>/dev/null || true
	wait
}
trap 'stop_nodes; exit 0' TERM INT

# An error in a script does not end Renode: the last line of the script opens the server's port
for ((tries = 0; ; tries++)); do
	[ -z "$(ss -Hltn "sport = :$CLOCK_PORT")" ] || break
	if ((tries == 120)) || ! kill -0 "${pids[@]}" 2>/dev/null; then
		echo "Renode did not start the nodes: see its errors above" >&2
		stop_nodes
		sleep 0.5
		exit 1
	fi
	sleep 0.5
done

status=0
wait -n "${pids[@]}" || status=$?
echo "Renode or the proxy exited with status $status: stopping the other" >&2
stop_nodes
sleep 0.5 # for the filters to write the last lines
exit 1
