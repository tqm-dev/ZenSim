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

# The viewer in a Meta Quest over a USB cable: waits for the headset, makes this PC's viewer its own
# http://localhost:3000/ (where its browser allows WebXR) and opens it there. Again each time the headset is
# connected, until Ctrl+C. Nothing is opened to the network. Needs adb on the PC and developer mode on the
# headset.
#   VIEWER_PORT     the viewer's port (default 3000, as in docker-compose.yaml)
#   CONTROL_PORTS   the ports that the projects' panels use besides, with spaces between (default "3001 3002", the
#                   control servers of the drone and the rover)
#   ANDROID_SERIAL  which device, when it is not the one Quest on USB (adb devices)
set -euo pipefail
port=${VIEWER_PORT:-3000}
read -ra ports <<<"$port ${CONTROL_PORTS:-3001 3002}"
url=http://localhost:$port/
command -v adb >/dev/null || { echo "error: adb is not installed (Android SDK Platform-Tools; on Debian and Ubuntu: apt install adb)" >&2; exit 1; }
adb start-server

# Makes the ports of this PC the headset's own
reverse() {
    local p
    for p in "${ports[@]}"; do adb -s "$1" reverse "tcp:$p" "tcp:$p" >/dev/null || return 1; done
}

ready=   # the headset that is set up
said=
say() { [ "$1" = "$said" ] || echo "$1"; said=$1; }
finish() {
    [ -z "$ready" ] || for p in "${ports[@]}"; do adb -s "$ready" reverse --remove "tcp:$p" 2>/dev/null || true; done
    exit 0
}
trap finish INT TERM

while true; do
    # "<serial> <state> usb:... model:Quest_2 ..."; one that has not allowed this PC yet has no model
    if [ -n "${ANDROID_SERIAL:-}" ]; then
        found=$(adb devices -l | awk -v s="$ANDROID_SERIAL" 'NR > 1 && $1 == s {print $1, $2}')
    else
        found=$(adb devices -l | awk 'NR > 1 && / usb:/ && (/model:Quest/ || $2 != "device") {print $1, $2}')
    fi
    quests=$(awk '$2 == "device" {print $1}' <<<"$found")
    if [ "$(wc -w <<<"$quests")" -gt 1 ]; then
        ready=
        say "More than one headset: choose one with ANDROID_SERIAL ($(tr '\n' ' ' <<<"$quests"))"
    elif [ -n "$quests" ]; then
        if [ "$quests" != "$ready" ]; then
            if reverse "$quests"; then
                ready=$quests
                say "Connected ($ready): $url in the headset's browser, then Enter VR"
                curl -fs -o /dev/null --max-time 3 "$url" || echo "No viewer answers at $url on this PC yet: docker compose up"
                adb -s "$ready" shell am start -a android.intent.action.VIEW -d "$url" >/dev/null 2>&1 \
                    || echo "Could not open the headset's browser: open $url there"
            fi
        fi
    else
        ready=
        if [ -n "$found" ]; then
            say "Put the headset on and allow USB debugging for this PC"
        else
            say "Waiting for the headset: connect it by USB (it needs developer mode)"
        fi
    fi
    sleep 1
done
