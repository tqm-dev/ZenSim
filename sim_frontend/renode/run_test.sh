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
# Runs a ztest image for mps2/an521/cpu0 in Renode, as fast as it goes, without the backend:
# run_test.sh <zephyr.elf> [virtual seconds, 120]. In the renode-sim container (--entrypoint).

set -euo pipefail

HERE=$(dirname "$(readlink -f "$0")")
RUN=$(mktemp -d)
cat > "$RUN/test.resc" <<EOF
include @$HERE/LAN91C111.cs
include @$HERE/SimVirtio.cs
mach create "test"
machine LoadPlatformDescription @$HERE/mps2_an521.repl
showAnalyzer uart0 Antmicro.Renode.Analyzers.LoggingUartAnalyzer
sysbus LoadELF @$(readlink -f "$1")
emulation SetGlobalAdvanceImmediately true
emulation RunFor "${2:-120}"
quit
EOF
cd "$RUN"
HOME=$RUN renode --disable-gui --plain --console -e "include @$RUN/test.resc" < /dev/null 2>&1 |
	sed -unE 's/\r//g; s/.*uart0: \[host[^]]*\] ?//p; /\[ERROR\]|^Errors? |[Ee]xception/p' | tee "$RUN/log"
grep -q "PROJECT EXECUTION SUCCESSFUL" "$RUN/log"
