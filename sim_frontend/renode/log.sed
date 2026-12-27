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

# Renode's log to the output of the renode-sim container (run_nodes.sh; sed -unE).
s/\r//g
# Renode leaves out the escape character of the colors
s/\[[0-9]+(;[0-9]+)*m/\x1b&/g
# (t looks at every substitution since the line was read: start anew)
t start
:start
# A node's console: "[node1 12.345s] text", with its virtual time. With one node, Renode leaves out its name
s/^\[[0-9:.]+\] +\[INFO\] (node[0-9]+)\/uart0: \[host:[^|]*\|virt: *([^ ]+) [^]]*\] ?/[\1 \2] /p
t
s/^\[[0-9:.]+\] +\[INFO\] uart0: \[host:[^|]*\|virt: *([^ ]+) [^]]*\] ?/[node1 \1] /p
t
# Renode's own information
/^\[[0-9:.]+\] +\[(INFO|DEBUG|NOISY)\]/d
# The monitor's prompt, and its banner
/^\(monitor\)|^\(node[0-9]+\)|^Renode, version|^ *$/d
# Warnings and errors, and what is not a log line: an error in a script, a crash
s/^/[renode] /p
