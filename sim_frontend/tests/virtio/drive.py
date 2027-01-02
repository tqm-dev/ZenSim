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

"""Drives the node of the virtio test, in place of the backend (run.sh). Prints ok or FAIL for each check, and a digest of
all that the node sent and when: the same in every run from its start."""
import hashlib
import struct
import sys
import time

from device_emulation.virtio_link import Connection, LinkError

SESSION, CLOSED, RESET, TEST, FILLED = 1, 17, 32, 64, 65
ECHO, FILL, HOLD, REBOOT = range(4)
STEP_NS = 500_000
digest = hashlib.sha256()
failed = False


def connect():
    for _ in range(120):
        try:
            return Connection(("renode-sim", 3456))
        except (OSError, LinkError):
            time.sleep(0.5)
    sys.exit("FAIL: no connection")


def message(what, number=0, value=0, type=TEST):
    return struct.pack("<BBBBHh8I", type, 0, 0, 0, 0, -1, what, number, value, *[0] * 5)


def run(messages=()):
    """One step: [(type, w0, w1, w2, cycles)] of the node."""
    got = c.run_for(STEP_NS, messages)
    digest.update(struct.pack("<I", len(got)) + b"".join(got))
    return [(m[0], *struct.unpack_from("<4I", m, 8)) for m in got]


def until(wanted, steps, first=()):
    """Steps until the node sent a message of type `wanted`: (how many, all it sent)."""
    got = run(first)
    for n in range(1, steps):
        if any(m[0] == wanted for m in got):
            return n, got
        got += run()
    return None, got


def check(what, ok, detail=""):
    global failed
    failed |= not ok
    print(f"{'ok' if ok else 'FAIL'} {what} {detail}", flush=True)


c = connect()
n, got = until(SESSION, 4000)
check("start: session", n is not None, f"after {n} steps")

got = run([message(ECHO, 7)])
check("an echo in the same step", [m[:3] for m in got] == [(TEST, ECHO, 7)], str(got))
at = [run([message(ECHO, i)]) for i in range(200)]
cycles = [a[0][4] for a in at if a]
check("200 echoes, each in its step", len(cycles) == 200)
spacing = {(b - a) % (1 << 32) for a, b in zip(cycles, cycles[1:])}
check("their times on the node's clock", max(spacing) - min(spacing) < 100, f"{min(spacing)} to {max(spacing)} cycles apart "
      f"(a step: {STEP_NS // 40})")

got = run([message(FILL)])
got += run()
filled = [m for m in got if m[0] == FILLED]
check("a full queue to the backend", [m[3] for m in got if m[0] == TEST] == [32] and [m[2] for m in filled] == list(range(32)),
      f"{len(filled)} sent, then refused")
check("and after it", [m[2] for m in run([message(ECHO, 8)])] == [8])

got = run([message(HOLD, 9, 20)] + [message(ECHO, i) for i in range(500)])
quiet = not got
for _ in range(100):
    got += run()
check("a full queue to the node: 500 wait, in order", quiet and [m[2] for m in got] == [9, *range(500)], f"{len(got)}")

started, number, back = time.monotonic(), 0, []
for _ in range(2400):
    back += [m[2] for m in run([message(ECHO, number + i) for i in range(30)])]
    number += 30
for _ in range(50):
    back += [m[2] for m in run()]
took = time.monotonic() - started
check("72000 both ways, past the 16 bits of the indexes", back == list(range(number)), f"{len(back)}, {took / number * 1e6:.1f} us each")

before = run([message(ECHO)])[0][4]
started = time.monotonic()
for _ in range(1999):
    run()
idle = time.monotonic() - started
ran = (run([message(ECHO)])[0][4] - before) % (1 << 32)
check("the node's clock over 1 s", abs(ran - 25_000_000) < 2500, f"{ran - 25_000_000:+d} cycles of 25000000")
started = time.monotonic()
for i in range(2000):
    run([message(ECHO, i)])
print(f"a step: {idle / 2:.3f} ms idle, {(time.monotonic() - started) / 2:.3f} ms with an echo", flush=True)

n, got = until(SESSION, 4000, [message(REBOOT)])
check("the node starts again", n is not None and got[0][0] == RESET, f"{[m[0] for m in got]} after {n} steps")
check("and answers", [m[2] for m in run([message(ECHO, 10)])] == [10])
print(f"digest {digest.hexdigest()[:16]}", flush=True)

c.close()
c = connect()
run()
check("another backend", [m[2] for m in run([message(ECHO, 11)])] == [11])
sys.exit(failed)
