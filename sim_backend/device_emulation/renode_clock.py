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

"""The simulated time as the clock of the frontend's nodes, which run in Renode: after each physics step, Renode runs
the nodes for as much virtual time as the step took (one RunFor for each step). Between two of them the nodes stand
still, so when the simulation is slower than real time, or stops, so is their time.

Renode runs the nodes while the next physics step is computed. A step waits for the nodes of the step before it: the
nodes are never ahead of the simulation, and at most one step behind.

The protocol is Renode's External Control API (docs: tools/external_control_client/README.md in Renode's repository;
messages: src/Renode/Network/ExternalControl/Message.cs and MessagePayload.cs, Renode 1.17.1). All little endian:
  message   id (uint16, the top bit set by the side that connected), size of the payload (int32), payload
  payload   command (uint16), type (uint8), data
"""

import socket
import struct
import threading

CHECK_VERSION, RUN_FOR = 0, 1  # commands
REQUEST, SUCCESS = 0, 2  # types
PROTOCOL_VERSION = 0
MESSAGE, PAYLOAD = struct.Struct("<Hi"), struct.Struct("<HB")

RETRY_SECONDS = 0.5  # between two tries to connect
# Longer than Renode ever takes for a step: it hangs, or its host is gone
TIMEOUT_SECONDS = 10.0


class RenodeError(Exception):
    pass


class Connection:
    """One connection to Renode's external control server (it takes one at a time)."""

    def __init__(self, address):
        self._socket = socket.create_connection(address, timeout=TIMEOUT_SECONDS)
        self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._id = 0
        try:
            self._request(CHECK_VERSION, struct.pack("<I", PROTOCOL_VERSION))
        except Exception:
            self.close()
            raise

    def run_for(self, ns):
        """Run the nodes for `ns` nanoseconds of virtual time. Returns when they have."""
        self._request(RUN_FOR, struct.pack("<Q", ns))

    def close(self):
        self._socket.close()

    def _receive(self, size):
        data = b""
        while len(data) < size:
            part = self._socket.recv(size - len(data))
            if not part:
                raise RenodeError("Renode closed the connection")
            data += part
        return data

    def _request(self, command, data):
        self._id = (self._id + 1) & 0x7FFF
        sent = 0x8000 | self._id
        self._socket.sendall(MESSAGE.pack(sent, PAYLOAD.size + len(data)) + PAYLOAD.pack(command, REQUEST) + data)
        got, size = MESSAGE.unpack(self._receive(MESSAGE.size))
        answer = self._receive(size)
        answered, kind = PAYLOAD.unpack_from(answer)
        if (got, answered) != (sent, command):
            raise RenodeError(f"answer {got:#x} (command {answered}) to request {sent:#x} (command {command})")
        if kind != SUCCESS:
            raise RenodeError(answer[PAYLOAD.size:].decode(errors="replace") or f"command {command} failed ({kind})")


class RenodeClock:
    """Advances the nodes at `address` (host, port). Renode may come and go: the nodes' time goes on from when it is
    connected."""

    def __init__(self, address):
        self.address = address
        self._changed = threading.Condition()
        self._connected = False
        self._due = 0  # ns given and not run yet
        self._rest = 0.0  # the part of a ns the steps have made so far
        self._run = 0  # ns the nodes have run since Renode was connected
        self._runs = 0
        threading.Thread(target=self._work, name="renode-clock", daemon=True).start()

    def advance(self, dt):
        """After a physics step of `dt` seconds, in the simulation's thread. Waits until the nodes have run the step
        before; does nothing without Renode."""
        with self._changed:
            self._changed.wait_for(lambda: not self._due or not self._connected)
            if not self._connected:
                return
            self._rest += dt * 1e9
            ns = round(self._rest)
            self._rest -= ns
            self._due = ns
            self._changed.notify_all()

    def _work(self):
        """The thread that talks to Renode."""
        failed = None
        while True:
            connection = None
            try:
                connection = Connection(self.address)
                failed = None
                with self._changed:
                    self._due = self._run = self._runs = 0
                    self._connected = True
                print("renode clock: connected", flush=True)
                while True:
                    with self._changed:
                        self._changed.wait_for(lambda: self._due)
                        ns = self._due
                    connection.run_for(ns)
                    with self._changed:
                        self._run += ns
                        self._runs += 1
                        self._due = 0
                        self._changed.notify_all()
            except (OSError, RenodeError) as e:
                with self._changed:
                    was, self._connected = self._connected, False
                    self._changed.notify_all()
                if was:
                    print(f"renode clock: gone after {self._run / 1e9:.3f} s ({e})", flush=True)
                elif isinstance(e, RenodeError) and str(e) != failed:  # not only "not there yet"
                    failed = str(e)
                    print(f"renode clock: {e}", flush=True)
            finally:
                if connection is not None:
                    connection.close()
            threading.Event().wait(RETRY_SECONDS)

    def stats(self):
        with self._changed:
            return {"connected": self._connected, "t": self._run / 1e9, "steps": self._runs,
                    "waiting": self._due / 1e9}
