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

"""The nodes' time and their link to the devices, over the virtio device that each has in Renode: one exchange with it
(sim_frontend/renode/SimVirtio.cs) for each physics step, which gives the nodes their inputs and runs them for the time
of the step, and brings back what they sent in it.

A step's inputs are in the nodes' queues when the time of that step begins for them, and what they sent in it counts from
the end of the next physics step on, however long Renode took: what happens does not depend on the real time.

VirtioLink: the nodes' clock (Sim's) and their sessions with the DeviceHub, for all nodes. Connection: the exchange.
Little endian, a message 40 bytes (sim_frontend/include/zen/sim_virtio.h)."""

import socket
import struct
import threading

from device_emulation.devices import CONTROLLERS, DeviceError

HELLO = b"ZSV1"
MESSAGE_SIZE = 40
RUN, COUNT = struct.Struct("<QI"), struct.Struct("<I")
# Longer than Renode ever takes for a step: it hangs, or its host is gone
TIMEOUT_SECONDS = 10.0
RETRY_SECONDS = 0.5  # between two tries to connect

# sim_virtio.h
VERSION = 2
SESSION, DEVICE, STEPPER, PWM, GPIO_OUTPUT = 1, 2, 3, 4, 5
SESSION_OK, ERROR, INPUT, SAMPLE = 16, 18, 19, 20  # (17: of Renode's device itself)
RESET = 32
KINDS = ["", "stepper", "servo", "esc", "motor", "hall", "gpio_input", "gpio_output", "imu", "optical_flow",
         "magnetometer", "position", "encoder"]
ON = 1  # flags: active, valid, enabled
POSITIVE = 2
HEAD = struct.Struct("<BBBBHh")  # type, node, kind, flags, device id, channel (-1: none)
WORDS, LONGS = struct.Struct("<8I"), struct.Struct("<4Q")
SAMPLES = {"imu": ("accel", "gyro"), "optical_flow": ("distance", "velocity"), "magnetometer": ("field",),
           "position": ("place",), "encoder": ("position",)}


class LinkError(Exception):
    pass


class Connection:
    """One connection to Renode's server of the virtio devices (it takes one at a time)."""

    def __init__(self, address):
        self._socket = socket.create_connection(address, timeout=TIMEOUT_SECONDS)
        self._file = self._socket.makefile("rb")
        try:
            self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._socket.sendall(HELLO)
            if self._receive(len(HELLO)) != HELLO:
                raise LinkError("not the server of the nodes' virtio devices: are sim_frontend and the backend of one version?")
        except Exception:
            self.close()
            raise

    def run_for(self, ns, messages=()):
        """Give the nodes `messages` and run them for `ns` nanoseconds of virtual time. Returns the messages they sent in
        it: those of node 0 in order, then those of node 1 and so on."""
        self._socket.sendall(RUN.pack(ns, len(messages)) + b"".join(messages))
        (count,) = COUNT.unpack(self._receive(COUNT.size))
        data = self._receive(count * MESSAGE_SIZE)
        return [data[i:i + MESSAGE_SIZE] for i in range(0, len(data), MESSAGE_SIZE)]

    def close(self):
        self._file.close()  # the connection ends with both
        self._socket.close()

    def _receive(self, size):
        data = self._file.read(size) if size else b""
        if len(data) < size:
            raise LinkError("Renode closed the connection")
        return data


def encode(node, msg):
    """A message of the DeviceHub for a node."""
    kind, flags, words = 0, 0, []
    if msg["type"] == "session":
        type = SESSION_OK
    elif msg["type"] in ("hall", "gpio_input"):
        type, kind, flags, words = INPUT, KINDS.index(msg["type"]), ON * msg["active"], [msg["edges"]]
    else:
        type, kind, flags, words = SAMPLE, KINDS.index(msg["type"]), ON * msg.get("valid", True), [msg["count"]]
        for name in SAMPLES[msg["type"]]:
            words += msg[name] if isinstance(msg[name], (list, tuple)) else [msg[name]]
    return (HEAD.pack(type, node, kind, flags, msg.get("device_id", 0), msg.get("channel", -1))
            + WORDS.pack(*(w & 0xFFFFFFFF for w in words), *[0] * (8 - len(words))))


def output(type, flags, body):
    """(the kind of message, its inputs) of a message of a node, as DeviceHub.apply takes them."""
    words, longs = WORDS.unpack(body), LONGS.unpack(body)
    if type == PWM:
        return "pwm", {"period_ns": longs[0], "pulse_ns": longs[1]}
    if type == GPIO_OUTPUT:
        return "gpio_output", {"active": bool(flags & ON)}
    return "stepper", {"enabled": bool(flags & ON), "direction": "positive" if flags & POSITIVE else "negative",
                       "microstep": words[1], "step": {"count": words[0], "interval_ns": longs[1]}}


class VirtioLink:
    """The nodes at `address` (host, port) for the DeviceHub `devices`: the clock of Sim. Renode may
    come and go: the nodes' time goes on from when it is connected."""

    def __init__(self, address, devices):
        self.address = address
        self.devices = devices
        self._changed = threading.Condition()
        self._connected = False
        self._step = None  # (ns, messages) given and not run yet
        self._sent = []  # what the nodes sent in the step before
        self._rest = 0.0  # the part of a ns the steps have made so far
        self._run = 0  # ns the nodes have run since Renode was connected
        self._runs = 0
        self._inputs = []  # messages for the nodes, for the next step
        self._inputs_lock = threading.Lock()  # the DeviceHub calls _outbox under its own lock
        self._sessions = set()  # the nodes that have one
        self._declared = {}  # node -> [how many devices are still to come, [(device id, kind, channel)]]
        threading.Thread(target=self._work, name="virtio-link", daemon=True).start()

    def advance(self, dt):
        """After a physics step of `dt` seconds, in the simulation's thread. Waits until the nodes have run the step
        before and takes what they sent in it; then they run this one, while the next physics step is computed. Does
        nothing without Renode."""
        with self._changed:
            self._changed.wait_for(lambda: self._step is None or not self._connected)
            connected, sent, self._sent = self._connected, self._sent, []
        if not connected:
            self._end_all()
            return
        for m in sent:
            self._take(m)
        with self._inputs_lock:
            messages, self._inputs = self._inputs, []
        with self._changed:
            self._rest += dt * 1e9
            ns = round(self._rest)
            self._rest -= ns
            self._step = ns, messages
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
                    # the simulation's thread has to end the sessions of the connection before first
                    self._changed.wait_for(lambda: not self._sessions)
                    self._step, self._sent = None, []
                    self._run = self._runs = 0
                    self._connected = True
                print("virtio link: connected", flush=True)
                while True:
                    with self._changed:
                        self._changed.wait_for(lambda: self._step is not None)
                        ns, messages = self._step
                    sent = connection.run_for(ns, messages)
                    with self._changed:
                        self._run += ns
                        self._runs += 1
                        self._step, self._sent = None, sent
                        self._changed.notify_all()
            except (OSError, LinkError) as e:
                with self._changed:
                    was, self._connected = self._connected, False
                    self._changed.notify_all()
                if was:
                    print(f"virtio link: gone after {self._run / 1e9:.3f} s ({e})", flush=True)
                elif isinstance(e, LinkError) and str(e) != failed:  # not only "not there yet"
                    failed = str(e)
                    print(f"virtio link: {e}", flush=True)
            finally:
                if connection is not None:
                    connection.close()
            threading.Event().wait(RETRY_SECONDS)

    def stats(self):
        with self._changed:
            return {"connected": self._connected, "t": self._run / 1e9, "steps": self._runs,
                    "waiting": self._step[0] / 1e9 if self._step else 0.0}

    # ---- the nodes' messages, in the simulation's thread ----
    def _take(self, message):
        type, node, kind, flags, did, channel = HEAD.unpack_from(message)
        body = message[HEAD.size:]
        if type == SESSION:
            version, count = WORDS.unpack(body)[:2]
            self._end(node)
            if version != VERSION:
                self._refuse(node, 400, f"version {version} of the messages, not {VERSION}: build the application again")
                return
            self._declared[node] = [count, []]
            if count == 0:
                self._start(node)
        elif type == DEVICE and node in self._declared:
            self._declared[node][0] -= 1
            self._declared[node][1].append((did, KINDS[kind] if kind < len(KINDS) else f"kind {kind}", channel))
            if self._declared[node][0] == 0:
                self._start(node)
        elif type == RESET:
            self._end(node)
        elif type in (STEPPER, PWM, GPIO_OUTPUT):
            if node not in self._sessions:
                return  # from before the end of its session
            try:
                self.devices.apply(node, did, channel, *output(type, flags, body))
            except DeviceError as e:
                self._refuse(node, e.status, e.detail, did, channel)
        else:
            self._refuse(node, 400, f"unexpected message {type}")

    def _start(self, node):
        _, declared = self._declared.pop(node)
        devices = {}  # {(device id, its type): its channels, or None}
        for did, kind, channel in declared:
            if channel < 0:
                devices[did, kind] = None
            else:
                devices.setdefault((did, CONTROLLERS.get(kind, kind)), []).append((channel, kind))
        try:
            self.devices.start_session(node, [(did, type, channels) for (did, type), channels in devices.items()],
                                       lambda msg: self._outbox(node, msg))
            self._sessions.add(node)
        except DeviceError as e:
            self._refuse(node, e.status, e.detail)

    def _end(self, node):
        self._declared.pop(node, None)
        if node in self._sessions:
            self._sessions.remove(node)
            self.devices.end_session(node)
            with self._inputs_lock:  # those of the session
                self._inputs = [m for m in self._inputs if m[1] != node]

    def _end_all(self):
        with self._changed:
            for node in {*self._declared, *self._sessions}:
                self._end(node)
            self._changed.notify_all()

    def _refuse(self, node, status, detail, did=0, channel=-1):
        print(f"virtio link: node {node}: {detail}", flush=True)
        self._put(HEAD.pack(ERROR, node, 0, 0, did, channel) + WORDS.pack(status, *[0] * 7))

    def _outbox(self, node, msg):
        self._put(encode(node, msg))

    def _put(self, message):
        with self._inputs_lock:
            self._inputs.append(message)
