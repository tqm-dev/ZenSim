// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Takuma Hayashi
//
// This file is part of ZenSim.
//
// This program is free software: you can redistribute it and/or modify it under the terms of the GNU Affero
// General Public License as published by the Free Software Foundation; either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero General Public
// License for more details.
//
// You should have received a copy of the GNU Affero General Public License along with this program. If not, see
// <https://www.gnu.org/licenses/>.
//
// The nodes' virtio devices to the simulation backend, and their server. All are virtio-mmio (version 2, split
// virtqueues: VirtioMmio).
//
// SimVirtio is a device of a kind of its own. Queue 0 takes the node's messages, queue 1 gives it the backend's. A
// message is always 40 bytes (include/zen/sim_virtio.h). Its configuration space holds the number of the node.
//
// SimVirtioGpio is the GPIO device of the virtio specification (5.18), for Zephyr's driver of it (virtio,gpio). It sends
// and takes the same messages for its lines, beside the node's SimVirtio: the session in that one declares the lines,
// and says at which address their device is.
//
// SimVirtioServer runs the nodes' time: for each step of the
// simulation the backend sends the messages for the nodes and how long they are to run; they are in the nodes' queues
// before the virtual time goes on, and the answer has all that the nodes sent in that time. While the nodes run,
// nothing waits for the backend, and while the backend writes to the queues no node runs.
//
//   backend to server   at the start: "ZSV1"; then for each step: ns (uint64), count (uint32), count messages
//   server to backend   at the start: "ZSV1"; then for each step: count (uint32), count messages
//
// Renode's own VirtIOMMIO is not its base: its virtqueue compares the 16-bit index of the available ring with a
// counter that does not wrap, and stops after 65535 buffers.
//
// Compiled by Renode when a script includes it (run_nodes.sh); mps2_an521.repl has the devices.
//
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Threading;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // The registers and the queues. What a device does with the buffers is the derived class's
    [AllowedTranslations(AllowedTranslation.WordToDoubleWord)]
    public abstract class VirtioMmio : IDoubleWordPeripheral, IKnownSize
    {
        protected VirtioMmio(IMachine machine, uint deviceId, uint features, int queueCount)
        {
            this.deviceId = deviceId;
            this.features = features;
            Bus = machine.GetSystemBus(this);
            Queues = Enumerable.Range(0, queueCount).Select(_ => new Queue()).ToArray();
        }

        public uint ReadDoubleWord(long offset)
        {
            lock(Sync)
            {
                switch((Registers)offset)
                {
                case Registers.Magic:
                    return 0x74726976;
                case Registers.Version:
                    return 2;
                case Registers.DeviceId:
                    return deviceId;
                case Registers.VendorId:
                    return VendorId;
                case Registers.DeviceFeatures:
                    // The device's own, and VIRTIO_F_VERSION_1, bit 32
                    return deviceFeaturesSelect == 0 ? features : deviceFeaturesSelect == 1 ? 1u : 0u;
                case Registers.QueueSizeMax:
                    return Selected == null ? 0u : QueueSizeMax;
                case Registers.QueueReady:
                    return Selected?.Ready == true ? 1u : 0u;
                case Registers.InterruptStatus:
                    return interruptStatus;
                case Registers.Status:
                    return status;
                case Registers.ConfigGeneration:
                    return 0;
                default:
                    if(offset >= (long)Registers.Config)
                    {
                        return ReadConfiguration(offset - (long)Registers.Config);
                    }
                    this.Log(LogLevel.Warning, "Read of the unknown register 0x{0:X}", offset);
                    return 0;
                }
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            lock(Sync)
            {
                switch((Registers)offset)
                {
                case Registers.DeviceFeaturesSelect:
                    deviceFeaturesSelect = value;
                    break;
                case Registers.DriverFeaturesSelect:
                    driverFeaturesSelect = value;
                    break;
                case Registers.DriverFeatures:
                    driverFeatures[driverFeaturesSelect & 1] = value;
                    break;
                case Registers.QueueSelect:
                    queueSelect = value;
                    break;
                case Registers.QueueSize:
                    OnSelected(q => q.Size = value);
                    break;
                case Registers.QueueReady:
                    OnSelected(q => q.Ready = value == 1 && q.Size > 0 && q.Size <= QueueSizeMax);
                    break;
                case Registers.QueueNotify:
                    if(!InUse || value >= Queues.Length || !Queues[value].Ready)
                    {
                        this.Log(LogLevel.Error, "Notification of queue {0}, which is not in use", value);
                        break;
                    }
                    Notified((int)value);
                    break;
                case Registers.InterruptAck:
                    interruptStatus &= ~value;
                    IRQ.Set(interruptStatus != 0);
                    break;
                case Registers.Status:
                    if(value == 0)
                    {
                        Reset();
                        break;
                    }
                    // FEATURES_OK stays off for a driver of the legacy interface, or with features there are not
                    status = (value & FeaturesOk) != 0 && (driverFeatures[1] != 1 || (driverFeatures[0] & ~features) != 0)
                        ? value & ~FeaturesOk : value;
                    break;
                case Registers.QueueDescLow:
                    OnSelected(q => q.Desc = value);
                    break;
                case Registers.QueueDriverLow:
                    OnSelected(q => q.Avail = value);
                    break;
                case Registers.QueueDeviceLow:
                    OnSelected(q => q.Used = value);
                    break;
                case Registers.QueueDescHigh:
                case Registers.QueueDriverHigh:
                case Registers.QueueDeviceHigh:
                    // The nodes have 32-bit addresses
                    break;
                default:
                    this.Log(LogLevel.Warning, "Write of 0x{0:X} to the unknown register 0x{1:X}", value, offset);
                    break;
                }
            }
        }

        // Also by the driver when it starts
        public void Reset()
        {
            lock(Sync)
            {
                ResetDevice();
                foreach(var q in Queues)
                {
                    q.Clear();
                }
                status = interruptStatus = queueSelect = deviceFeaturesSelect = driverFeaturesSelect = 0;
                Array.Clear(driverFeatures, 0, driverFeatures.Length);
                IRQ.Set(false);
            }
        }

        public GPIO IRQ { get; } = new GPIO();

        public long Size => 0x200;

        // Before the registers are cleared
        protected abstract void ResetDevice();

        // The driver has put buffers into the queue
        protected abstract void Notified(int queue);

        protected abstract uint ReadConfiguration(long offset);

        // The next chain of buffers that the driver made available, or null
        protected Chain TakeChain(Queue q)
        {
            if(!q.Ready || Bus.ReadWord(q.Avail + 2) == q.NextAvail)
            {
                return null;
            }
            var chain = new Chain { Head = Bus.ReadWord(q.Avail + 4 + 2 * (ulong)(q.NextAvail % q.Size)) };
            q.NextAvail++; // both are 16-bit, and wrap
            ushort flags = DescriptorNext;
            for(var next = chain.Head; (flags & DescriptorNext) != 0 && chain.Buffers.Count < q.Size;)
            {
                var descriptor = Bus.ReadBytes(q.Desc + 16 * (ulong)(next % q.Size), 16);
                flags = BitConverter.ToUInt16(descriptor, 12);
                next = BitConverter.ToUInt16(descriptor, 14);
                chain.Buffers.Add(new Buffer
                {
                    Address = BitConverter.ToUInt64(descriptor, 0),
                    Length = BitConverter.ToUInt32(descriptor, 8),
                    Writable = (flags & DescriptorWrite) != 0,
                });
            }
            return chain;
        }

        protected void GiveBack(Queue q, Chain chain, int written)
        {
            var entry = q.Used + 4 + 8 * (ulong)(q.NextUsed % q.Size);
            Bus.WriteDoubleWord(entry, chain.Head);
            Bus.WriteDoubleWord(entry + 4, (uint)written);
            q.NextUsed++;
            Bus.WriteWord(q.Used + 2, q.NextUsed);
            interruptStatus |= UsedBuffer;
            IRQ.Set(true);
        }

        // The driver has set the device up
        protected bool InUse => (status & DriverOk) != 0;

        protected readonly Queue[] Queues;
        protected readonly IBusController Bus;
        protected readonly object Sync = new object();

        private void OnSelected(Action<Queue> action)
        {
            if(Selected == null)
            {
                this.Log(LogLevel.Error, "There is no queue {0}", queueSelect);
                return;
            }
            action(Selected);
        }

        private Queue Selected => queueSelect < Queues.Length ? Queues[queueSelect] : null;

        private uint status;
        private uint interruptStatus;
        private uint queueSelect;
        private uint deviceFeaturesSelect;
        private uint driverFeaturesSelect;
        private readonly uint[] driverFeatures = new uint[2];
        private readonly uint deviceId;
        private readonly uint features;

        private const uint VendorId = 0x5A53;
        private const uint QueueSizeMax = 256;
        private const uint DriverOk = 1 << 2;
        private const uint FeaturesOk = 1 << 3;
        private const uint UsedBuffer = 1;
        private const ushort DescriptorNext = 1;
        private const ushort DescriptorWrite = 2;

        protected class Buffer
        {
            public ulong Address;
            public uint Length;
            public bool Writable;
        }

        protected class Chain
        {
            public ushort Head;
            public readonly List<Buffer> Buffers = new List<Buffer>();
        }

        protected class Queue
        {
            public void Clear()
            {
                Ready = false;
                Size = 0;
                Desc = Avail = Used = 0;
                NextAvail = NextUsed = 0;
            }

            public bool Ready;
            public uint Size;
            public ulong Desc;
            public ulong Avail;
            public ulong Used;
            public ushort NextAvail;
            public ushort NextUsed;
        }

        private enum Registers : long
        {
            Magic = 0x00,
            Version = 0x04,
            DeviceId = 0x08,
            VendorId = 0x0C,
            DeviceFeatures = 0x10,
            DeviceFeaturesSelect = 0x14,
            DriverFeatures = 0x20,
            DriverFeaturesSelect = 0x24,
            QueueSelect = 0x30,
            QueueSizeMax = 0x34,
            QueueSize = 0x38,
            QueueReady = 0x44,
            QueueNotify = 0x50,
            InterruptStatus = 0x60,
            InterruptAck = 0x64,
            Status = 0x70,
            QueueDescLow = 0x80,
            QueueDescHigh = 0x84,
            QueueDriverLow = 0x90,
            QueueDriverHigh = 0x94,
            QueueDeviceLow = 0xA0,
            QueueDeviceHigh = 0xA4,
            ConfigGeneration = 0xFC,
            Config = 0x100,
        }
    }

    // As in include/zen/sim_virtio.h
    internal static class Messages
    {
        public static byte[] Make(byte type, byte kind = 0, byte flags = 0, ushort device = 0, short channel = -1)
        {
            var m = new byte[SimVirtio.MessageSize];
            m[0] = type;
            m[2] = kind;
            m[3] = flags;
            BitConverter.GetBytes(device).CopyTo(m, 4);
            BitConverter.GetBytes(channel).CopyTo(m, 6);
            return m;
        }

        public static ushort Device(byte[] m) => BitConverter.ToUInt16(m, 4);

        public static short Channel(byte[] m) => BitConverter.ToInt16(m, 6);

        public static uint Word(byte[] m, int i) => BitConverter.ToUInt32(m, 8 + 4 * i);

        public const byte Session = 1;
        public const byte Declaration = 2;
        public const byte GpioOutput = 5;
        public const byte SessionOk = 16;
        public const byte Closed = 17;
        public const byte Input = 19;
        public const byte ResetNode = 32;
        public const byte KindGpioOutput = 7;
        public const byte Active = 1;
        public const byte ActiveLow = 4;
    }

    public class SimVirtio : VirtioMmio
    {
        public SimVirtio(IMachine machine) : base(machine, DeviceId, 0, 2)
        {
        }

        // From the server, while no node runs: a message for the node. One that it has no buffer for waits, in order
        public void Send(byte[] message)
        {
            lock(Sync)
            {
                if(!InUse)
                {
                    return; // the node starts with a session message, and its state comes after that
                }
                if(message[0] == Messages.Input && lines.TryGetValue(Line(message), out var gpio))
                {
                    gpio.SetInput(Messages.Channel(message), (message[3] & Messages.Active) != 0);
                    return;
                }
                if(waiting.Count >= WaitingMax)
                {
                    if(!full)
                    {
                        full = true;
                        this.Log(LogLevel.Error, "node {0} does not take its messages: more are lost", Node);
                    }
                    return;
                }
                waiting.Enqueue(message);
                Deliver();
                if(message[0] == Messages.SessionOk)
                {
                    // The backend's outputs start off: as the node's are
                    session = true;
                    foreach(var line in lines.OrderBy(l => l.Key))
                    {
                        line.Value.SendOutput(line.Key.Item2);
                    }
                }
                else if(message[0] == Messages.Closed)
                {
                    session = false;
                }
            }
        }

        // To the server, while no node runs: what the node sent since the last time
        public List<byte[]> Take()
        {
            lock(Sync)
            {
                var result = sent;
                sent = new List<byte[]>();
                return result;
            }
        }

        // From a SimVirtioGpio of the node: a change of an output. Outside a session it is not missed: the next one
        // starts with the outputs as they are
        public void OutputChanged(byte[] message)
        {
            lock(Sync)
            {
                if(session)
                {
                    Add(message);
                }
            }
        }

        // The backend is another one: a node with a session starts again
        public void Restart()
        {
            lock(Sync)
            {
                sent.Clear();
                waiting.Clear();
                Send(Messages.Make(Messages.Closed));
            }
        }

        public uint Node { get; set; } = NoNumber;

        public const int MessageSize = 40;

        // What was on the way to the node belongs to its life before. The messages it sent still count
        protected override void ResetDevice()
        {
            if(InUse)
            {
                Add(Messages.Make(Messages.ResetNode));
            }
            waiting.Clear();
            lines.Clear();
            full = session = false;
        }

        protected override uint ReadConfiguration(long offset)
        {
            return offset == 0 ? Node : 0;
        }

        protected override void Notified(int queue)
        {
            if(queue == QueueToBackend)
            {
                Collect();
            }
            else
            {
                Deliver();
            }
        }

        private void Add(byte[] message)
        {
            message[1] = (byte)Node;
            sent.Add(message);
        }

        private void Collect()
        {
            var q = Queues[QueueToBackend];
            for(var chain = TakeChain(q); chain != null; chain = TakeChain(q))
            {
                var buffer = chain.Buffers[0];
                if(chain.Buffers.Count != 1 || buffer.Length != MessageSize || buffer.Writable)
                {
                    this.Log(LogLevel.Error, "A message of {0} bytes in place of {1}: dropped", buffer.Length, MessageSize);
                }
                else
                {
                    var message = Bus.ReadBytes(buffer.Address, MessageSize);
                    if(message[0] == Messages.Session)
                    {
                        lines.Clear();
                        session = false;
                    }
                    else if(message[0] == Messages.Declaration && Messages.Word(message, 0) != 0)
                    {
                        Connect(message, Messages.Word(message, 0));
                    }
                    Add(message);
                }
                GiveBack(q, chain, 0);
            }
        }

        private void Deliver()
        {
            var q = Queues[QueueToNode];
            while(waiting.Count > 0)
            {
                var chain = TakeChain(q);
                if(chain == null)
                {
                    return;
                }
                var buffer = chain.Buffers[0];
                if(buffer.Length < MessageSize || !buffer.Writable)
                {
                    this.Log(LogLevel.Error, "A buffer of {0} bytes for a message: not used", buffer.Length);
                    GiveBack(q, chain, 0);
                    continue;
                }
                Bus.WriteBytes(waiting.Dequeue(), buffer.Address);
                GiveBack(q, chain, MessageSize);
            }
            full = false;
        }

        // A channel on a SimVirtioGpio, at the address
        private void Connect(byte[] declaration, uint address)
        {
            if(!(Bus.WhatPeripheralIsAt(address) is SimVirtioGpio gpio))
            {
                this.Log(LogLevel.Error, "node {0}: there is no virtio GPIO device at 0x{1:X}", Node, address);
                return;
            }
            lines[Line(declaration)] = gpio;
            gpio.Connect(this, declaration);
        }

        private static Tuple<ushort, short> Line(byte[] m) => Tuple.Create(Messages.Device(m), Messages.Channel(m));

        private bool full;
        private bool session;
        private List<byte[]> sent = new List<byte[]>();
        private readonly Queue<byte[]> waiting = new Queue<byte[]>();
        private readonly Dictionary<Tuple<ushort, short>, SimVirtioGpio> lines =
            new Dictionary<Tuple<ushort, short>, SimVirtioGpio>();

        private const uint DeviceId = 0xFFF0; // none of the specification's: the device is the simulation's own
        private const int WaitingMax = 4096;
        private const int QueueToBackend = 0;
        private const int QueueToNode = 1;
        // Until run_nodes.sh gives it one
        private const uint NoNumber = uint.MaxValue;
    }

    public class SimVirtioGpio : VirtioMmio
    {
        // lines: as the ngpios of its devicetree node
        public SimVirtioGpio(IMachine machine, int lines = 32) : base(machine, DeviceId, FeatureIrq, 2)
        {
            this.lines = Enumerable.Range(0, lines).Select(_ => new Line()).ToArray();
        }

        // By the node's session: the line is the channel of this declaration
        public void Connect(SimVirtio link, byte[] declaration)
        {
            lock(Sync)
            {
                var channel = Messages.Channel(declaration);
                if(channel < 0 || channel >= lines.Length)
                {
                    this.Log(LogLevel.Error, "There is no line {0}", channel);
                    return;
                }
                this.link = link;
                device = Messages.Device(declaration);
                lines[channel].Output = declaration[2] == Messages.KindGpioOutput;
                lines[channel].ActiveLow = (declaration[3] & Messages.ActiveLow) != 0;
            }
        }

        // From the backend, while no node runs: the switch or the sensor on the line
        public void SetInput(int channel, bool active)
        {
            lock(Sync)
            {
                var line = lines[channel];
                var level = active != line.ActiveLow;
                if(level == line.Input)
                {
                    return;
                }
                line.Input = level;
                // An edge with no buffer to tell it waits for one
                line.Edge |= (line.IrqType & (level ? IrqRising : IrqFalling)) != 0;
                Report(line);
            }
        }

        // The level of an output, for the backend. A line that the application has not made an output yet drives nothing
        public void SendOutput(int channel)
        {
            lock(Sync)
            {
                var line = lines[channel];
                if(line.Output)
                {
                    line.Sent = line.Direction == DirectionOut && line.Value != line.ActiveLow;
                    link.OutputChanged(Message(channel, line));
                }
            }
        }

        protected override void ResetDevice()
        {
            foreach(var line in lines)
            {
                line.Clear();
            }
        }

        protected override uint ReadConfiguration(long offset)
        {
            // ngpio; no names
            return offset == 0 ? (uint)lines.Length : 0;
        }

        protected override void Notified(int queue)
        {
            var q = Queues[queue];
            for(var chain = TakeChain(q); chain != null; chain = TakeChain(q))
            {
                if(chain.Buffers.Count != 2 || chain.Buffers[0].Writable || !chain.Buffers[1].Writable
                    || chain.Buffers[0].Length != (queue == QueueRequest ? 8 : 2))
                {
                    this.Log(LogLevel.Error, "A malformed request in queue {0}", queue);
                    GiveBack(q, chain, 0);
                    continue;
                }
                var request = Bus.ReadBytes(chain.Buffers[0].Address, (int)chain.Buffers[0].Length);
                if(queue == QueueRequest)
                {
                    var ok = TryRequest(request, out var value);
                    Bus.WriteBytes(new[] { ok ? StatusOk : StatusError, value }, chain.Buffers[1].Address);
                    GiveBack(q, chain, 2);
                    continue;
                }

                // A buffer to tell an interrupt of a line with
                var number = BitConverter.ToUInt16(request, 0);
                if(number >= lines.Length || lines[number].IrqType == IrqNone || lines[number].Event != null)
                {
                    Tell(chain, IrqInvalid);
                    continue;
                }
                lines[number].Event = chain;
                Report(lines[number]);
            }
        }

        private bool TryRequest(byte[] request, out byte result)
        {
            result = 0;
            var type = BitConverter.ToUInt16(request, 0);
            var number = BitConverter.ToUInt16(request, 2);
            var value = BitConverter.ToUInt32(request, 4);
            if(number >= lines.Length)
            {
                return false;
            }
            var line = lines[number];
            switch(type)
            {
            case RequestGetDirection:
                result = line.Direction;
                return true;
            case RequestSetDirection:
                if(value > DirectionIn)
                {
                    return false;
                }
                line.Direction = (byte)value;
                Changed(number, line);
                return true;
            case RequestGetValue:
                result = (byte)((line.Direction == DirectionOut ? line.Value : line.Input) ? 1 : 0);
                return true;
            case RequestSetValue:
                line.Value = value != 0;
                Changed(number, line);
                return true;
            case RequestIrqType:
                if(value != IrqNone && value != IrqRising && value != IrqFalling && value != IrqBoth && value != IrqHigh
                    && value != IrqLow)
                {
                    return false;
                }
                line.IrqType = value;
                line.Edge = false;
                if(value == IrqNone && line.Event != null)
                {
                    Tell(line.Event, IrqInvalid);
                    line.Event = null;
                }
                return true;
            default:
                return false;
            }
        }

        private void Changed(int channel, Line line)
        {
            var active = line.Direction == DirectionOut && line.Value != line.ActiveLow;
            if(line.Output && active != line.Sent)
            {
                line.Sent = active;
                link.OutputChanged(Message(channel, line));
            }
        }

        private byte[] Message(int channel, Line line)
        {
            return Messages.Make(Messages.GpioOutput, Messages.KindGpioOutput, line.Sent ? Messages.Active : (byte)0, device,
                (short)channel);
        }

        // Tell the line's interrupt, if there is one and a buffer for it
        private void Report(Line line)
        {
            var on = line.Edge || (line.IrqType == IrqHigh && line.Input) || (line.IrqType == IrqLow && !line.Input);
            if(on && line.Event != null)
            {
                var chain = line.Event;
                line.Event = null;
                line.Edge = false;
                Tell(chain, IrqValid);
            }
        }

        private void Tell(Chain chain, byte status)
        {
            Bus.WriteBytes(new[] { status }, chain.Buffers[1].Address);
            GiveBack(Queues[QueueEvent], chain, 1);
        }

        private SimVirtio link;
        private ushort device;
        private readonly Line[] lines;

        private const uint DeviceId = 41;
        private const uint FeatureIrq = 1;
        private const int QueueRequest = 0;
        private const int QueueEvent = 1;
        private const ushort RequestGetDirection = 2;
        private const ushort RequestSetDirection = 3;
        private const ushort RequestGetValue = 4;
        private const ushort RequestSetValue = 5;
        private const ushort RequestIrqType = 6;
        private const byte StatusOk = 0;
        private const byte StatusError = 1;
        private const byte DirectionOut = 1;
        private const byte DirectionIn = 2;
        private const uint IrqNone = 0;
        private const uint IrqRising = 1;
        private const uint IrqFalling = 2;
        private const uint IrqBoth = 3;
        private const uint IrqHigh = 4;
        private const uint IrqLow = 8;
        private const byte IrqInvalid = 0;
        private const byte IrqValid = 1;

        private class Line
        {
            // What the node set. The level on an input stays: it is the switch's or the sensor's
            public void Clear()
            {
                Output = ActiveLow = false;
                Direction = 0;
                Value = Sent = Edge = false;
                IrqType = IrqNone;
                Event = null;
            }

            public bool Output;
            public bool ActiveLow;
            public byte Direction;
            public bool Value;
            public bool Sent; // what the backend has
            public bool Input;
            public uint IrqType;
            public bool Edge; // one that is not told yet
            public Chain Event;
        }
    }

    public static class SimVirtioServerExtensions
    {
        // After the machines: it serves the devices there are
        public static void CreateSimVirtioServer(this Emulation emulation, string name, int port)
        {
            emulation.HostMachine.AddHostMachineElement(new SimVirtioServer(emulation, port), name);
        }
    }

    public sealed class SimVirtioServer : IHostMachineElement, IDisposable
    {
        public SimVirtioServer(Emulation emulation, int port)
        {
            this.emulation = emulation;
            foreach(var machine in emulation.Machines)
            {
                foreach(var device in machine.GetPeripheralsOfType<SimVirtio>())
                {
                    if(device.Node > 255 || devices.ContainsKey((byte)device.Node))
                    {
                        throw new RecoverableException($"SimVirtio: node {device.Node}: each needs a number of its own, 0 to 255");
                    }
                    devices.Add((byte)device.Node, device);
                }
            }
            listener = new TcpListener(IPAddress.Any, port);
            listener.Start();
            new Thread(Serve) { Name = nameof(SimVirtioServer), IsBackground = true }.Start();
        }

        public void Dispose()
        {
            disposed = true;
            listener.Stop();
        }

        // One backend at a time
        private void Serve()
        {
            while(!disposed)
            {
                try
                {
                    using(var client = listener.AcceptTcpClient())
                    {
                        client.NoDelay = true;
                        using(var stream = new BufferedStream(client.GetStream(), 1 << 16))
                        {
                            Run(stream);
                        }
                    }
                }
                catch(Exception e) when(e is IOException || e is SocketException || e is ObjectDisposedException)
                {
                    // The backend is gone: the nodes stand still until the next one
                    if(!disposed)
                    {
                        this.Log(LogLevel.Info, "The backend is gone ({0})", e.Message);
                    }
                }
                catch(Exception e)
                {
                    this.Log(LogLevel.Error, "{0}", e);
                }
            }
        }

        private void Run(Stream stream)
        {
            var header = new byte[12];
            ReadAll(stream, header, Hello.Length);
            if(!header.Take(Hello.Length).SequenceEqual(Hello))
            {
                this.Log(LogLevel.Error, "A connection that is not the backend's");
                return;
            }
            stream.Write(Hello, 0, Hello.Length);
            stream.Flush();
            foreach(var device in devices.Values)
            {
                device.Restart();
            }

            while(!disposed)
            {
                ReadAll(stream, header, header.Length);
                var ns = BitConverter.ToUInt64(header, 0);
                var count = BitConverter.ToUInt32(header, 8);
                for(var i = 0; i < count; i++)
                {
                    var message = new byte[SimVirtio.MessageSize];
                    ReadAll(stream, message, message.Length);
                    if(devices.TryGetValue(message[1], out var device))
                    {
                        device.Send(message);
                    }
                }

                // Returns when the nodes have stopped again
                emulation.RunFor(TimeInterval.FromNanoseconds(ns));

                // Always in the order of the nodes
                var sent = devices.Values.SelectMany(d => d.Take()).ToList();
                stream.Write(BitConverter.GetBytes((uint)sent.Count), 0, 4);
                foreach(var message in sent)
                {
                    stream.Write(message, 0, message.Length);
                }
                stream.Flush();
            }
        }

        private static void ReadAll(Stream stream, byte[] into, int length)
        {
            for(var done = 0; done < length;)
            {
                var n = stream.Read(into, done, length - done);
                if(n == 0)
                {
                    throw new EndOfStreamException("closed");
                }
                done += n;
            }
        }

        private volatile bool disposed;
        private readonly Emulation emulation;
        private readonly TcpListener listener;
        private readonly SortedDictionary<byte, SimVirtio> devices = new SortedDictionary<byte, SimVirtio>();

        private static readonly byte[] Hello = { (byte)'Z', (byte)'S', (byte)'V', (byte)'1' };
    }
}
