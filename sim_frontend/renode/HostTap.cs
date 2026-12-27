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
// The switch's way to a TAP port of the host, open all the time. Renode's own (emulation CreateTap)
// stops reading whenever the emulation is paused, and loses the frames that come in just then. The
// backend's RunFor pauses the emulation after each physics step, hundreds of times a second: frames got
// lost all the time, and TCP sends them again only after 200 ms. This one hands every frame to
// the switch, which keeps those for a machine until the next synchronization point of the virtual time.
//
// Compiled by Renode when a script includes it (run_nodes.sh): emulation CreateHostTap "tap0" "tap" makes host.tap.
// The TAP port must exist and belong to Renode's user.
//
using System;
using System.Runtime.InteropServices;
using System.Threading;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Network;
using Antmicro.Renode.Peripherals.Network;
using Antmicro.Renode.TAPHelper;
using Antmicro.Renode.Utilities;

namespace Antmicro.Renode.HostInterfaces.Network
{
    public static class HostTapExtensions
    {
        public static void CreateHostTap(this Emulation emulation, string hostInterfaceName, string name)
        {
            emulation.HostMachine.AddHostMachineElement(new HostTap(hostInterfaceName), name);
        }
    }

    // Not an IHasOwnLife: those are what the emulation pauses
    public sealed class HostTap : IMACInterface, IHostMachineElement, IDisposable
    {
        public HostTap(string interfaceName)
        {
            MAC = EmulationManager.Instance.CurrentEmulation.MACRepository.GenerateUniqueMAC();

            var device = Marshal.StringToHGlobalAnsi(interfaceName);
            try
            {
                descriptor = TAPTools.OpenTAP(device, false);
            }
            finally
            {
                Marshal.FreeHGlobal(device);
            }
            if(descriptor < 0)
            {
                throw new RecoverableException($"Cannot open the TAP port {interfaceName}");
            }

            new Thread(Read) { Name = nameof(HostTap), IsBackground = true }.Start();
        }

        public void Dispose()
        {
            // The thread closes the port
            disposed = true;
        }

        // From the switch to the host
        public void ReceiveFrame(EthernetFrame frame)
        {
            if(disposed)
            {
                return;
            }
            var bytes = GCHandle.Alloc(frame.Bytes, GCHandleType.Pinned);
            try
            {
                if(!LibCWrapper.Write(descriptor, bytes.AddrOfPinnedObject(), frame.Bytes.Length))
                {
                    this.Log(LogLevel.Error, "Cannot write to the TAP port");
                }
            }
            finally
            {
                bytes.Free();
            }
        }

        public MACAddress MAC { get; set; }

        public event Action<EthernetFrame> FrameReady;

        // From the host to the switch
        private void Read()
        {
            while(!disposed)
            {
                var bytes = LibCWrapper.Read(descriptor, MaximumLength, PollMilliseconds, () => disposed);
                if(bytes == null || bytes.Length == 0)
                {
                    continue;
                }
                if(Misc.TryCreateFrameOrLogWarning(this, bytes, out var frame, addCrc: true))
                {
                    FrameReady?.Invoke(frame);
                }
            }
            LibCWrapper.Close(descriptor);
        }

        private volatile bool disposed;
        private readonly int descriptor;

        private const int MaximumLength = 1522;
        private const int PollMilliseconds = 100;
    }
}
