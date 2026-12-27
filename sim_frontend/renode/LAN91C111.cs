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
// The nodes' Ethernet controller: Renode's SMC91X without its crash on short frames. Renode 1.17.1 reads
// past the end of a received frame shorter than 64 bytes with an odd length (SMC91X.ReceiveFrame),
// which ends the whole emulation. A real Ethernet has no such frame: the sender pads it. So does this.
//
// Compiled by Renode when a script includes it (node.resc).
//
using System;

using Antmicro.Renode.Network;

namespace Antmicro.Renode.Peripherals.Network
{
    // IMACInterface again: the switch then calls this ReceiveFrame, not the base class's
    public class LAN91C111 : SMC91X, IMACInterface
    {
        public new void ReceiveFrame(EthernetFrame frame)
        {
            if(frame.Bytes.Length < MinimumLength)
            {
                var padded = new byte[MinimumLength];
                Array.Copy(frame.Bytes, padded, frame.Bytes.Length);
                if(!EthernetFrame.TryCreateEthernetFrame(padded, false, out frame))
                {
                    return;
                }
            }
            base.ReceiveFrame(frame);
        }

        private const int MinimumLength = 64;
    }
}
