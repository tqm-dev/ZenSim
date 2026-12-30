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
// And without its loss of buffers. Renode makes a write of one byte a read and a write of the word around it. The
// interrupts' status and their mask share a word, and writing a status bit clears it: so each write of the mask cleared
// the status too. When Zephyr's interrupt handler wrote the mask while a sender waited for its buffer, the sender
// did not see that it had got one ("Alloc TX mem timeout"), and the buffer, one of 4, was never free again. Frames got
// lost, more and more of them. Here a byte of that word is written alone, as in the real controller.
//
// Compiled by Renode when a script includes it (node.resc).
//
using System;

using Antmicro.Renode.Network;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Network
{
    // IMACInterface again: the switch then calls this ReceiveFrame, not the base class's.
    // IBytePeripheral: the bus then gives the bytes to this, and does not make words of them
    public class LAN91C111 : SMC91X, IMACInterface, IBytePeripheral
    {
        public byte ReadByte(long offset)
        {
            return (byte)(ReadWord(offset & ~1L) >> Shift(offset));
        }

        public void WriteByte(long offset, byte value)
        {
            var word = offset & ~1L;
            int other = ReadWord(word) & (0xFF00 >> Shift(offset));
            if(offset == InterruptMask && (ReadWord(BankSelect) & 0xFF) == InterruptBank)
            {
                other = 0; // clears no status
            }
            WriteWord(word, (ushort)(other | (value << Shift(offset))));
        }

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

        private static int Shift(long offset)
        {
            return (int)(offset & 1) * 8;
        }

        private const int MinimumLength = 64;
        private const long InterruptMask = 0xD; // the status is the byte before it
        private const long BankSelect = 0xE;
        private const int InterruptBank = 2;
    }
}
