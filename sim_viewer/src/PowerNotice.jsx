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

// Says that the computer that runs ZenSim saves power, which slows the simulation down (the backend's host_power.py),
// and how to change it. It goes by itself when the setting is changed.
import {useState} from 'react';

const NEVER = 'zensim.powerNotice.never'; // in localStorage: not to show it in this browser again

const never = () => {
  try { return localStorage.getItem(NEVER) !== null; } catch { return false; } // (storage may be blocked)
};

/** `setting`: what Linux calls it, such as balance_performance. */
export default function PowerNotice({setting}) {
  const [closed, setClosed] = useState(never);
  if (closed) return null;
  const close = forever => {
    if (forever) try { localStorage.setItem(NEVER, '1'); } catch { /* until the page is opened again */ }
    setClosed(true);
  };
  return (
    <div className="notice page-only" role="alert">
      <h2>The simulation may run slowly</h2>
      <p>The computer that runs ZenSim is set to save power (<b>{setting}</b>). The simulation can fall behind real time, and the controls respond late.</p>
      <p>For full speed, choose the power mode &ldquo;Performance&rdquo; in its settings, or run there (not in a container):</p>
      <code>powerprofilesctl set performance</code>
      <p className="dim">To go back: powerprofilesctl set balanced</p>
      <div className="bar">
        <button onClick={() => close(false)}>Close</button>
        <button onClick={() => close(true)}>Do not show again</button>
      </div>
    </div>
  );
}
