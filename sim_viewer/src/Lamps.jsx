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

// The machine's lamps (the scene's `lamps`), lit as the state message says. What a lamp is wired to is the
// backend's business.
export default function Lamps({lamps, states}) {
  return (
    <div className="lamps">
      {lamps.map(l => (
        <div key={l.name} className={states?.[l.name] ? 'lamp on' : 'lamp'} role="img"
          aria-label={`${l.label}: ${states?.[l.name] ? 'on' : 'off'}`}>
          <span className="bulb" />{l.label}
        </div>
      ))}
    </div>
  );
}
