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

// The rover's panel in the viewer (docs/panel.md): the driver's buttons. The names are those of io_model.yaml.
const BUTTONS = [
  {name: 'forward', label: 'Forward', key: 'KeyW'},
  {name: 'back', label: 'Back', key: 'KeyS'},
  {name: 'left', label: 'Left', key: 'KeyA'},
  {name: 'right', label: 'Right', key: 'KeyD'},
  {name: 'course', label: 'Follow course', key: 'KeyC'},
  {name: 'stop', label: 'Stop', key: 'Space'},
];

// Without the room for one row beside the side panel, and on a phone: the buttons where their keys are
const STYLE = `
  @media (max-width: 1099px), (max-height: 499px) {
    html:not(.in-headset) .project .buttons {
      display: grid; grid-template-columns: repeat(3, minmax(0, 1fr));
      grid-template-areas: "course forward stop" "left back right";
    }
    html:not(.in-headset) .project .buttons button { min-width: 0; min-height: 52px; padding: 6px 4px; }
${BUTTONS.map(({name}, i) => `    html:not(.in-headset) .project .buttons button:nth-child(${i + 1}) { grid-area: ${name}; }`).join('\n')}
  }`;

export default function mount(element, viewer) {
  const style = document.createElement('style');
  style.textContent = STYLE;
  element.append(style, viewer.switches(BUTTONS));
}
