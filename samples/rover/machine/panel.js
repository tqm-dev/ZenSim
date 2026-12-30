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

// The rover's panel in the viewer (docs/panel.md): driving with the buttons, the keys or a headset's controllers. It talks
// to the rover's control server (../control/server.py), not to the simulation. What each key, stick and button does is
// decided there: by_hand().
const PORT = 3002; // CONTROL_PORT of ../docker-compose.yaml

// `area`: its place in a small window
const KEYS = [
  {label: 'Forward', key: 'KeyW', area: 'forward'},
  {label: 'Back', key: 'KeyS', area: 'back'},
  {label: 'Left', key: 'KeyA', area: 'left'},
  {label: 'Right', key: 'KeyD', area: 'right'},
  {label: 'Follow course', key: 'KeyC', area: 'course'},
  {label: 'Stop', key: 'Space', area: 'stop'},
];

// Without the room for one row beside the side panel, and on a phone: the buttons where their keys are
const HTML = `
<style>
  .rover { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; justify-content: center; }
  .rover > button { padding: 8px 14px; }
  .rover .text { padding: 4px 10px; background: rgba(18, 21, 24, .85); border-radius: 4px; }
  @media (max-width: 1099px), (max-height: 499px) {
    html:not(.in-headset) .project .buttons {
      display: grid; grid-template-columns: repeat(3, minmax(0, 1fr));
      grid-template-areas: "course forward stop" "left back right";
    }
    html:not(.in-headset) .project .buttons button { min-width: 0; min-height: 52px; padding: 6px 4px; }
${KEYS.map(({area}, i) => `    html:not(.in-headset) .project .buttons button:nth-child(${i + 1}) { grid-area: ${area}; }`).join('\n')}
  }
</style>
<div class="rover"><span class="text" role="status"></span></div>`;

export default function mount(element, viewer) {
  element.innerHTML = HTML;
  const {buttons, controllers, connected} = viewer.remoteControl({port: PORT, machine: 'rover', keys: KEYS});
  element.querySelector('.rover').prepend(controllers);
  element.append(buttons);

  const text = element.querySelector('.text');
  const say = what => { if (text.textContent !== what) text.textContent = what; }; // (a change is drawn anew in a headset)
  const look = async () => {
    if (!connected()) {
      say('No rover control server (docker compose -f samples/rover/docker-compose.yaml up)');
      return;
    }
    try {
      const rover = await (await fetch(`http://${location.hostname}:${PORT}/api/rover`)).json();
      say(`Rover: ${rover ? rover.state.replaceAll('_', ' ') : 'no answer'}`);
    } catch {
      // the connection above says it
    }
  };
  look();
  const timer = setInterval(look, 500);
  return () => clearInterval(timer);
}
