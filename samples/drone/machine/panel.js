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

// The drone's panel in the viewer (docs/panel.md): flying by hand with the buttons, the keys or a headset's controllers,
// and the autopilot. It talks to the drone's control server (../control/server.py), not to the simulation. What each key,
// stick and button does is decided there: by_hand().
const PORT = 3001; // CONTROL_PORT of ../docker-compose.yaml

// `area`: its place on a phone
const KEYS = [
  {label: 'Take off', key: 'KeyT', area: 'takeoff'},
  {label: 'Land', key: 'KeyL', area: 'land'},
  {label: 'Forward', key: 'KeyW', area: 'forward'},
  {label: 'Back', key: 'KeyS', area: 'back'},
  {label: 'Left', key: 'KeyA', area: 'left'},
  {label: 'Right', key: 'KeyD', area: 'right'},
  {label: 'Turn left', key: 'KeyQ', area: 'turn_left'},
  {label: 'Turn right', key: 'KeyE', area: 'turn_right'},
  {label: 'Up', key: 'KeyR', area: 'up'},
  {label: 'Down', key: 'KeyF', area: 'down'},
];

// The autopilot's plan for one drone (../control/autopilot.py)
const SQUARE = [
  {do: 'takeoff'},
  ...Array(4).fill([{do: 'move', forward: 1}, {do: 'turn', left: 90}]).flat(),
  {do: 'land'},
];

// For several, from where they are: all at once to the place of the one opposite, and back
const cross = drones => ({
  drones: Object.fromEntries(drones.map(({drone, place}, i) => {
    const go = ([x, y]) => ({do: 'go', x: Number(x.toFixed(1)), y: Number(y.toFixed(1))});
    const opposite = drones[(i + Math.floor(drones.length / 2)) % drones.length];
    return [drone, [{do: 'takeoff'}, go(opposite.place), {do: 'wait', seconds: 1}, go(place), {do: 'land'}]];
  })),
});
const lines = (list, indent) => list.map(step => `${indent}${JSON.stringify(step)}`).join(',\n');
const written = plan => (Array.isArray(plan) ? `[${lines(plan, ' ').trimStart()}]`
  : `{"drones": {\n${Object.entries(plan.drones).map(([n, steps]) => ` "${n}": [\n${lines(steps, '  ')}]`).join(',\n')}}}`);

const HTML = `
<style>
  .drone { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; justify-content: center; }
  .project .buttons { flex-wrap: wrap; justify-content: center; }
  .project .buttons button { min-width: 84px; padding: 12px 10px; }
  .drone > button { padding: 8px 14px; }
  .drone .text { padding: 4px 10px; background: rgba(18, 21, 24, .85); border-radius: 4px; }
  .drone details { border: 0; padding: 4px 10px; background: rgba(18, 21, 24, .85); border-radius: 4px; }
  .drone textarea { width: min(520px, 80vw); height: 130px; background: #1c2126; color: inherit; border: 1px solid #47515a;
                    font: 12px ui-monospace, monospace; }
  /* On a phone: the buttons where their keys are, turning and moving in the middle, take off, land, up and down at the sides */
  @media (max-width: 699px), (max-height: 499px) {
    html:not(.in-headset) .project .buttons {
      display: grid; grid-template-columns: repeat(5, minmax(0, 1fr)); gap: 6px;
      grid-template-areas: "takeoff turn_left forward turn_right up" "land left back right down";
    }
    html:not(.in-headset) .project .buttons button { min-width: 0; min-height: 52px; padding: 6px 2px; }
    html:not(.in-headset) .drone textarea { box-sizing: border-box; height: min(130px, 25vh); }
${KEYS.map(({area}, i) => `    html:not(.in-headset) .project .buttons button:nth-child(${i + 1}) { grid-area: ${area}; }`).join('\n')}
  }
</style>
<div class="drone">
  <button class="which" hidden>Drone: 1</button>
  <button class="headset-only sticks" disabled>Sticks: mode 1</button>
  <button class="fly">Fly the plan</button>
  <button class="stop">Stop</button>
  <span class="text" role="status"></span>
  <details class="page-only"><summary>Plan</summary><textarea spellcheck="false" aria-label="Plan of the autopilot"></textarea></details>
</div>`;

export default function mount(element, viewer) {
  element.innerHTML = HTML;
  const $ = selector => element.querySelector(selector);
  const plan = $('textarea');
  let suggested = written(SQUARE); // the plan, until it is changed by hand
  plan.value = suggested;
  const say = (el, text) => { if (el.textContent !== text) el.textContent = text; }; // (a change is drawn anew in a headset)

  // ---- by hand
  const {buttons, controllers, connected, url} = viewer.remoteControl({port: PORT, machine: 'drone', keys: KEYS});
  $('.drone').prepend(controllers);
  element.append(buttons);

  // ---- the autopilot
  let refused = null; // why the plan was not taken
  const call = async (method, path, body) => {
    const res = await fetch(url(`api/${path}`),
      {method, ...(body && {headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)})});
    const answer = await res.json();
    if (res.ok) return answer;
    const {detail} = answer;
    throw new Error(Array.isArray(detail) ? detail.map(d => `${d.loc.slice(1).join('.')}: ${d.msg}`).join('; ') : detail);
  };
  let mode = 1; // of the sticks (MODES of the server)
  let planned = 1; // for how many drones the plan was suggested
  let there = []; // the numbers of the drones that answer
  let target = 1; // the one that is flown; null: all
  const look = async () => {
    const text = $('.text');
    $('.sticks').disabled = !connected();
    if (!connected()) {
      say(text, 'No drone control server (docker compose -f samples/drone/docker-compose.yaml up)');
      return;
    }
    try {
      const [drones, {state, drones: flights}, sticks, {drone}] = await Promise.all(
        ['drones', 'autopilot', 'sticks', 'target'].map(what => call('GET', what)));
      mode = sticks.mode;
      there = drones.map(d => d.drone);
      target = drone;
      $('.which').hidden = there.length < 2 && target === 1;
      say($('.which'), `Drone: ${target ?? 'all'}`);
      say($('.sticks'), `Sticks: mode ${mode}`);
      if (there.length !== planned && plan.value === suggested) {
        planned = there.length;
        suggested = written(planned > 1 ? cross(drones) : SQUARE);
        plan.value = suggested;
      }
      // What several do alike is said once
      const name = n => (there.length > 1 ? `Drone ${n}` : 'Drone');
      const together = said => {
        const by = Map.groupBy(said, ([, what]) => what);
        return [...by].map(([what, who]) => `${who.length > 1 && by.size === 1 ? 'All' : who.map(([n]) => name(n)).join(', ')}: ${what}`).join('; ');
      };
      const doing = together(drones.map(d => [d.drone, d.state.replace('_', ' ')]));
      const flown = Object.entries(flights).filter(([, f]) => f.state === state);
      const does = state === 'idle' ? state : together(flown.map(([n, {reason, step, steps}]) => [n, state === 'running'
        ? `step ${step + 1} of ${steps.length} (${steps[step].do})` : `${state}${reason ? ` (${reason})` : ''}`]));
      say(text, `${doing || 'Drone: no answer'}. Autopilot: ${refused ?? (does || 'idle')}`);
    } catch {
      // the connection above says it
    }
  };
  $('.sticks').onclick = () => call('POST', 'sticks', {mode: 3 - mode}).then(look, () => {});
  // The next one, and after the last all of them
  $('.which').onclick = () => {
    const next = target === null ? there[0] ?? 1 : there.find(n => n > target) ?? null;
    call('POST', 'target', {drone: next}).then(look, () => {});
  };
  $('.fly').onclick = async () => {
    refused = null;
    try {
      const wanted = JSON.parse(plan.value);
      await call('POST', 'autopilot', Array.isArray(wanted) ? {steps: wanted} : wanted);
    } catch (e) {
      refused = e.message;
    }
    look();
  };
  $('.stop').onclick = () => {
    refused = null;
    call('DELETE', 'autopilot').then(look, () => {});
  };

  look();
  const timer = setInterval(look, 500);
  return () => clearInterval(timer);
}
