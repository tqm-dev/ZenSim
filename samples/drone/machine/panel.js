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
// and the autopilot. It talks to the drone's control server (../control/server.py), not to the simulation. Which key,
// stick and button does what is all here.
const PORT = 3001; // CONTROL_PORT of ../docker-compose.yaml
const REPEAT = 100; // ms: the server takes a silent page as gone
const STICK_PERIOD = 0.03; // s: between two messages while the controllers fly
const DEAD = 0.15; // a stick this near its middle is at rest
const EXPO = 0.4; // 0 (proportional) to 1 (cubic): how much finer the sticks are near their middle

// The server's axes (-1 to 1) and buttons
const BUTTONS = [
  {name: 'takeoff', label: 'Take off', key: 'KeyT', button: 'takeoff'},
  {name: 'land', label: 'Land', key: 'KeyL', button: 'land'},
  {name: 'forward', label: 'Forward', key: 'KeyW', axes: {forward: 1}},
  {name: 'back', label: 'Back', key: 'KeyS', axes: {forward: -1}},
  {name: 'left', label: 'Left', key: 'KeyA', axes: {left: 1}},
  {name: 'right', label: 'Right', key: 'KeyD', axes: {left: -1}},
  {name: 'turn_left', label: 'Turn left', key: 'KeyQ', axes: {turn_left: 1}},
  {name: 'turn_right', label: 'Turn right', key: 'KeyE', axes: {turn_left: -1}},
  {name: 'up', label: 'Up', key: 'KeyR', axes: {up: 1}},
  {name: 'down', label: 'Down', key: 'KeyF', axes: {up: -1}},
];
// The controllers, as a radio's sticks in mode 2. A stick is [x to the right, y toward the person]
const [A, B] = [4, 5]; // of the right one (WebXR's xr-standard gamepad)
const curve = v => {
  const live = Math.sign(v) * Math.min(Math.max(Math.abs(v) - DEAD, 0) / (1 - DEAD), 1);
  return (1 - EXPO) * live + EXPO * live ** 3;
};
const flown = ({left, right}) => ({
  axes: {
    up: -curve(left?.stick[1] ?? 0), turn_left: -curve(left?.stick[0] ?? 0),
    forward: -curve(right?.stick[1] ?? 0), left: -curve(right?.stick[0] ?? 0),
  },
  buttons: [...(right?.buttons[A] ? ['takeoff'] : []), ...(right?.buttons[B] ? ['land'] : [])],
});
const REST = flown({});

// Steps for the autopilot (../control/autopilot.py)
const SQUARE = [
  {do: 'takeoff'},
  ...Array(4).fill([{do: 'move', forward: 1}, {do: 'turn', left: 90}]).flat(),
  {do: 'land'},
];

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
${BUTTONS.map(({name}, i) => `    html:not(.in-headset) .project .buttons button:nth-child(${i + 1}) { grid-area: ${name}; }`).join('\n')}
  }
</style>
<div class="drone">
  <button class="headset-only controllers"></button>
  <button class="fly">Fly the plan</button>
  <button class="stop">Stop</button>
  <span class="text" role="status"></span>
  <details class="page-only"><summary>Plan</summary><textarea spellcheck="false" aria-label="Plan of the autopilot"></textarea></details>
</div>`;

export default function mount(element, viewer) {
  element.innerHTML = HTML;
  const $ = selector => element.querySelector(selector);
  const plan = $('textarea');
  plan.value = `[${SQUARE.map(step => JSON.stringify(step)).join(',\n ')}]`;
  const say = (el, text) => { if (el.textContent !== text) el.textContent = text; }; // (a change is drawn anew in a headset)

  // ---- by hand
  let ws = null;
  let closed = false;
  let retry = null;
  let sticks = REST;
  let mine = false; // the controllers fly the drone
  const connected = () => ws?.readyState === WebSocket.OPEN;
  const send = () => {
    if (!connected()) return;
    const axes = {...sticks.axes};
    const pressed = new Set(sticks.buttons);
    for (const {name, button, axes: pushed = {}} of BUTTONS) {
      if (!buttons.held.has(name)) continue;
      if (button) pressed.add(button);
      for (const [axis, v] of Object.entries(pushed)) axes[axis] += v;
    }
    ws.send(JSON.stringify({axes, buttons: [...pressed]}));
  };
  const buttons = viewer.holdButtons(BUTTONS, send);
  element.append(buttons.element);

  const show = () => {
    buttons.enable(connected());
    const el = $('.controllers');
    say(el, `Controllers: ${mine ? 'drone' : 'you'}`);
    el.setAttribute('aria-pressed', mine);
    el.disabled = !connected() && !mine;
  };
  let since = 0;
  const handler = {
    takes: {right: [A, B]},
    update: (hands, delta) => {
      sticks = flown(hands);
      since += delta;
      if (since < STICK_PERIOD) return;
      since = 0;
      send();
    },
    end: () => {
      mine = false;
      sticks = REST;
      send();
      show();
    },
  };
  $('.controllers').onclick = () => {
    if (mine) {
      viewer.takeControllers(null);
      return;
    }
    mine = true;
    viewer.takeControllers(handler);
    show();
  };

  const connect = () => {
    ws = new WebSocket(`ws://${location.hostname}:${PORT}/ws`);
    ws.onopen = show;
    ws.onclose = e => {
      if (e.reason) console.error(`The drone's control server: ${e.reason}`);
      show();
      if (!closed) retry = setTimeout(connect, 1000);
    };
  };

  // ---- the autopilot
  let refused = null; // why the plan was not taken
  const call = async (method, path, body) => {
    const res = await fetch(`http://${location.hostname}:${PORT}/api/${path}`,
      {method, ...(body && {headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)})});
    const answer = await res.json();
    if (res.ok) return answer;
    const {detail} = answer;
    throw new Error(Array.isArray(detail) ? detail.map(d => `${d.loc.slice(1).join('.')}: ${d.msg}`).join('; ') : detail);
  };
  const look = async () => {
    const text = $('.text');
    if (!connected()) {
      say(text, 'No drone control server (docker compose -f samples/drone/docker-compose.yaml up)');
      return;
    }
    try {
      const [drone, {state, reason, step, steps}] = await Promise.all([call('GET', 'drone'), call('GET', 'autopilot')]);
      const does = state === 'running' ? `step ${step + 1} of ${steps.length} (${steps[step].do})` : `${state}${reason ? ` (${reason})` : ''}`;
      say(text, `Drone: ${drone ? drone.state.replace('_', ' ') : 'no answer'}. Autopilot: ${refused ?? does}`);
    } catch {
      // the connection above says it
    }
  };
  $('.fly').onclick = async () => {
    refused = null;
    try {
      await call('POST', 'autopilot', {steps: JSON.parse(plan.value)});
    } catch (e) {
      refused = e.message;
    }
    look();
  };
  $('.stop').onclick = () => {
    refused = null;
    call('DELETE', 'autopilot').then(look, () => {});
  };

  connect();
  show();
  look();
  const timers = [setInterval(send, REPEAT), setInterval(look, 500)];
  return () => {
    closed = true;
    timers.forEach(clearInterval);
    clearTimeout(retry);
    ws.close(); // the server lets go of what was held
  };
}
