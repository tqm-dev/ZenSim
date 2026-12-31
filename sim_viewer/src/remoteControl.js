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

// The browser's side of a project's control server (such as samples/drone/control/): tells it which keys are held and
// what a headset's controllers do, as the browser's own interfaces have them. What they mean is the server's business.
const REPEAT = 100;         // ms: the server takes a silent page as gone
const STICK_PERIOD = 0.03;  // s: between two messages while it has the controllers
const RETRY = 1000;         // ms

/** Where the control server at `port` of the page's computer has `path`. A page over https gets it through its own
 *  origin (https.js): browsers do not let it use http. */
const controlUrl = (port, path) => (location.protocol === 'https:'
  ? `${location.origin}/control/${port}/${path}`
  : `http://${location.hostname}:${port}/${path}`);

/**
 * `keys`: [{label, key}], push buttons that stand for their keys (KeyboardEvent.code); `machine`: what the controllers move,
 * as the button that hands them over says it; `holdButtons`, `takeControllers`: panelKit.js.
 * Returns {buttons, controllers: elements, connected(), url(path): where the server has its own API, stop()}.
 */
export function remoteControl({port, machine, keys}, {holdButtons, takeControllers}) {
  let ws = null;
  let closed = false;
  let retry = null;
  let inputSources = [];
  let mine = false; // it has the controllers
  const connected = () => ws?.readyState === WebSocket.OPEN;
  const send = () => {
    if (connected()) ws.send(JSON.stringify({keys: [...buttons.held], inputSources}));
  };
  const buttons = holdButtons(keys.map(({label, key}) => ({name: key, label, key})), send);

  const controllers = document.createElement('button');
  controllers.className = 'headset-only';
  const show = () => {
    buttons.enable(connected());
    const text = `Controllers: ${mine ? machine : 'you'}`;
    if (controllers.textContent !== text) controllers.textContent = text; // (a change is drawn anew in a headset)
    controllers.setAttribute('aria-pressed', mine);
    controllers.disabled = !connected() && !mine;
  };

  let since = 0;
  const handler = {
    update: (sources, delta) => {
      inputSources = sources;
      since += delta;
      if (since < STICK_PERIOD) return;
      since = 0;
      send();
    },
    end: () => {
      mine = false;
      inputSources = [];
      send();
      show();
    },
  };
  controllers.onclick = () => {
    if (mine) {
      takeControllers(null);
      return;
    }
    mine = true;
    takeControllers(handler);
    show();
  };

  const connect = () => {
    ws = new WebSocket(controlUrl(port, 'ws').replace(/^http/, 'ws'));
    ws.onopen = show;
    ws.onclose = e => {
      if (e.reason) console.error(`The control server: ${e.reason}`);
      show();
      if (!closed) retry = setTimeout(connect, RETRY);
    };
  };
  connect();
  show();
  const timer = setInterval(send, REPEAT);
  return {
    buttons: buttons.element,
    controllers,
    connected,
    url: path => controlUrl(port, path),
    stop: () => {
      closed = true;
      clearInterval(timer);
      clearTimeout(retry);
      ws.close(); // the server lets go of what was held
    },
  };
}
