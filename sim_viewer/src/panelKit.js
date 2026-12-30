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

// What the viewer gives a project's own panel (machine/panel.js, docs/panel.md) to build itself from.
import {remoteControl} from './remoteControl.js';

const KEYS = {ArrowLeft: '←', ArrowRight: '→', ArrowUp: '↑', ArrowDown: '↓', Space: 'Space'};
const keyName = code => KEYS[code] || code.replace(/^(Key|Digit)/, '');
const typing = el => el instanceof HTMLElement && (el.isContentEditable || /^(INPUT|SELECT|TEXTAREA)$/.test(el.tagName));

const make = (tag, className, ...children) => {
  const el = document.createElement(tag);
  el.className = className;
  el.append(...children);
  return el;
};

/**
 * Push buttons, on while held down with the mouse, a finger or their key. `specs`: [{name, label, key}], `key` (optional)
 * a KeyboardEvent.code; `onChange(name, on)`. Returns {element, held, enable, show, stop}: `held`, the names that are
 * held here; `enable(on)`: off, nothing can be held; `show(names)`: those that look pressed besides; `stop()`, at the end.
 */
export function holdButtons(specs, onChange) {
  const by = new Map(); // name -> what holds it here: pointers' ids and "key"
  const elements = new Map();
  let enabled = true;
  let shown = [];
  const draw = () => elements.forEach((el, name) => {
    const pressed = String(by.has(name) || shown.includes(name));
    if (el.getAttribute('aria-pressed') !== pressed) el.setAttribute('aria-pressed', pressed);
    el.disabled = !enabled;
  });
  const press = (name, holder) => {
    if (!enabled) return;
    const first = !by.has(name);
    if (first) by.set(name, new Set());
    by.get(name).add(holder);
    draw();
    if (first) onChange(name, true);
  };
  const release = (name, holder) => {
    if (!by.get(name)?.delete(holder) || by.get(name).size) return;
    by.delete(name);
    draw();
    onChange(name, false);
  };
  const letGo = () => [...by].forEach(([name, holders]) => [...holders].forEach(h => release(name, h)));

  for (const {name, label, key} of specs) {
    const el = make('button', '', label);
    if (key) el.append(make('span', 'dim', ` ${keyName(key)}`));
    el.title = 'On only while pressed';
    el.onpointerdown = e => {
      if (e.button !== 0) return;
      if (e.isTrusted) el.setPointerCapture(e.pointerId); // (not a headset's: handPanels.js)
      press(name, e.pointerId);
    };
    el.onpointerup = el.onlostpointercapture = e => release(name, e.pointerId);
    el.oncontextmenu = e => e.preventDefault();
    elements.set(name, el);
  }
  const down = e => {
    const spec = specs.find(s => s.key === e.code);
    if (!spec || e.ctrlKey || e.altKey || e.metaKey || typing(e.target)) return;
    e.preventDefault(); // (the arrows would scroll the panel)
    if (!e.repeat) press(spec.name, 'key');
  };
  const up = e => {
    const spec = specs.find(s => s.key === e.code);
    if (spec) release(spec.name, 'key');
  };
  window.addEventListener('keydown', down);
  window.addEventListener('keyup', up);
  window.addEventListener('blur', letGo); // nothing tells the page of a key let go while another window has the focus
  draw();
  return {
    element: make('div', 'buttons', ...elements.values()),
    held: {has: name => by.has(name), [Symbol.iterator]: () => by.keys()},
    enable: on => {
      if (on === enabled) return;
      if (!on) letGo();
      enabled = on;
      draw();
    },
    show: names => {
      shown = names;
      draw();
    },
    stop: () => {
      letGo();
      window.removeEventListener('keydown', down);
      window.removeEventListener('keyup', up);
      window.removeEventListener('blur', letGo);
    },
  };
}

/**
 * The `viewer` that a panel gets, and `dispose()`, which ends what the panel made with it. `send(message)`: to the backend's
 * WebSocket; `onState(listener)` calls it with the state messages (null: no connection) and returns what ends that;
 * `takeControllers(handler)`: see docs/panel.md.
 */
export function panelKit({send, onState, takeControllers}) {
  const ends = [];
  const kit = {
    onState: listener => {
      const end = onState(listener);
      ends.push(end);
      return end;
    },
    holdButtons: (specs, onChange) => {
      const buttons = holdButtons(specs, onChange);
      ends.push(buttons.stop);
      return buttons;
    },
    /** Buttons for switches of io_model.yaml, by their names. The page only tells the backend which one is held. */
    switches: specs => {
      const buttons = kit.holdButtons(specs, (name, on) => send({type: 'switch', name, on}));
      kit.onState(state => {
        buttons.enable(Boolean(state));
        buttons.show(specs.map(s => s.name).filter(name => state?.switches?.[name])); // another page may hold them
      });
      return buttons.element;
    },
    /** Lamps of io_model.yaml: [{name, label}] */
    lamps: specs => {
      const lamps = specs.map(({name, label}) => {
        const el = make('div', 'lamp', make('span', 'bulb'), label);
        el.setAttribute('role', 'img');
        return {name, label, el};
      });
      kit.onState(state => lamps.forEach(({name, label, el}) => {
        const on = Boolean(state?.lamps?.[name]);
        el.classList.toggle('on', on);
        el.setAttribute('aria-label', `${label}: ${on ? 'on' : 'off'}`);
      }));
      return make('div', 'lamps', ...lamps.map(l => l.el));
    },
    takeControllers,
    /** The project's control server (remoteControl.js): {port, machine, keys: [{label, key}]} */
    remoteControl: options => {
      const remote = remoteControl(options, kit);
      ends.push(remote.stop);
      return remote;
    },
  };
  return {
    viewer: kit,
    dispose: () => {
      takeControllers(null);
      ends.forEach(end => end());
    },
  };
}
