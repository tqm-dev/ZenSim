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

// The machine's switches (the scene's `switches`): push buttons, on while held down with the mouse, a
// finger or their key. The page only tells the backend which switch is held; what a switch is
// wired to is the backend's business.
import {useEffect, useRef} from 'react';

const KEYS = {ArrowLeft: '←', ArrowRight: '→', ArrowUp: '↑', ArrowDown: '↓', Space: 'Space'};
const keyName = code => KEYS[code] || code.replace(/^(Key|Digit)/, '');
const typing = el => el instanceof HTMLElement && (el.isContentEditable || /^(INPUT|SELECT|TEXTAREA)$/.test(el.tagName));

export default function Switches({switches, states, connected, send}) {
  const held = useRef(new Map()); // switch name -> what holds it here: a pointer's id or "key"

  const press = (name, by) => {
    if (held.current.has(name)) return;
    held.current.set(name, by);
    send({type: 'switch', name, on: true});
  };
  const release = (name, by) => {
    if (held.current.get(name) !== by) return;
    held.current.delete(name);
    send({type: 'switch', name, on: false});
  };

  useEffect(() => {
    const down = e => {
      const s = switches.find(x => x.key === e.code);
      if (!s || e.ctrlKey || e.altKey || e.metaKey || typing(e.target)) return;
      e.preventDefault(); // (the arrows would scroll the panel)
      if (!e.repeat) press(s.name, 'key');
    };
    const up = e => {
      const s = switches.find(x => x.key === e.code);
      if (s) release(s.name, 'key');
    };
    // Nothing tells the page of a key let go while another window has the focus
    const letGo = () => [...held.current].forEach(([name, by]) => release(name, by));
    window.addEventListener('keydown', down);
    window.addEventListener('keyup', up);
    window.addEventListener('blur', letGo);
    return () => {
      window.removeEventListener('keydown', down);
      window.removeEventListener('keyup', up);
      window.removeEventListener('blur', letGo);
      letGo();
    };
  }, [switches, send]);

  // The backend lets go what a lost connection held
  useEffect(() => {
    if (!connected) held.current.clear();
  }, [connected]);

  return (
    <div className="switches">
      {switches.map(s => (
        <button key={s.name} aria-pressed={!!states?.[s.name]} disabled={!connected}
          title="On only while pressed"
          onPointerDown={e => {
            if (e.button !== 0) return;
            if (e.nativeEvent.isTrusted) e.currentTarget.setPointerCapture(e.pointerId); // (not a headset's: handPanels.js)
            press(s.name, e.pointerId);
          }}
          onPointerUp={e => release(s.name, e.pointerId)}
          onLostPointerCapture={e => release(s.name, e.pointerId)}
          onContextMenu={e => e.preventDefault()}>
          {s.label}{s.key ? <span className="dim"> {keyName(s.key)}</span> : null}
        </button>
      ))}
    </div>
  );
}
