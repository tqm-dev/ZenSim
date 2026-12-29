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

// A value between two buttons that step it, ‹ and ›: on the page and in a headset alike, where a list cannot
// be opened and a number cannot be typed (handPanels.js).
import {useEffect, useRef} from 'react';

const REPEAT = [450, 80]; // ms: a button held down steps again after the first, then after each second
const SETTLE = 500;       // ms: how long a value may take to come back through `value` (from the backend)

/** `next(value, by)`: the value after (`by` 1) or before (-1) `value`, or undefined at the end. `children`: how
    the value is shown. */
export default function Stepper({value, next, onChange, label, title, children}) {
  const props = useRef();
  props.current = {value, next, onChange};
  const timer = useRef(null);
  const pressed = useRef(false); // the click that ends a press has been answered already
  const sent = useRef({at: -Infinity});

  const step = by => {
    const {value: shown, next: after, onChange: change} = props.current;
    const now = performance.now();
    const from = now - sent.current.at < SETTLE && sent.current.from === shown ? sent.current.to : shown;
    const to = after(from, by);
    if (to === undefined) return false;
    sent.current = {at: now, from: shown, to};
    change(to);
    return true;
  };
  const stop = () => clearTimeout(timer.current);
  const hold = by => {
    stop();
    const again = wait => {
      if (step(by)) timer.current = setTimeout(again, wait, REPEAT[1]);
    };
    again(REPEAT[0]);
  };
  useEffect(() => stop, []);

  const button = (by, text, name) => (
    <button type="button" aria-label={`${label}: ${name}`} aria-disabled={next(value, by) === undefined}
      onPointerDown={e => {
        if (e.button !== 0) return;
        pressed.current = true;
        hold(by);
      }}
      onPointerUp={stop}
      onPointerLeave={() => { stop(); pressed.current = false; }}
      onPointerCancel={() => { stop(); pressed.current = false; }}
      onContextMenu={e => e.preventDefault()}
      onClick={() => {
        if (!pressed.current) step(by); // from the keyboard
        pressed.current = false;
      }}>{text}</button>
  );
  return (
    <span className="stepper" role="group" aria-label={label} title={title}>
      {button(-1, '‹', 'previous')}
      {children}
      {button(1, '›', 'next')}
    </span>
  );
}
