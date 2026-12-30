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

// The project's own panel, over the view: the module that the machine's folder has (panel.js, the scene's `panel`), which
// builds itself in this element with what panelKit.js gives it (docs/panel.md).
import {useEffect, useRef, useState} from 'react';
import {panelKit} from './panelKit.js';

/** Who has a headset's controllers: `current`, the panel's handler, or null for the viewer (Xr.jsx). */
export function useControllers() {
  const [controllers] = useState(() => ({
    current: null,
    take(handler) {
      const before = this.current;
      this.current = handler;
      if (before && before !== handler) before.end?.();
    },
  }));
  return controllers;
}

/** `state`: the state message, or null without a connection. */
export default function ProjectPanel({src, state, send, controllers, onError}) {
  const element = useRef(null);
  const listeners = useRef(new Set());
  const last = useRef(state);

  useEffect(() => {
    last.current = state;
    listeners.current.forEach(listener => listener(state));
  }, [state]);

  useEffect(() => {
    const el = element.current;
    const {viewer, dispose} = panelKit({
      send,
      onState: listener => {
        listeners.current.add(listener);
        listener(last.current);
        return () => listeners.current.delete(listener);
      },
      takeControllers: handler => controllers.take(handler),
    });
    let alive = true;
    let unmount = null;
    import(/* @vite-ignore */ src)
      .then(module => { if (alive) unmount = module.default(el, viewer); })
      .catch(e => { if (alive) onError(`Cannot show the project's panel: ${e.message || e}`); });
    return () => {
      alive = false;
      unmount?.();
      dispose();
      el.replaceChildren();
    };
  }, [src, send, controllers, onError]);

  return <div className="project" ref={element} />;
}
