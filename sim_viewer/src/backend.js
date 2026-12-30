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

// The backend, seen from the page: the scene (GET /api/scene) and the WebSocket (/api/ws).
// Paths are on this page's origin: the Node server (or the Vite dev server) passes them on.
import {useCallback, useEffect, useRef, useState} from 'react';

/** The scene, read once: {objects, joints}. Asked again every second until the backend answers
 *  (it takes no request while it starts, a minute or two when it works out the collision meshes). */
export function useScene() {
  const [scene, setScene] = useState(null);
  const [error, setError] = useState(null);
  useEffect(() => {
    let alive = true;
    let retry = null;
    const load = () => {
      fetch('/api/scene')
        .then(res => {
          if (!res.ok) throw new Error(`/api/scene: HTTP ${res.status}`);
          return res.json();
        })
        .then(s => {
          if (!alive) return;
          setError(null);
          setScene(s);
        })
        .catch(e => {
          if (!alive) return;
          setError(e.message);
          retry = setTimeout(load, 1000);
        });
    };
    load();
    return () => {
      alive = false;
      clearTimeout(retry);
    };
  }, []);
  return {scene, error};
}

/**
 * The stream. On connecting the backend sends the ground objects' model coordinates
 * once; `ground` (a ref) keeps them, with a version that changes when they arrive.
 * `latest` (a ref) always holds the last state message (the moving objects), for the
 * 3D view to read every frame without re-rendering React; `panelState` is a copy at
 * `panelHz` for the panel. `powerSaving`: the setting that saves power on the backend's
 * computer, or null (host_power.py). The socket reconnects by itself.
 */
export function useStream(panelHz = 10) {
  const latest = useRef(null);
  const ground = useRef({bodies: {}, version: 0});
  const socket = useRef(null);
  const [connected, setConnected] = useState(false);
  const [panelState, setPanelState] = useState(null);
  const [error, setError] = useState(null);
  const [powerSaving, setPowerSaving] = useState(null);

  useEffect(() => {
    let closed = false;
    let retry = null;
    let lastPanel = 0;
    const connect = () => {
      const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/api/ws`);
      socket.current = ws;
      ws.onopen = () => setConnected(true);
      ws.onmessage = e => {
        const msg = JSON.parse(e.data);
        if (msg.type === 'state') {
          latest.current = msg;
          const now = performance.now();
          if (now - lastPanel >= 1000 / panelHz) {
            lastPanel = now;
            setPanelState(msg);
          }
        } else if (msg.type === 'static') {
          ground.current = {bodies: msg.bodies, version: ground.current.version + 1};
        } else if (msg.type === 'host') {
          setPowerSaving(msg.power_saving);
        } else if (msg.type === 'error') {
          setError(`Backend: ${msg.error}`);
        }
      };
      ws.onclose = () => {
        setConnected(false);
        if (!closed) retry = setTimeout(connect, 1000);
      };
    };
    connect();
    return () => {
      closed = true;
      clearTimeout(retry);
      socket.current?.close();
    };
  }, [panelHz]);

  const send = useCallback(msg => {
    const ws = socket.current;
    if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(msg));
    else setError('Not connected to the Backend');
  }, []);

  return {latest, ground, connected, panelState, powerSaving, send, error, clearError: () => setError(null)};
}

/** A request to the backend for JSON; its error message when it refuses. */
export async function ask(path, options) {
  const res = await fetch(path, options);
  if (!res.ok) {
    const text = await res.text();
    let detail = text;
    try { detail = JSON.parse(text).detail; } catch { /* not JSON */ }
    throw new Error(`${path}: HTTP ${res.status} ${typeof detail === 'string' ? detail : JSON.stringify(detail)}`);
  }
  return res.json();
}
