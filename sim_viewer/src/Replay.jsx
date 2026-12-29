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

// Replays the recording of the items' motion (GET /api/trace/replay) in the 3D view, in place of
// the live state: the items and the moving parts, at 0.1 to 2 times the speed. The recording
// comes in pieces of CHUNK seconds, the next one ahead of time; between its frames the poses
// are interpolated, so slow motion is smooth.
import {useCallback, useEffect, useRef, useState} from 'react';
import {addEffect} from '@react-three/fiber';
import {Quaternion} from 'three';
import {ask} from './backend.js';

const CHUNK = 2;   // s
const FPS = 50;
const KEEP = 6;    // pieces kept
const ONE = [1, 1, 1];
const qa = new Quaternion();
const qb = new Quaternion();

/** The pose between two [x, y, z, qx, qy, qz, qw], as {s, r, t}. */
function between(a, b, f) {
  qa.fromArray(a, 3).slerp(qb.fromArray(b, 3), f);
  return {s: ONE, r: qa.toArray(), t: [0, 1, 2].map(i => a[i] + (b[i] - a[i]) * f)};
}

/** The state at `t` from its piece, like the live state message. */
function stateAt(piece, t, follow, items) {
  const x = Math.min(Math.max((t - piece.t0) * piece.fps, 0), piece.frames - 1);
  const i = Math.floor(x);
  const k = Math.min(i + 1, piece.frames - 1);
  const f = x - i;
  const state = {bodies: {}, items: {}, joints: {}, follow: null};
  for (const [id, poses] of Object.entries(piece.bodies)) state.bodies[id] = between(poses[i], poses[k], f);
  for (const [name, v] of Object.entries(piece.joints)) state.joints[name] = v[i] + (v[k] - v[i]) * f;
  for (const it of piece.items) {
    const a = it.poses[i - it.from];
    if (!a) continue; // not there yet, or gone
    const pose = between(a, it.poses[k - it.from] || a, f);
    (state.items[it.kind] ||= []).push(pose);
    if (it.item === follow && items[it.kind]?.size) state.follow = {...pose, size: items[it.kind].size};
  }
  return state;
}

export default function Replay({seconds, items, jump, replay, onError}) {
  const {frame, setJoints} = replay;
  const [on, setOn] = useState(false);
  const [playing, setPlaying] = useState(false);
  const [speed, setSpeed] = useState(1);
  const [shown, setShown] = useState(0);      // the time on the slider
  const [waiting, setWaiting] = useState(false);
  const [follow, setFollow] = useState(null);
  const time = useRef(0);
  const pieces = useRef(new Map());           // number -> the piece, or null while it is asked for
  const settings = useRef({});
  settings.current = {playing, speed, follow, items, seconds};

  const need = useCallback(n => {
    const have = pieces.current;
    if (n < 0 || n * CHUNK > settings.current.seconds || have.has(n)) return;
    have.set(n, null);
    // one frame past the end: the first of the next piece, to interpolate to
    ask(`/api/trace/replay?t0=${n * CHUNK}&t1=${(n + 1) * CHUNK}&fps=${FPS}`)
      .then(piece => {
        have.set(n, piece);
        const here = Math.floor(time.current / CHUNK);
        for (const far of [...have.keys()].sort((a, b) => Math.abs(b - here) - Math.abs(a - here))) {
          if (have.size <= KEEP) break;
          have.delete(far);
        }
      })
      .catch(e => {
        have.delete(n);
        setOn(false);
        onError(`Replay: ${e.message}`);
      });
  }, [onError]);

  const go = useCallback(t => {
    time.current = Math.min(Math.max(t, 0), settings.current.seconds);
    setShown(time.current);
  }, []);

  useEffect(() => {
    if (!on) return undefined;
    let last = performance.now();
    let told = 0;
    // each frame of the view, in a headset too (the page's requestAnimationFrame may stand still there)
    const stop = addEffect(() => {
      const now = performance.now();
      const {playing: run, speed: rate, follow: item, items: kinds, seconds: end} = settings.current;
      const dt = Math.min((now - last) / 1000, 1);
      last = now;
      const n = Math.floor(time.current / CHUNK);
      need(n);
      need(n + 1);
      const piece = pieces.current.get(n);
      const ready = Boolean(piece?.frames);
      setWaiting(!ready);
      if (!ready) return; // time stands still until it has come
      frame.current = stateAt(piece, time.current, item, kinds);
      if (now - told > 100) {
        told = now;
        setShown(time.current);
        setJoints(frame.current.joints);
      }
      if (!run) return;
      time.current = Math.min(time.current + dt * rate, end);
      if (time.current >= end) setPlaying(false);
    });
    return () => {
      stop();
      frame.current = null;
      setJoints(null); // back to the live state
    };
  }, [on, need, frame, setJoints]);

  useEffect(() => {
    if (!jump) return;
    go(jump.t);
    setFollow(jump.item);
    setOn(true);
    setPlaying(true);
  }, [jump, go]);

  const play = () => {
    if (!on) setOn(true);
    else if (playing) return setPlaying(false);
    if (time.current >= seconds - 1e-3) go(0);
    return setPlaying(true);
  };

  return (
    <div className="replay">
      <div className="bar">
        <button onClick={play}>{on && playing ? 'Pause' : on ? 'Play' : 'Replay'}</button>
        {on && <button onClick={() => { setOn(false); setPlaying(false); }}>Back to live</button>}
        {on && follow !== null && <button onClick={() => setFollow(null)} title="Hide the light blue frame">Item {follow} ×</button>}
        {on && waiting && <span className="dim">Loading…</span>}
      </div>
      <label>
        <span>Time</span>
        <input type="range" min={0} max={seconds} step={0.01} value={shown} disabled={!on} onChange={e => go(Number(e.target.value))} />
        <output>{shown.toFixed(2)} s</output>
      </label>
      <label>
        <span>Speed</span>
        <input type="range" min={0.1} max={2} step={0.1} value={speed} onChange={e => setSpeed(Number(e.target.value))} />
        <output>{speed.toFixed(1)}x</output>
      </label>
    </div>
  );
}
