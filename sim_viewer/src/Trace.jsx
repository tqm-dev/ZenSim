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

// The trace of the items' motion (the backend's item_trace.py, MuJoCo only): record for a while,
// then see what turned the items, and replay it (Replay.jsx). Picking a cause or a turn marks it
// in the 3D view; a turn is replayed from just before it as well.
import {memo, useCallback, useEffect, useState} from 'react';
import Replay from './Replay.jsx';
import {ask} from './backend.js';

const mm = p => p.map(v => (v * 1000).toFixed(1)).join(', ');
const range = (b, k) => `${(b[0][k] * 1000).toFixed(1)} to ${(b[1][k] * 1000).toFixed(1)}`;
const SPECIAL = {'(item)': 'Other items', '(magnets)': 'Magnets'};
const partName = c => (SPECIAL[c.part] ?? `${c.part} shape ${c.shape}${c.piece ? `-${c.piece}` : ''}`);
const boundsText = c => (c.bounds
  ? `Extent of the shape (unit frame, mm)\nx ${range(c.bounds, 0)}\ny ${range(c.bounds, 1)}\nz ${range(c.bounds, 2)}`
  : 'No extent is shown for moving parts and items');
const sameCause = (c, k) => c && c.part === k.part && c.shape === k.shape && c.piece === k.piece;

export default memo(function Trace({items, setMarks, onError, replay}) {
  const [status, setStatus] = useState(null);
  const [report, setReport] = useState(null);
  const [picked, setPicked] = useState(null);
  const [jump, setJump] = useState(null); // {t, item}: replay this
  const recording = Boolean(status?.on);

  const guard = useCallback(f => async (...a) => {
    try {
      await f(...a);
    } catch (e) {
      onError(`Motion recording: ${e.message}`);
    }
  }, [onError]);
  const pick = (key, marks) => {
    setPicked(key);
    setMarks(marks);
  };
  const readReport = useCallback(async () => setReport(await ask('/api/trace/report')), []);

  // a recording made before the page was opened, or from elsewhere
  useEffect(() => {
    guard(async () => {
      const s = await ask('/api/trace');
      setStatus(s);
      if (s && !s.on) await readReport();
    })();
    return () => setMarks(null);
  }, [guard, readReport, setMarks]);

  useEffect(() => {
    if (!recording) return undefined;
    const timer = setInterval(guard(async () => {
      const s = await ask('/api/trace');
      setStatus(s);
      if (s && !s.on) await readReport();
    }), 1000);
    return () => clearInterval(timer);
  }, [recording, guard, readReport]);

  const start = guard(async () => {
    const s = await ask('/api/trace', {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: '{}',
    });
    setReport(null);
    pick(null, null);
    setJump(null);
    setStatus(s);
  });
  const stop = guard(async () => {
    setStatus(await ask('/api/trace/stop', {method: 'POST'}));
    await readReport();
  });

  const frames = Object.fromEntries((report?.units || []).map(u => [u.unit, u.frame]));
  const box = (cause, unit) => (cause?.bounds && frames[unit] ? [{lo: cause.bounds[0], hi: cause.bounds[1], frame: frames[unit]}] : []);
  const pickCause = (c, key) => {
    if (picked === key) return pick(null, null);
    const of = report.turns.filter(e => e.axis === c.axis && sameCause(e.causes[0], c));
    return pick(key, {
      points: of.map(e => e.causes[0].world).filter(Boolean),
      boxes: c.by_unit.flatMap(u => box(c, u.unit)),
    });
  };
  const pickTurn = guard(async (e, key) => {
    if (picked === key) {
      pick(null, null);
      return;
    }
    setJump({t: Math.max(0, e.t0 - 0.5), item: e.item});
    const path = await ask(`/api/trace/items/${e.item}`);
    pick(key, {path: path.p, points: e.causes[0]?.world ? [e.causes[0].world] : [e.world], boxes: box(e.causes[0], e.unit)});
  });

  return (
    <details open className="trace">
      <summary>Motion recording {recording && <span className="dim">({status.seconds.toFixed(1)}{status.of ? ` / ${status.of}` : ''} s, {(status.bytes / 1e6).toFixed(0)} MB)</span>}</summary>
      <div className="bar">
        {recording
          ? <button onClick={stop}>Stop recording</button>
          : <button onClick={start} title="Record until Stop recording is pressed. The previous recording is discarded">Start recording</button>}
        {report?.trace.settings.lift && <a className="page-only" href="/api/trace/lifts" title="Position and orientation of each lifted item from the start of its lift, with notes on how to read them">JSON for AI</a>}
      </div>
      {report && (
        <>
          {report.trace.full && <div className="warn">The recording was stopped because it became too large</div>}
          <div className="dim">
            Recorded {report.trace.seconds} s, {report.trace.items} items. Touched the watched parts {report.visits} times in total, with {report.turns_total} turns of {report.turn_deg}° or more
          </div>
          <table title="Of all touches, how many turned the item about each axis of the unit frame">
            <thead><tr><th>Unit</th><th>Touches</th><th>x axis</th><th>y axis</th><th>z axis</th></tr></thead>
            <tbody>{report.units.map(u => (
              <tr key={u.unit}><td>{u.unit ?? 'Common'}</td><td>{u.visits}</td><td>{u.turned.x}</td><td>{u.turned.y}</td><td>{u.turned.z}</td></tr>
            ))}</tbody>
          </table>
          <Replay key={report.trace.started} seconds={report.trace.seconds} items={items} jump={jump} replay={replay} onError={onError} />
          <div>What turned them <span className="dim">(click to show in 3D)</span></div>
          <div className="turns">
            <table>
              <thead><tr><th>Axis</th><th>Cause</th><th>Turns</th><th>Mean</th><th>Share</th><th>At mm</th></tr></thead>
              <tbody>{report.causes.map((c, i) => (
                <tr key={i} className={`pickable${picked === `c${i}` ? ' on' : ''}`} title={boundsText(c)} onClick={() => pickCause(c, `c${i}`)}>
                  <td>{c.axis}</td><td>{partName(c)}</td><td>{c.turns}</td><td>{c.angle.toFixed(0)}°</td>
                  <td>{(c.share * 100).toFixed(0)}%</td><td>{c.point ? mm(c.point) : ''}</td>
                </tr>
              ))}</tbody>
            </table>
          </div>
          <details>
            <summary>Turns <span className="dim">({report.turns.length}{report.turns_total > report.turns.length ? ` / ${report.turns_total}, largest angles` : ''})</span></summary>
            <div className="turns">
              <table>
                <thead><tr><th>s</th><th>Item</th><th>Unit</th><th>Angle</th><th>Cause</th></tr></thead>
                <tbody>{report.turns.map((e, i) => (
                  <tr key={i} className={`pickable${picked === `t${i}` ? ' on' : ''}`} onClick={() => pickTurn(e, `t${i}`)}
                    title={e.causes.slice(0, 4).map(c => `${partName(c)} ${(c.share * 100).toFixed(0)}% max ${c.force.toFixed(2)} N`).join('\n')}>
                    <td>{e.t0.toFixed(2)}</td><td>{items[e.kind]?.label ?? e.kind} {e.item}</td><td>{e.unit ?? 'Common'}</td>
                    <td>{e.axis} {e.angle.toFixed(0)}°</td><td>{e.causes[0] ? partName(e.causes[0]) : '(none)'}</td>
                  </tr>
                ))}</tbody>
              </table>
            </div>
          </details>
          <div className="bar page-only">
            <a href="/api/trace/samples.csv">Motion CSV</a>
            <a href="/api/trace/contacts.csv">Contacts CSV</a>
          </div>
        </>
      )}
    </details>
  );
});
