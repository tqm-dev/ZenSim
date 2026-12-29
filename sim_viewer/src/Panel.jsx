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

// The side panel: display switches, the items (workpieces), and where each moving joint is within its
// URDF range. The joints are moved by the Sim Frontend (Zephyr), not from here.
import {memo, useEffect, useMemo, useRef, useState} from 'react';
import Stepper from './Stepper.jsx';
import Trace from './Trace.jsx';

const isAngle = j => j.type !== 'prismatic';
const deg = q => q * 180 / Math.PI;
const fmt = (j, q) => (isAngle(j) ? `${deg(q).toFixed(1)}°` : `${(q * 1000).toFixed(2)} mm`);
const span = j => (isAngle(j)
  ? `${deg(j.lower).toFixed(deg(j.upper - j.lower) < 100 ? 2 : 1)} to ${deg(j.upper).toFixed(deg(j.upper - j.lower) < 100 ? 2 : 1)}°`
  : `${(j.lower * 1000).toFixed(2)} to ${(j.upper * 1000).toFixed(2)} mm`);

const FULL = 2 * Math.PI;
const STEPS = 400; // of a bar: finer than its pixels

/** What the gauge of `joint` shows at the value `q` (undefined: not known yet). It is rounded as it is shown, so
    that a value that looks the same draws nothing again. */
function reading(joint, q = 0, known) {
  const turning = joint.type === 'continuous';
  const turn = ((q % FULL) + FULL) % FULL;
  const f = turning
    ? turn / FULL
    : joint.upper > joint.lower ? Math.min(Math.max((q - joint.lower) / (joint.upper - joint.lower), 0), 1) : 0;
  const eps = (joint.upper - joint.lower) * 1e-4;
  return {
    at: Math.round(f * STEPS) / STEPS,
    end: turning || !known ? '' : q <= joint.lower + eps ? 'lo' : q >= joint.upper - eps ? 'hi' : '',
    text: !known ? '' : turning ? `${deg(turn).toFixed(1)}°` : fmt(joint, q),
    range: turning
      ? (known ? `Continuous, ${(q / FULL).toFixed(2)} turns in total` : 'Continuous')
      : `Range ${span(joint)}${known ? ` (${(f * 100).toFixed(0)}%)` : ''}`,
  };
}

/** Where a joint is: a bar over its URDF range (lower at the left, upper at the right) with
    a mark at the joint's value, the value, and the range (`reading`). A continuous joint has no range:
    the bar is one turn (0 to 360°) and the text adds the turns since the start. A joint at
    an end of its range shows the bar's end lit. The bar moves by transforms, which need no new layout. */
const JointGauge = memo(function JointGauge({joint, at, end, text, range}) {
  const turning = joint.type === 'continuous';
  return (
    <div className="row">
      <span className="name">
        {joint.name}
        {joint.mimic ? <span className="dim"> follows {joint.mimic.joint}</span> : null}
      </span>
      <div className={`gauge${end ? ` at-${end}` : ''}`} title={turning ? 'Position within one turn (0 to 360°)' : `Range of motion in the URDF: ${span(joint)}`}>
        {!turning && <div className="fill" style={{transform: `scaleX(${at})`}} />}
        <div className="mark" style={{transform: `translateX(${at * 100}cqw)`}} />
      </div>
      <output>{text}</output>
      <span className="range dim">{range}</span>
    </div>
  );
});

/** The joints of a unit. Closed, it has no rows to keep up to date. */
function JointGroup({name, joints, values, initial}) {
  const [open, setOpen] = useState(initial);
  return (
    <details open={open} onToggle={e => setOpen(e.currentTarget.open)}>
      <summary>{name} <span className="dim">({joints.length})</span></summary>
      {open && joints.map(j => <JointGauge key={j.name} joint={j} {...reading(j, values?.[j.name], values?.[j.name] !== undefined)} />)}
    </details>
  );
}

/** One kind of items (sim_model.yaml items): drop some (items.<kind>.drop), take them all
    away. The backend refuses more than `max` of the kind (its error shows in the status). */
const ItemControls = memo(function ItemControls({kind, item, count, send}) {
  const room = Math.max(0, item.max - count);
  const [want, setWant] = useState(Math.min(34, item.max));
  const n = Math.min(Math.max(1, Math.round(want) || 1), Math.max(1, room));
  return (
    <details open>
      <summary>
        {item.label} <span className="dim">({count} / {item.max})</span>
      </summary>
      {item.size ? (
        <div className="dim" title="Bounding box of the item's shape in the URDF (x × y × z in the item's frame) and its mass">
          {item.size.map(v => (v * 1000).toFixed(1)).join(' × ')} mm
          {item.mass ? `, ${(item.mass * 1000).toFixed(2)} g` : null}
        </div>
      ) : null}
      <div className="bar">
        <Stepper value={want} onChange={setWant} label={`Number of ${item.label} to drop`}
          next={(v, by) => {
            const to = Math.min(Math.max(Math.round(v) + by, 1), item.max);
            return to === v ? undefined : to;
          }}>
          <input className="num" type="number" min={1} max={item.max} value={want}
            onChange={e => setWant(Number(e.target.value))} aria-label={`Number of ${item.label} to drop`} />
        </Stepper>
        <button disabled={room === 0} onClick={() => send({type: 'items', kind, drop: n})}>Drop {n}</button>
        <button disabled={room === 0} onClick={() => send({type: 'items', kind, drop: room})}>Remaining {room}</button>
        <button disabled={count === 0} onClick={() => send({type: 'items', kind, clear: true})}>Clear</button>
      </div>
    </details>
  );
});

const SUBSTEPS = [1, 2, 3, 4, 6, 8, 12, 16];
const MS_EVERY = 1000; // ms: between updates of the compute time, which never stands still

/** The latest `value`, but a new one at most every `ms`. */
function useEvery(value, ms) {
  const latest = useRef(value);
  latest.current = value;
  const [shown, setShown] = useState(value);
  useEffect(() => {
    const timer = setInterval(() => setShown(latest.current), ms);
    return () => clearInterval(timer);
  }, [ms]);
  return shown;
}

/** How finely the backend computes the physics: each physics step (`hz` a second) is split
    into `substeps` MuJoCo steps. All pages share the value; the backend starts with 1. A step that takes longer than 1 / hz falls behind real time. */
function PhysicsControls({hz, max, physics, send}) {
  const {substeps} = physics;
  const ms = useEvery(physics.ms_per_step, MS_EVERY);
  const budget = 1000 / hz;
  const options = [...new Set([...SUBSTEPS.filter(n => n <= max), substeps])].sort((a, b) => a - b);
  return (
    <details open>
      <summary>Physics</summary>
      <div className="bar">
        Substeps
        <Stepper value={substeps} next={(v, by) => options[options.indexOf(v) + by]} label="Substeps"
          onChange={n => send({type: 'physics', substeps: n})}
          title={`How many steps 1/${hz} s is divided into. More is finer but slower. Returns to 1 when the Backend restarts`}>
          <output className="num wide">{substeps} ({Math.round(hz * substeps)} Hz)</output>
        </Stepper>
      </div>
      <div className={ms > budget ? 'warn' : 'dim'} title={`Time taken to compute 1/${hz} s (recent average). Above ${budget.toFixed(2)} ms it is slower than real time`}>
        Compute time {ms.toFixed(2)} / {budget.toFixed(2)} ms{ms > budget ? ' (slower than real time)' : ''}
      </div>
    </details>
  );
}

const stamp = d => [d.getFullYear(), d.getMonth() + 1, d.getDate()].map(v => String(v).padStart(2, '0')).join('')
  + '-' + [d.getHours(), d.getMinutes(), d.getSeconds()].map(v => String(v).padStart(2, '0')).join('');

/** Save a snapshot of the physics model as MJCF (GET /api/mjcf, MuJoCo only): the backend
    writes it at the request, with a keyframe "now" of where everything is. */
function MjcfButton({name, onError}) {
  const [busy, setBusy] = useState(false);
  const save = async () => {
    setBusy(true);
    try {
      const res = await fetch('/api/mjcf');
      if (!res.ok) throw new Error(`/api/mjcf: HTTP ${res.status} ${await res.text()}`);
      const url = URL.createObjectURL(await res.blob());
      const a = document.createElement('a');
      a.href = url;
      a.download = `${name || 'model'}-${stamp(new Date())}.xml`;
      a.click();
      setTimeout(() => URL.revokeObjectURL(url), 1000);
    } catch (e) {
      onError(`Cannot save the MJCF: ${e.message}`);
    } finally {
      setBusy(false);
    }
  };
  return (
    <button className="page-only" disabled={busy} onClick={save}
      title="Save the current physics model (collision shapes, items, keyframe now) as MJCF. Open it with python -m mujoco.viewer --mjcf=<file>">
      {busy ? 'Saving…' : 'Save MJCF'}
    </button>
  );
}

/** What the view shows. */
const ShowSwitches = memo(function ShowSwitches({show, setShow}) {
  const toggle = key => e => setShow(s => ({...s, [key]: e.target.checked}));
  return (
    <div className="bar">
      <label className="chk"><input type="checkbox" checked={show.visual} onChange={toggle('visual')} />Visual</label>
      <label className="chk"><input type="checkbox" checked={show.collision} onChange={toggle('collision')} />Collision shapes</label>
      <label className="chk"><input type="checkbox" checked={show.frames} onChange={toggle('frames')} />Joint axes</label>
    </div>
  );
});

/** The joints by unit (the scene's `group`: sim_model.yaml model.expand), the machine's own
    ones (no group) first. */
function groupJoints(joints) {
  const groups = new Map();
  for (const j of joints) {
    const key = j.group || 'Common';
    if (!groups.has(key)) groups.set(key, []);
    groups.get(key).push(j);
  }
  return [...groups].sort(([a], [b]) => (a === 'Common' ? -1 : b === 'Common' ? 1 : a.localeCompare(b, 'en', {numeric: true})));
}

export default function Panel({onClose, name, joints, items, dynamicParts, physicsHz, maxSubsteps, state, connected, send, show, setShow, onFit, onError, setMarks, replay}) {
  const groups = useMemo(() => groupJoints(joints), [joints]);
  return (
    <aside className="panel">
      <button className="panel-close" onClick={onClose} title="Close the panel">×</button>
      <h1>ZenSim{name ? <span className="dim"> {name}</span> : null}</h1>
      <div className="src">
        <span className={connected ? 'conn on' : 'conn'} title="Connection to the Backend" />
        {connected ? 'Connected' : 'Disconnected'}
      </div>
      <div className="bar">
        <button onClick={onFit}>Fit view</button>
        <MjcfButton name={name} onError={onError} />
        {dynamicParts?.length > 0 && (
          <button disabled={!connected} onClick={() => send({type: 'bodies', reset: true})}
            title={`Put the freely moving parts (${dynamicParts.join(', ')}) back at their initial position and orientation, at rest`}>Reset to start</button>
        )}
      </div>
      <ShowSwitches show={show} setShow={setShow} />
      <div className="note page-only"><span className="dim">Middle drag: pan / Shift + middle drag or right drag: rotate / Wheel: zoom / Middle double-click: fit view<br />Touch: one finger to rotate / two fingers to zoom and pan</span></div>
      {Object.entries(items || {}).map(([kind, item]) => (
        <ItemControls key={kind} kind={kind} item={item} count={state?.items?.[kind]?.length ?? 0} send={send} />
      ))}
      {state?.physics ? <PhysicsControls hz={physicsHz} max={maxSubsteps} physics={state.physics} send={send} /> : null}
      {Object.keys(items || {}).length > 0 && <Trace items={items} setMarks={setMarks} replay={replay} onError={onError} />}
      {groups.map(([key, list], i) => (
        <JointGroup key={key} name={key} joints={list} values={state?.joints} initial={i < 2} />
      ))}
    </aside>
  );
}
