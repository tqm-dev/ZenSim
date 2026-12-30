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

// The page does not read the URDF. The backend sends the scene (GET /api/scene): the
// objects, their meshes and colours. Over a WebSocket (/api/ws) it sends the model
// coordinates (scale / rotation / translation): those of the ground objects once on
// connecting, which the page keeps, and those of the moving objects every frame. The
// sliders send position targets on the same WebSocket.
import {useCallback, useEffect, useMemo, useRef, useState} from 'react';
import * as THREE from 'three';
import Viewer from './Viewer.jsx';
import Panel from './Panel.jsx';
import PowerNotice from './PowerNotice.jsx';
import ProjectPanel, {useControllers} from './ProjectPanel.jsx';
import {useScene, useStream} from './backend.js';

export default function App() {
  const {scene, error: sceneError} = useScene();
  const {latest, ground, connected, panelState, powerSaving, send, error: streamError, clearError} = useStream();
  const [show, setShow] = useState({visual: true, collision: false, frames: false});
  // while the recording is replayed (Replay.jsx), the view shows `frame` instead of the live state
  const frame = useRef(null);
  const [replayJoints, setReplayJoints] = useState(null);
  const replay = useMemo(() => ({frame, setJoints: setReplayJoints}), []);
  const replaying = replayJoints !== null;
  const [pick, setPick] = useState(null);
  const [marks, setMarks] = useState(null); // of the trace (Trace.jsx), drawn in the view
  const [fitKey, setFitKey] = useState(0);
  const fitAll = useCallback(() => setFitKey(k => k + 1), []);
  const [status, setStatus] = useState('Loading…');
  const [viewError, setViewError] = useState(null);
  // On a phone the panel would cover most of the view: it starts closed there
  const [panelOpen, setPanelOpen] = useState(() => window.innerWidth >= 700 && window.innerHeight >= 500);

  // The meshes load one by one (STLLoader uses the default loading manager): the status
  // counts them, and the view frames the whole model once the first batch has come.
  const sceneRef = useRef(scene);
  sceneRef.current = scene;
  useEffect(() => {
    const m = THREE.DefaultLoadingManager;
    let first = true;
    m.onStart = m.onProgress = (url, loaded, total) => setStatus(`Loading meshes ${loaded} / ${total}`);
    m.onLoad = () => {
      const s = sceneRef.current;
      setStatus(s ? `Objects: ${s.objects.length} (${s.objects.filter(o => o.dynamic).length} movable)` : '');
      if (first) fitAll();
      first = false;
    };
    m.onError = url => setViewError(`Cannot load the mesh: ${url}`);
    return () => {
      m.onStart = m.onProgress = m.onLoad = m.onError = undefined;
    };
  }, [fitAll]);
  useEffect(() => {
    if (!status.startsWith('Objects')) return undefined;
    const t = setTimeout(() => setStatus(''), 4000);
    return () => clearTimeout(t);
  }, [status]);

  const controllers = useControllers();
  const [presenting, setPresenting] = useState(false); // in a headset, where the panel is always open (handPanels.js)

  const error = sceneError
    ? `Error: ${sceneError}\nWaiting for the Backend (reconnects automatically). It can take 1 to 2 minutes to get ready.\nIf this continues, check docker compose logs sim-backend`
    : viewError || streamError;
  const closeError = () => (viewError ? setViewError(null) : clearError());

  return (
    <>
      <Viewer scene={scene} latest={replaying ? frame : latest} ground={ground} show={show} onPick={setPick} onError={setViewError} fitKey={fitKey} onHome={fitAll} marks={marks} onPresenting={setPresenting} controllers={controllers} />
      {pick && (
        <div className="pick">
          {pick.link}  (joint: {pick.joint || '-'})  point [{pick.point.map(v => (v * 1000).toFixed(1)).join(', ')}] mm
        </div>
      )}
      {error
        ? <div className="status err" onClick={closeError} title="Click to close">{error}</div>
        : status && <div className="status">{status}</div>}
      {scene?.panel && <ProjectPanel src={scene.panel} state={connected ? panelState : null} send={send} controllers={controllers} onError={setViewError} />}
      {scene && !panelOpen && !presenting && <button className="panel-open" onClick={() => setPanelOpen(true)} title="Open the panel">☰</button>}
      {scene && (panelOpen || presenting) && (
        <Panel onClose={() => setPanelOpen(false)}
          name={scene.name} joints={scene.joints} items={scene.items} dynamicParts={scene.dynamic_parts} physicsHz={scene.physics_hz} maxSubsteps={scene.max_substeps} state={replaying && panelState ? {...panelState, joints: replayJoints} : panelState} connected={connected} send={send}
          show={show} setShow={setShow} onFit={fitAll} onError={setViewError} setMarks={setMarks}
          replay={replay}
        />
      )}
      {connected && powerSaving && <PowerNotice setting={powerSaving} />}
    </>
  );
}
