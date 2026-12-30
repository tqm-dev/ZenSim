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

// The view in a headset (WebXR, made for a Meta Quest): the model in front of the viewer, in its
// real size. The thumbsticks move the viewer, up and down too with the right grip button held (walk.js).
// A or X puts the model back in front.
// The project's panel may take the controllers over (docs/panel.md): then the sticks are its.
// The page's panels are at one hand, and the other one works them (handPanels.js).
import {useCallback, useEffect, useMemo, useRef, useState} from 'react';
import {useFrame, useThree} from '@react-three/fiber';
import * as THREE from 'three';
import {HandPanels} from './handPanels.js';
import {newRoom, walk} from './walk.js';

const AHEAD = 0.3;          // m: from the head to the nearest side of the model, as it is put in front
const BELOW = 0.25;         // m: its top below the eyes, but its bottom not below the floor
const WIDE = 1.5;           // m: a model at least this wide stands on the floor
const NEAR = 0.02;          // m: the nearest that is drawn, for a model held close to the eyes
const FAR = 200;
const TRIGGER = 0;
const GRIP = 1;             // buttons of a controller (WebXR's xr-standard gamepad)
const A_OR_X = 4;
const PANELS = {left: 7, right: 5}; // shows the panels at that hand: the menu button (left only), B
const HANDLE = 0x9aa5ad;

/** A controller as WebXR has it (XRInputSource, its Gamepad), in an object that JSON takes. `still`: its sticks at rest. */
const plain = ({handedness, profiles, gamepad: {mapping, axes, buttons}}, still) => ({
  handedness,
  profiles: [...profiles],
  gamepad: {
    mapping,
    axes: axes.map(v => (still ? 0 : v)),
    buttons: buttons.map(({pressed, touched, value}) => ({pressed, touched, value})),
  },
});

const UP = new THREE.Vector3(0, 1, 0);
const Z_UP_TO_Y_UP = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2);

/** The viewer's {position, heading} (walk.js) from their pose; null: not known. */
function headOf(viewer) {
  if (!viewer) return null;
  const {position: p, orientation: o} = viewer.transform;
  const ahead = new THREE.Vector3(0, 0, -1).applyQuaternion(new THREE.Quaternion(o.x, o.y, o.z, o.w));
  return {position: new THREE.Vector3(p.x, p.y, p.z), heading: Math.atan2(-ahead.x, -ahead.z)};
}

/** The reference space whose coordinates are the world's, when the real room `floor` stands at `room`. */
function worldSpace(floor, room) {
  const turn = new THREE.Quaternion().setFromAxisAngle(UP, -room.yaw);
  const {x, y, z} = room.position.clone().negate().applyQuaternion(turn);
  return floor.getOffsetReferenceSpace(new XRRigidTransform({x, y, z}, {x: turn.x, y: turn.y, z: turn.z, w: turn.w}));
}

/** Whether `gl` shows in a headset now. */
export function usePresenting(gl) {
  const [presenting, setPresenting] = useState(false);
  useEffect(() => {
    if (!gl) return undefined;
    const update = () => setPresenting(gl.xr.isPresenting);
    gl.xr.addEventListener('sessionstart', update);
    gl.xr.addEventListener('sessionend', update);
    return () => {
      gl.xr.removeEventListener('sessionstart', update);
      gl.xr.removeEventListener('sessionend', update);
    };
  }, [gl]);
  return presenting;
}

/** The buttons that enter a headset, for the kinds of session the browser has. */
export function XrButtons({gl, presenting, onError}) {
  const [modes, setModes] = useState([]);
  const starting = useRef(false);
  useEffect(() => {
    let alive = true;
    const xr = navigator.xr;
    if (!xr) return undefined;
    const has = mode => xr.isSessionSupported(mode).catch(() => false);
    const look = () => Promise.all([has('immersive-vr'), has('immersive-ar')]).then(([vr, ar]) => {
      if (alive) setModes([...(vr ? [['immersive-vr', 'Enter VR']] : []), ...(ar ? [['immersive-ar', 'Enter AR']] : [])]);
    });
    look();
    xr.addEventListener?.('devicechange', look);
    return () => {
      alive = false;
      xr.removeEventListener?.('devicechange', look);
    };
  }, []);

  const enter = async mode => {
    if (starting.current) return;
    starting.current = true;
    let session = null;
    try {
      session = await navigator.xr.requestSession(mode, {requiredFeatures: ['local-floor']});
      gl.xr.setReferenceSpaceType('local-floor');
      await gl.xr.setSession(session);
    } catch (e) {
      session?.end().catch(() => {});
      onError(`Cannot enter the headset: ${e.message || e}`);
    } finally {
      starting.current = false;
    }
  };

  // Browsers have WebXR on https and localhost only: a headset that opens the page by the PC's address
  // would show no button and no reason
  if (!navigator.xr && !window.isSecureContext && /OculusBrowser/.test(navigator.userAgent)) {
    return <div className="xr note">VR works only at http://localhost, over USB (see the README)</div>;
  }
  if (!gl || !modes.length) return null;
  return (
    <div className="xr">
      {presenting
        ? <button onClick={() => gl.xr.getSession()?.end()}>Exit</button>
        : modes.map(([mode, label]) => <button key={mode} onClick={() => enter(mode)}>{label}</button>)}
    </div>
  );
}

/** Lights that come from the same side of the model in a headset (Y up) as on the page (Z up). */
export function Lights({presenting, children}) {
  return <group rotation={[presenting ? -Math.PI / 2 : 0, 0, 0]}>{children}</group>;
}

/** Where the model stands: `children`, whose model matrix puts them in front of the viewer. On the page it is the
 *  identity. `model`: a ref to the group whose size counts; a new `fitKey` puts it back in front.
 *  `controllers`: who has them (useControllers). */
export function Stage({model, fitKey, controllers, children}) {
  const gl = useThree(s => s.gl);
  const get = useThree(s => s.get);
  const stage = useRef();
  const marks = useRef([]);
  const place = useRef(false);        // put it in front at the next frame
  const room = useRef(newRoom());     // where the viewer has moved to
  const floor = useRef(null);         // the reference space of the real room
  const hands = useRef(new Map());    // a controller (XRInputSource) -> its pose and buttons a frame ago
  const material = useMemo(() => new THREE.MeshBasicMaterial({color: HANDLE}), []);

  const [panels] = useState(() => new HandPanels(gl));
  useEffect(() => () => panels.dispose(), [panels]);

  const reset = useCallback(() => {
    stage.current.position.set(0, 0, 0);
    stage.current.quaternion.identity();
  }, []);

  useEffect(() => {
    place.current = true;
  }, [fitKey]);

  useEffect(() => {
    let page = null; // the page's camera: three.js moves it with the head
    const start = () => {
      const {camera} = get();
      page = {position: camera.position.clone(), quaternion: camera.quaternion.clone(), scale: camera.scale.clone(),
        near: camera.near, far: camera.far};
      camera.near = NEAR;
      camera.far = FAR;
      hands.current.clear();
      room.current = newRoom();
      floor.current = gl.xr.getReferenceSpace();
      panels.start();
      place.current = true;
    };
    const end = () => {
      controllers.take(null);
      reset();
      panels.end();
      marks.current.forEach(m => { m.visible = false; });
      if (!page) return;
      const {camera} = get();
      camera.position.copy(page.position);
      camera.quaternion.copy(page.quaternion);
      camera.scale.copy(page.scale);
      camera.near = page.near;
      camera.far = page.far;
      camera.updateProjectionMatrix();
      page = null;
    };
    gl.xr.addEventListener('sessionstart', start);
    gl.xr.addEventListener('sessionend', end);
    return () => {
      gl.xr.removeEventListener('sessionstart', start);
      gl.xr.removeEventListener('sessionend', end);
    };
  }, [gl, get, reset, panels, controllers]);

  /** In front of the viewer, the side that the page shows first toward them; false: not known where yet. */
  const putInFront = head => {
    if (!head || !model.current) return false;
    reset();
    stage.current.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(model.current);
    if (box.isEmpty()) return false;
    const size = box.getSize(new THREE.Vector3()); // Z up
    const heading = new THREE.Quaternion().setFromAxisAngle(UP, head.heading);
    const ground = room.current.position.y;
    const bottom = Math.max(size.x, size.y) >= WIDE ? ground : Math.max(ground, head.position.y - BELOW - size.z);
    const s = stage.current;
    s.quaternion.copy(heading).multiply(Z_UP_TO_Y_UP);
    s.position.copy(box.getCenter(new THREE.Vector3())).negate().applyQuaternion(s.quaternion)
      .add(new THREE.Vector3(0, 0, -AHEAD - size.y / 2).applyQuaternion(heading))
      .add(new THREE.Vector3(head.position.x, bottom + size.z / 2, head.position.z));
    return true;
  };

  useFrame((state, delta, frame) => {
    const space = gl.xr.getReferenceSpace();
    if (!gl.xr.isPresenting || !frame || !space) return;
    const now = new Map();
    const machine = controllers.current; // the project's panel has them
    const given = [];    // the controllers, for it
    let climb = 0; // the right stick up and down, while the grip button is held
    const pointing = {}; // by side: where a hand points, and what it does there
    for (const source of frame.session.inputSources) {
      const pose = source.gamepad && source.gripSpace && frame.getPose(source.gripSpace, space);
      if (!pose) continue; // out of sight
      const {position: p, orientation: o} = pose.transform;
      const side = source.handedness;
      const buttons = source.gamepad.buttons.map(b => b.pressed);
      const own = i => Boolean(buttons[i]) && !(machine && side === 'right'); // the left one's stay the viewer's
      now.set(source, {
        position: new THREE.Vector3(p.x, p.y, p.z), quaternion: new THREE.Quaternion(o.x, o.y, o.z, o.w),
        home: own(A_OR_X),
        panels: own(PANELS[side]),
      });
      const ray = frame.getPose(source.targetRaySpace, space)?.transform;
      if (!ray) continue;
      let stick = [source.gamepad.axes[2] ?? 0, source.gamepad.axes[3] ?? 0];
      given.push(source);
      if (side === 'right' && !machine && buttons[GRIP]) {
        climb = stick[1];
        stick = [0, 0]; // neither turns nor scrolls
      }
      pointing[side] = {
        position: new THREE.Vector3(ray.position.x, ray.position.y, ray.position.z),
        quaternion: new THREE.Quaternion(ray.orientation.x, ray.orientation.y, ray.orientation.z, ray.orientation.w),
        trigger: Boolean(buttons[TRIGGER]), stick,
      };
    }
    const before = hands.current;
    const pressed = button => [...now].filter(([k, h]) => h[button] && before.has(k) && !before.get(k)[button]).map(([k]) => k);
    if (pressed('home').length) place.current = true;
    pressed('panels').forEach(source => panels.toggle(source.handedness));
    const busy = panels.update(pointing, delta); // the stick of this hand scrolls
    if (machine) machine.update(given.map(source => plain(source, source.handedness === busy)), delta);
    const sticks = machine ? {} : Object.fromEntries(Object.entries(pointing).filter(([side]) => side !== busy).map(([side, h]) => [side, h.stick]));
    const head = headOf(frame.getViewerPose(space));
    if (place.current && putInFront(head)) place.current = false;
    hands.current = now;

    const seen = [...now.values()];
    marks.current.forEach((mark, i) => {
      mark.visible = Boolean(seen[i]);
      if (!seen[i]) return;
      mark.position.copy(seen[i].position);
      mark.quaternion.copy(seen[i].quaternion);
    });

    // from the next frame on
    if (head && floor.current && walk(room.current, sticks, climb, head, delta)) {
      gl.xr.setReferenceSpace(worldSpace(floor.current, room.current));
    }
  });

  return (
    <>
      <group ref={stage} name="stage">{children}</group>
      <primitive object={panels.group} />
      {[0, 1].map(i => ( // where the controllers are: a handle, and its front end
        <group key={i} visible={false} ref={g => { if (g) marks.current[i] = g; }}>
          <mesh material={material} rotation={[Math.PI / 2, 0, 0]}><cylinderGeometry args={[0.012, 0.012, 0.09, 16]} /></mesh>
          <mesh material={material} position={[0, 0, -0.05]}><sphereGeometry args={[0.018, 16, 12]} /></mesh>
        </group>
      ))}
    </>
  );
}
