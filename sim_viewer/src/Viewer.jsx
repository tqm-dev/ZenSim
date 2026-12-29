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

// The 3D view (React Three Fiber): the scene's objects with their meshes. The ground
// objects are placed once from the model coordinates the WebSocket sends on connecting,
// the moving objects every frame from the latest state. An object stays hidden until
// its coordinates have come. The items (scene.items, by kind) are drawn instanced, one
// InstancedMesh per shape of a kind, placed every frame from the state's `items`.
import {Component, Suspense, memo, useCallback, useEffect, useMemo, useRef, useState} from 'react';
import {Canvas, useFrame, useLoader, useThree} from '@react-three/fiber';
import {OrbitControls} from '@react-three/drei';
import * as THREE from 'three';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import {Lights, Stage, usePresenting, XrButtons} from './Xr.jsx';

/** Put {s, r, t} (scale, rotation quaternion, translation) on an Object3D. */
function applySrt(obj, {s, r, t}) {
  obj.scale.fromArray(s);
  obj.quaternion.fromArray(r);
  obj.position.fromArray(t);
}

const materials = new Map();
function visualMaterial([r, g, b, a]) {
  const key = `${r},${g},${b},${a}`;
  if (!materials.has(key)) {
    materials.set(key, new THREE.MeshStandardMaterial({
      color: new THREE.Color().setRGB(r, g, b, THREE.SRGBColorSpace),
      roughness: 0.65, metalness: 0.05, side: THREE.DoubleSide,
      transparent: a < 1, opacity: a, depthWrite: a >= 1,
    }));
  }
  return materials.get(key);
}
const collisionMaterial = new THREE.MeshBasicMaterial({color: 0xff8a3d, wireframe: true, transparent: true, opacity: 0.35});

function primitive(g) {
  if (g.box) return new THREE.BoxGeometry(...g.box);
  if (g.cylinder) return new THREE.CylinderGeometry(g.cylinder[0], g.cylinder[0], g.cylinder[1], 32).rotateX(Math.PI / 2); // along Z
  if (g.sphere) return new THREE.SphereGeometry(g.sphere, 32, 16);
  return null;
}

function ShapeMesh({shape, geometry, material, onPick}) {
  const {s, r, t} = shape.srt;
  return (
    <mesh
      geometry={geometry} material={material} scale={s} quaternion={r} position={t}
      onClick={onPick && (e => {
        if (e.delta > 4) return; // a drag of the view, not a click
        e.stopPropagation();
        onPick({link: shape.link, joint: shape.joint, point: e.point.toArray()});
      })}
    />
  );
}

/** A mesh shape: loads its STL by itself (useLoader shares one load per URL), so each
 * part appears as soon as its own mesh has come, and the collision meshes load only
 * when shown. */
function MeshShape(props) {
  const geometry = useLoader(STLLoader, props.shape.geometry.mesh);
  return <ShapeMesh {...props} geometry={geometry} />;
}

/** One mesh that fails to load or parse leaves out only its own shape, and says so. */
class MeshBoundary extends Component {
  state = {failed: false};
  static getDerivedStateFromError() {
    return {failed: true};
  }
  componentDidCatch(err) {
    this.props.onError?.(`Cannot load the mesh: ${this.props.url} (${err?.message || err})`);
  }
  render() {
    return this.state.failed ? null : this.props.children;
  }
}

function PrimitiveShape(props) {
  const geometry = useMemo(() => primitive(props.shape.geometry), [props.shape]);
  return geometry ? <ShapeMesh {...props} geometry={geometry} /> : null;
}

function Shape({onError, ...props}) {
  const url = props.shape.geometry.mesh;
  if (!url) return <PrimitiveShape {...props} />;
  return (
    <MeshBoundary url={url} onError={onError}>
      <Suspense fallback={null}><MeshShape {...props} /></Suspense>
    </MeshBoundary>
  );
}

function SceneObject({obj, show, onPick, onError, groups}) {
  // a stable callback: React calls it at mount and unmount only, not at each render
  const ref = useCallback(g => {
    if (g) {
      g.visible = false; // until its coordinates come
      groups.current.set(obj.id, g);
    } else {
      groups.current.delete(obj.id);
    }
  }, [obj.id, groups]);
  return (
    <group ref={ref} name={obj.id}>
      {show.visual && obj.visuals.map((v, i) => (
        <Shape key={`v${i}`} shape={v} material={visualMaterial(v.color)} onPick={onPick} onError={onError} />
      ))}
      {show.collision && obj.collisions.map((c, i) => (
        <Shape key={`c${i}`} shape={c} material={collisionMaterial} onError={onError} />
      ))}
      {show.frames && obj.dynamic && <axesHelper args={[0.03]} />}
    </group>
  );
}

/** One shape of a kind of items, drawn for every item of the kind: the instance i is item i
    of the kind in the state. */
function ItemShapeInstances({kind, shape, geometry, material, max, latest}) {
  const ref = useRef();
  const local = useMemo(() => {
    const {s, r, t} = shape.srt;
    return new THREE.Matrix4().compose(new THREE.Vector3(...t), new THREE.Quaternion(...r), new THREE.Vector3(...s));
  }, [shape]);
  const work = useMemo(() => ({m: new THREE.Matrix4(), p: new THREE.Vector3(), q: new THREE.Quaternion(), s: new THREE.Vector3()}), []);
  useFrame(() => {
    const mesh = ref.current;
    if (!mesh) return;
    const items = latest.current?.items?.[kind] || [];
    const n = Math.min(items.length, max);
    for (let i = 0; i < n; i++) {
      const {s, r, t} = items[i];
      work.m.compose(work.p.fromArray(t), work.q.fromArray(r), work.s.fromArray(s)).multiply(local);
      mesh.setMatrixAt(i, work.m);
    }
    mesh.count = n;
    mesh.instanceMatrix.needsUpdate = true;
  });
  // the instances move anywhere: the base geometry's bounds would cull them wrongly
  return <instancedMesh ref={ref} args={[geometry, material, max]} frustumCulled={false} />;
}

function ItemMeshShape(props) {
  const geometry = useLoader(STLLoader, props.shape.geometry.mesh);
  return <ItemShapeInstances {...props} geometry={geometry} />;
}

function ItemPrimitiveShape(props) {
  const geometry = useMemo(() => primitive(props.shape.geometry), [props.shape]);
  return geometry ? <ItemShapeInstances {...props} geometry={geometry} /> : null;
}

function ItemShape({onError, ...props}) {
  const url = props.shape.geometry.mesh;
  if (!url) return <ItemPrimitiveShape {...props} />;
  return (
    <MeshBoundary url={url} onError={onError}>
      <Suspense fallback={null}><ItemMeshShape {...props} /></Suspense>
    </MeshBoundary>
  );
}

function Items({kind, item, latest, show, onError}) {
  return (
    <>
      {show.visual && item.visuals.map((v, i) => (
        <ItemShape key={`v${i}`} kind={kind} shape={v} material={visualMaterial(v.color)} max={item.max} latest={latest} onError={onError} />
      ))}
      {show.collision && item.collisions.map((c, i) => (
        <ItemShape key={`c${i}`} kind={kind} shape={c} material={collisionMaterial} max={item.max} latest={latest} onError={onError} />
      ))}
    </>
  );
}

/** What the trace panel shows (Trace.jsx): `points` where something turned an item, `path` where
    one item went, `boxes` around the collision shape that did it ({lo, hi, frame}: the bounds in
    a unit's frame, a column-major 4x4). Drawn over everything, so the parts do not hide them. */
function Marks({marks}) {
  const line = useMemo(() => {
    if (!marks.path?.length) return null;
    const geometry = new THREE.BufferGeometry().setFromPoints(marks.path.map(p => new THREE.Vector3(...p)));
    const l = new THREE.Line(geometry, new THREE.LineBasicMaterial({color: 0x4fc3f7, depthTest: false, transparent: true}));
    l.renderOrder = 10;
    return l;
  }, [marks]);
  useEffect(() => () => {
    line?.geometry.dispose();
    line?.material.dispose();
  }, [line]);
  return (
    <>
      {line && <primitive object={line} />}
      {(marks.points || []).map((p, i) => (
        <mesh key={`p${i}`} position={p} renderOrder={11}>
          <sphereGeometry args={[0.0012, 12, 8]} />
          <meshBasicMaterial color={0xff5252} depthTest={false} transparent opacity={0.8} />
        </mesh>
      ))}
      {(marks.boxes || []).map((b, i) => (
        <group key={`b${i}`} matrixAutoUpdate={false} matrix={new THREE.Matrix4().fromArray(b.frame)}>
          <mesh position={b.lo.map((v, k) => (v + b.hi[k]) / 2)} renderOrder={9}>
            <boxGeometry args={b.lo.map((v, k) => b.hi[k] - v)} />
            <meshBasicMaterial color={0xf0b429} depthTest={false} transparent opacity={0.25} />
          </mesh>
        </group>
      ))}
    </>
  );
}

/** A frame around the item the replay follows (Replay.jsx: `follow` in its frame). */
function Follow({latest}) {
  const ref = useRef();
  const edges = useMemo(() => new THREE.EdgesGeometry(new THREE.BoxGeometry(1, 1, 1)), []);
  useFrame(() => {
    const f = latest.current?.follow;
    ref.current.visible = Boolean(f);
    if (!f) return;
    ref.current.position.fromArray(f.t);
    ref.current.quaternion.fromArray(f.r);
    ref.current.scale.fromArray(f.size).multiplyScalar(1.08);
  });
  return (
    <lineSegments ref={ref} geometry={edges} renderOrder={12} visible={false}>
      <lineBasicMaterial color={0x4fc3f7} depthTest={false} transparent />
    </lineSegments>
  );
}

function placeAll(groups, bodies) {
  for (const [id, srt] of Object.entries(bodies)) {
    const g = groups.get(id);
    if (!g) continue;
    applySrt(g, srt);
    g.visible = true;
  }
}

function Model({root, scene, latest, ground, show, onPick, onError, fitKey}) {
  const groups = useRef(new Map());   // object id -> its group
  const groundApplied = useRef(0);
  const [placed, setPlaced] = useState(false);

  useFrame(() => {
    // the ground objects: once, when their coordinates have come (again after a reconnection)
    const g = ground.current;
    if (g.version !== groundApplied.current) {
      placeAll(groups.current, g.bodies);
      groundApplied.current = g.version;
      if (!placed) setPlaced(true);
    }
    // the moving objects: every frame
    if (latest.current) placeAll(groups.current, latest.current.bodies);
  });

  useFitView(root, placed ? fitKey : -1);

  return (
    <group ref={root}>
      {scene.objects.map(o => (
        <SceneObject key={o.id} obj={o} show={show} onPick={onPick} onError={onError} groups={groups} />
      ))}
      {Object.entries(scene.items || {}).map(([kind, item]) => (
        <Items key={kind} kind={kind} item={item} latest={latest} show={show} onError={onError} />
      ))}
    </group>
  );
}

/** Frame the whole model, at load and each time `fitKey` changes. */
function useFitView(root, fitKey) {
  const camera = useThree(s => s.camera);
  const controls = useThree(s => s.controls);
  const gl = useThree(s => s.gl);
  useEffect(() => {
    if (!root.current || !controls || fitKey < 0 || gl.xr.isPresenting) return; // (in a headset: Stage)
    const box = new THREE.Box3().setFromObject(root.current);
    if (box.isEmpty()) return;
    const c = box.getCenter(new THREE.Vector3());
    const radius = box.getSize(new THREE.Vector3()).length() / 2;
    // the narrower of the two fields of view (the horizontal one on a portrait phone)
    const vHalf = THREE.MathUtils.degToRad(camera.fov) / 2;
    const half = Math.min(vHalf, Math.atan(Math.tan(vHalf) * camera.aspect));
    const dist = radius / Math.sin(half);
    camera.position.copy(c).add(new THREE.Vector3(1, -1, 0.8).normalize().multiplyScalar(dist));
    camera.near = dist / 200;
    camera.far = dist * 20;
    camera.updateProjectionMatrix();
    controls.target.copy(c);
    controls.update();
  }, [root, camera, controls, gl, fitKey]);
}

// The mouse as SolidCraft navigates (its preset Fusion, with right drag orbiting): middle drag
// pans, Shift+middle drag and right drag orbit, the wheel zooms to the cursor, a double click of
// the middle button goes home (the whole model). The left button only picks. Z is up, as in
// SolidCraft: orbiting turns about it.
const MOUSE_BUTTONS = {LEFT: null, MIDDLE: THREE.MOUSE.PAN, RIGHT: THREE.MOUSE.ROTATE};
// As SolidCraft's clicks: at most this long between the two, and this far apart (px)
const DOUBLE_CLICK_MS = 300;
const CLICK_DIST = 6;

/** A double click of the middle button calls onHome. Also keeps the browser's middle-button
 * autoscroll and paste off the view. */
function MiddleDoubleClick({onHome}) {
  const el = useThree(s => s.gl.domElement);
  useEffect(() => {
    let last = null;
    const down = e => {
      if (e.button !== 1) return;
      e.preventDefault();
      const now = performance.now();
      if (last && now - last.t <= DOUBLE_CLICK_MS &&
          Math.hypot(e.clientX - last.x, e.clientY - last.y) <= CLICK_DIST) {
        last = null;
        onHome();
      } else {
        last = {t: now, x: e.clientX, y: e.clientY};
      }
    };
    const aux = e => { if (e.button === 1) e.preventDefault(); };
    el.addEventListener('pointerdown', down);
    el.addEventListener('mousedown', aux);
    el.addEventListener('auxclick', aux);
    return () => {
      el.removeEventListener('pointerdown', down);
      el.removeEventListener('mousedown', aux);
      el.removeEventListener('auxclick', aux);
    };
  }, [el, onHome]);
  return null;
}

export default memo(function Viewer({scene, latest, ground, show, onPick, onError, fitKey, onHome, marks, onPresenting}) {
  const model = useRef();
  const [gl, setGl] = useState(null);
  const presenting = usePresenting(gl);
  useEffect(() => onPresenting(presenting), [onPresenting, presenting]);
  const [scaling, setScaling] = useState(false); // in a headset; off: the model keeps its real size
  // dpr at most 1.5: a phone's 3 would make the drawing buffer 4 times as large
  const onCreated = useCallback(({gl}) => {
    setGl(gl);
    gl.domElement.addEventListener('webglcontextlost', e => {
      e.preventDefault();
      onError('The WebGL context was lost (the GPU may be out of memory). Reload the page');
    });
  }, [onError]);
  return (
    <>
      <Canvas className="view" dpr={[1, 1.5]} onCreated={onCreated} camera={{fov: 40, near: 0.001, far: 50, up: [0, 0, 1], position: [0.7, -0.7, 0.55]}} onPointerMissed={() => onPick(null)}>
        <color attach="background" args={['#1d2125']} />
        <Lights presenting={presenting}>
          <hemisphereLight args={[0xffffff, 0x404850, 1.6]} position={[0, 0, 1]} />
          <directionalLight intensity={1.6} position={[1, -1.5, 2]} />
          <directionalLight intensity={0.7} position={[-1.5, 1, 1]} />
        </Lights>
        <OrbitControls makeDefault enabled={!presenting} enableDamping zoomToCursor mouseButtons={MOUSE_BUTTONS} target={[0, 0, 0.1]} />
        <MiddleDoubleClick onHome={onHome} />
        <Stage model={model} fitKey={fitKey} scaling={scaling}>
          {/* drawn first and without depth: a floor whose top is at z = 0 covers it */}
          <gridHelper args={[1, 40, 0x56606a, 0x353c43]} rotation={[Math.PI / 2, 0, 0]} renderOrder={-1} material-depthWrite={false} />
          {marks && <Marks marks={marks} />}
          <Follow latest={latest} />
          {scene && (
            <Suspense fallback={null}>
              <Model root={model} scene={scene} latest={latest} ground={ground} show={show} onPick={onPick} onError={onError} fitKey={fitKey} />
            </Suspense>
          )}
        </Stage>
      </Canvas>
      <XrButtons gl={gl} presenting={presenting} scaling={scaling} onScaling={setScaling} onError={onError} />
    </>
  );
});
