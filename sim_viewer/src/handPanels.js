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

// The page's panels in a headset (Xr.jsx): pictures of them (paint.js) above the controller of one hand. The
// other hand points at them with a ray; its trigger does what the mouse's left button does on the page,
// and its thumbstick scrolls.
import * as THREE from 'three';
import {elementAt, isStepped, paint, slide, step} from './paint.js';

const PANELS = ['.status', '.xr', '.panel', '.switches']; // from top to bottom; those that the page has now
const METRES = 0.00055;    // a pixel of the page
const DENSITY = 2;         // pixels of a picture to one of the page
const GAP = 0.008;         // m: between the panels
const OFFSET = new THREE.Vector3(0.07, 0.04, -0.06); // m: the bottom's middle from a left controller
const TILT = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -0.5); // rad: leaning back
const REFRESH = 0.2;       // s: between looks at whether the panels have changed
const SCROLL = 900;        // pixels/s: with the stick pushed all the way
const DEAD = 0.15;
const REPEAT = [0.45, 0.08]; // s: a value held with the trigger steps again after the first, then after each second
const OVER = 100;          // renderOrder: over the model, which could otherwise hide the panels

const over = (options, order) => ({depthTest: false, depthWrite: false, transparent: true, toneMapped: false, ...options, order});
const drawn = (geometry, {order, ...material}, Kind = THREE.Mesh, Material = THREE.MeshBasicMaterial) => {
  const mesh = new Kind(geometry, new Material(material));
  mesh.renderOrder = OVER + order;
  mesh.frustumCulled = false;
  return mesh;
};

/** One element of the page as a picture. */
class Picture {
  constructor(selector, gl) {
    this.selector = selector;
    this.gl = gl;
    this.canvas = document.createElement('canvas');
    this.mesh = drawn(new THREE.PlaneGeometry(1, 1), over({visible: false}, 0));
    this.mesh.userData.picture = this;
    this.busy = false;
    this.last = null;
  }

  get element() {
    return document.querySelector(this.selector);
  }

  async refresh() {
    const el = this.element;
    if (this.busy) return;
    if (!el?.offsetWidth || !el.offsetHeight) {
      this.mesh.material.visible = false;
      this.last = null;
      return;
    }
    this.busy = true;
    try {
      const last = await paint(el, this.canvas, DENSITY, this.last);
      if (last === this.last) return;
      this.last = last;
      const {material, scale} = this.mesh;
      if (material.map?.userData.width !== this.canvas.width || material.map?.userData.height !== this.canvas.height) {
        material.map?.dispose(); // a texture keeps the size it was first sent with
        material.map = new THREE.CanvasTexture(this.canvas);
        material.map.colorSpace = THREE.SRGBColorSpace;
        material.map.anisotropy = 4;
        material.map.userData = {width: this.canvas.width, height: this.canvas.height};
        material.needsUpdate = true;
      }
      material.map.needsUpdate = true;
      // Sent to the GPU now, between two frames. Left to three.js, it would be sent when the panel is drawn, after
      // the model: a Quest's GPU then has to split the frame's drawing, which made it about 10 times slower.
      this.gl.initTexture(material.map);
      material.visible = true;
      scale.set(this.canvas.width / DENSITY * METRES, this.canvas.height / DENSITY * METRES, 1);
    } catch (e) {
      if (!this.told) console.error(`Cannot draw ${this.selector} for the headset`, e);
      this.told = true;
    } finally {
      this.busy = false;
    }
  }

  /** The point of the page at `uv` of the picture. */
  point(uv) {
    const r = this.element?.getBoundingClientRect();
    return r && {x: r.left + uv.x * r.width, y: r.top + (1 - uv.y) * r.height};
  }
}

export class HandPanels {
  /** `gl`: the renderer (THREE.WebGLRenderer). */
  constructor(gl) {
    this.group = new THREE.Group();
    this.board = new THREE.Group();
    this.pictures = PANELS.map(s => new Picture(s, gl));
    this.board.add(...this.pictures.map(p => p.mesh));
    this.ray = drawn(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 0, -1)]),
      over({color: 0x8fc7e8}, 1), THREE.Line, THREE.LineBasicMaterial);
    this.dot = drawn(new THREE.SphereGeometry(0.003, 12, 8), over({color: 0x8fc7e8}, 2));
    this.group.add(this.board, this.ray, this.dot);
    this.caster = new THREE.Raycaster();
    this.held = null; // what the trigger holds: {element, picture, by, wait}
    this.end();
  }

  start() {
    document.documentElement.classList.add('in-headset'); // (styles.css)
    this.side = 'left';
    this.since = Infinity;
    this.pulled = true; // a trigger that is held from before counts once it has been let go
    this.group.visible = true;
  }

  end() {
    document.documentElement.classList.remove('in-headset');
    this.release(false);
    this.side = null;  // the hand that has the panels
    this.group.visible = false;
  }

  dispose() {
    this.end();
    this.group.traverse(o => {
      o.geometry?.dispose();
      o.material?.map?.dispose();
      o.material?.dispose();
    });
  }

  /** Show the panels at the hand `side`, or hide them if they are there. */
  toggle(side) {
    this.release(false);
    this.side = this.side === side ? null : side;
  }

  /**
   * A frame of `delta` s. `hands`: {left, right} of {position, quaternion} (where the hand points: -Z),
   * `trigger` and `stick`, those that are seen now. Returns the hand that points at a panel, if any.
   */
  update(hands, delta) {
    const at = hands[this.side];
    const other = this.side === 'left' ? 'right' : 'left';
    const pointer = this.side && hands[other];
    this.board.visible = Boolean(this.side) && (Boolean(at) || this.board.visible); // out of sight: it stays
    this.ray.visible = this.dot.visible = false;
    if (this.board.visible) this.place(at, delta);
    const hit = this.board.visible && pointer ? this.hit(pointer) : null;
    const point = hit?.object.userData.picture.point(hit.uv);
    if (hit) {
      this.ray.visible = this.dot.visible = true;
      this.ray.position.copy(pointer.position);
      this.ray.quaternion.copy(pointer.quaternion);
      this.ray.scale.set(1, 1, hit.distance);
      this.dot.position.copy(hit.point);
    }
    if (!pointer) {
      this.release(false);
      this.pulled = true;
      return null;
    }
    if (pointer.trigger && !this.pulled && point) this.press(hit.object.userData.picture, point);
    else if (pointer.trigger) this.hold(point, delta);
    else this.release(true, point);
    this.pulled = pointer.trigger;
    if (point) this.scroll(hit.object.userData.picture, point, pointer.stick[1], delta);
    return hit || this.held ? other : null;
  }

  place(at, delta) {
    this.since += delta;
    if (this.since > REFRESH) {
      this.since = 0;
      this.pictures.forEach(p => p.refresh());
    }
    let y = 0;
    for (const {mesh} of [...this.pictures].reverse()) {
      if (!mesh.material.visible) continue;
      mesh.position.set(0, y + mesh.scale.y / 2, 0);
      y += mesh.scale.y + GAP;
    }
    if (!at) return;
    const offset = OFFSET.clone();
    if (this.side === 'right') offset.x *= -1;
    this.board.position.copy(offset).applyQuaternion(at.quaternion).add(at.position);
    this.board.quaternion.copy(at.quaternion).multiply(TILT);
  }

  hit({position, quaternion}) {
    this.board.updateMatrixWorld(true);
    this.caster.set(position, new THREE.Vector3(0, 0, -1).applyQuaternion(quaternion));
    return this.caster.intersectObjects(this.pictures.map(p => p.mesh).filter(m => m.material.visible), false)[0] ?? null;
  }

  press(picture, point) {
    const el = elementAt(picture.element, point.x, point.y);
    const control = el.closest('button, select, input') ?? el;
    this.held = {element: control, picture, wait: REPEAT[0]};
    if (isStepped(control)) {
      const r = control.getBoundingClientRect();
      this.held.by = point.x < r.left + r.width / 2 ? -1 : 1;
      step(control, this.held.by);
    } else if (control.type === 'range') {
      slide(control, point.x);
    } else {
      this.send('pointerdown', control, point);
    }
    this.since = Infinity; // show it at once
  }

  /** The trigger stays pulled, pointing at `point` of the page (undefined: beside the panels). */
  hold(point, delta) {
    if (!this.held) return;
    const {element, by} = this.held;
    if (by) {
      this.held.wait -= delta;
      if (this.held.wait > 0) return;
      this.held.wait = REPEAT[1];
      step(element, by);
    } else if (element.type === 'range' && point) {
      slide(element, point.x);
    }
  }

  /** The trigger is let go: a click, if it is `meant` and still points at what was pressed. */
  release(meant, point) {
    if (!this.held) return;
    const {element, picture, by} = this.held;
    this.held = null;
    if (by || element.type === 'range') return;
    this.send('pointerup', element, point);
    if (meant && point && picture.element && element.isConnected
      && element.contains(elementAt(picture.element, point.x, point.y))) element.click();
    this.since = Infinity;
  }

  send(type, element, point) {
    element.dispatchEvent(new PointerEvent(type, {bubbles: true, cancelable: true, button: 0, pointerId: -1,
      buttons: type === 'pointerdown' ? 1 : 0, clientX: point?.x ?? 0, clientY: point?.y ?? 0}));
  }

  scroll(picture, point, stick, delta) {
    if (Math.abs(stick) < DEAD) return;
    let el = elementAt(picture.element, point.x, point.y);
    const by = stick * SCROLL * delta;
    // the innermost that can still scroll that way, as the mouse wheel does
    for (; el && picture.element.contains(el); el = el.parentElement) {
      const was = el.scrollTop;
      if (/auto|scroll/.test(getComputedStyle(el).overflowY)) el.scrollTop += by;
      if (el.scrollTop !== was) {
        this.since = Math.max(this.since, REFRESH / 2);
        return;
      }
    }
  }
}
