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

// How the hands that hold the model in VR (Xr.jsx) change its model matrix: its scale, rotation and
// translation. Each frame passes on what the hands did since the frame before.
import {Quaternion, Vector3} from 'three';

const turn = new Quaternion();
const twist = new Quaternion();
const was = new Vector3();
const is = new Vector3();
const from = new Vector3();
const to = new Vector3();

/** The angle (rad, -pi to pi) that `q` turns about the unit vector `axis`. */
function angleAbout(q, axis) {
  const a = 2 * Math.atan2(q.x * axis.x + q.y * axis.y + q.z * axis.z, q.w);
  return a > Math.PI ? a - 2 * Math.PI : a < -Math.PI ? a + 2 * Math.PI : a;
}

/**
 * Move `object` (an Object3D, scaled the same along its three axes) with the hands that hold it:
 * `before` and `now` have their {position, quaternion} a frame ago and now, in the frame of the object's
 * parent. One hand carries it, as if it were fixed to the hand. Two hands carry it by the point
 * between them, turn it as the line between them turns (and about that line as the hands
 * roll, by the mean of the two), and scale it by the distance between them, within `limits` [min, max].
 */
export function carry(object, before, now, limits) {
  if (!now.length) return;
  let scale = 1;
  if (now.length === 1) {
    turn.copy(before[0].quaternion).invert().premultiply(now[0].quaternion);
    from.copy(before[0].position);
    to.copy(now[0].position);
  } else {
    was.subVectors(before[1].position, before[0].position);
    is.subVectors(now[1].position, now[0].position);
    from.copy(before[0].position).addScaledVector(was, 0.5);
    to.copy(now[0].position).addScaledVector(is, 0.5);
    const [a, b] = [was.length(), is.length()];
    turn.identity();
    if (a > 1e-3 && b > 1e-3) { // (hands at one point have no line between them)
      const size = object.scale.x;
      scale = Math.min(Math.max(size * b / a, limits[0]), limits[1]) / size;
      turn.setFromUnitVectors(was.divideScalar(a), is.divideScalar(b));
      const undo = turn.clone().invert();
      let roll = 0;
      for (const i of [0, 1]) {
        twist.copy(before[i].quaternion).invert().premultiply(now[i].quaternion).multiply(undo);
        roll += angleAbout(twist, is) / 2;
      }
      turn.premultiply(twist.setFromAxisAngle(is, roll));
    }
  }
  object.position.sub(from).applyQuaternion(turn).multiplyScalar(scale).add(to);
  object.quaternion.premultiply(turn).normalize();
  object.scale.multiplyScalar(scale);
}
