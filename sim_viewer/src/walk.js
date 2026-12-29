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

// How the thumbsticks move the viewer about in VR (Xr.jsx): the left one moves toward where the head
// faces, the right one turns by steps and goes up and down.
import {MathUtils, Vector3} from 'three';

const SPEED = 1.5;       // m/s: with the left stick pushed all the way
const CLIMB = 0.7;       // m/s: the same for the right one, up and down
const TURN = Math.PI / 6;  // rad: one step to a side (steps upset the stomach less than a smooth turn)
const DEAD = 0.15;       // a stick this near its middle is at rest
const PUSHED = 0.7;      // this far to a side, the right stick makes a step,
const BACK = 0.4;        // and it can make the next one after coming back to here
const LONGEST = 0.1;     // s: a frame that took longer moves only as far as this one
const UP = new Vector3(0, 1, 0);

const live = v => Math.sign(v) * Math.max(Math.abs(v) - DEAD, 0) / (1 - DEAD);

/** Where the room is that the viewer really stands in: its floor's origin, and its turn about Y (rad). */
export const newRoom = () => ({position: new Vector3(), yaw: 0, turned: false});

/**
 * Move `room` by what the sticks ({left, right}: [x, y] as WebXR gives them, y to the front negative) ask
 * for in `delta` seconds. `head`: {position, heading} of the viewer in the world (heading: rad about Y,
 * 0 toward -Z). A turn is about the head, which stays where it is. Returns whether the room moved.
 */
export function walk(room, {left = [0, 0], right = [0, 0]}, head, delta) {
  const dt = Math.min(delta, LONGEST);
  const step = new Vector3(live(left[0]), 0, live(left[1])).clampLength(0, 1).multiplyScalar(SPEED * dt)
    .applyAxisAngle(UP, head.heading);
  const [x, y] = right;
  const sideways = Math.abs(x) > Math.abs(y); // one or the other, so that a turn does not climb
  if (!sideways) step.y = -live(y) * CLIMB * dt;
  let turn = 0;
  if (Math.abs(x) < BACK) room.turned = false;
  else if (sideways && Math.abs(x) > PUSHED && !room.turned) {
    turn = -Math.sign(x) * TURN;
    room.turned = true;
  }
  if (!turn && !step.lengthSq()) return false;
  room.position.sub(head.position).applyAxisAngle(UP, turn).add(head.position).add(step);
  room.yaw = MathUtils.euclideanModulo(room.yaw + turn, 2 * Math.PI);
  return true;
}
