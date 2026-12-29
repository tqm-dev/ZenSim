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

// How the thumbsticks move the viewer about in VR (Xr.jsx), as in a first-person game: the left one walks
// toward where the head faces and to its sides, the right one turns, or goes up and down while the grip
// button is held. The head itself looks up and down.
import {MathUtils, Vector3} from 'three';

const SPEED = 1.5;       // m/s: with the left stick pushed all the way
const CLIMB = 0.7;       // m/s: with the right one, up and down
const TURN = 2 * Math.PI / 3;  // rad/s: the same for the right one, to a side
const DEAD = 0.15;       // a stick this near its middle is at rest
const LONGEST = 0.1;     // s: a frame that took longer moves only as far as this one
const UP = new Vector3(0, 1, 0);

const live = v => Math.sign(v) * Math.max(Math.abs(v) - DEAD, 0) / (1 - DEAD);

/** Where the room is that the viewer really stands in: its floor's origin, and its turn about Y (rad). */
export const newRoom = () => ({position: new Vector3(), yaw: 0});

/**
 * Move `room` by what the sticks ({left, right}: [x, y] as WebXR gives them, y to the front negative) ask
 * for in `delta` seconds, and `climb`: the right one's y while it goes up and down instead of turning. `head`: {position, heading} of the viewer in the world (heading: rad about Y,
 * 0 toward -Z). A turn is about the head, which stays where it is. Returns whether the room moved.
 */
export function walk(room, {left = [0, 0], right = [0, 0]}, climb, head, delta) {
  const dt = Math.min(delta, LONGEST);
  const step = new Vector3(live(left[0]), 0, live(left[1])).clampLength(0, 1).multiplyScalar(SPEED * dt)
    .applyAxisAngle(UP, head.heading);
  step.y = -live(climb) * CLIMB * dt;
  const turn = -live(right[0]) * TURN * dt;
  if (!turn && !step.lengthSq()) return false;
  room.position.sub(head.position).applyAxisAngle(UP, turn).add(head.position).add(step);
  room.yaw = MathUtils.euclideanModulo(room.yaw + turn, 2 * Math.PI);
  return true;
}
