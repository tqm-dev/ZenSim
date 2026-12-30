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

// The pinball's panel in the viewer (docs/panel.md): the score lamp and the flippers' buttons. The names are those
// of io_model.yaml.
export default function mount(element, viewer) {
  element.append(
    viewer.lamps([{name: 'score', label: 'Score'}]),
    viewer.switches([
      {name: 'left', label: 'Left flipper', key: 'ArrowLeft'},
      {name: 'right', label: 'Right flipper', key: 'ArrowRight'},
    ]),
  );
}
