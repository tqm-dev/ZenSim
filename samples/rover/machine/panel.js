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

// The rover's panel in the viewer (docs/panel.md): the driver's buttons. The names are those of io_model.yaml.
export default function mount(element, viewer) {
  element.append(viewer.switches([
    {name: 'forward', label: 'Forward', key: 'KeyW'},
    {name: 'back', label: 'Back', key: 'KeyS'},
    {name: 'left', label: 'Left', key: 'KeyA'},
    {name: 'right', label: 'Right', key: 'KeyD'},
    {name: 'course', label: 'Follow course', key: 'KeyC'},
    {name: 'stop', label: 'Stop', key: 'Space'},
  ]));
}
