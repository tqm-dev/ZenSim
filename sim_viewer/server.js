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

// Serves the built viewer (dist/) and passes /api (WebSocket included) and /mesh on to
// the backend, so the browser talks to one origin.
//   BACKEND_URL  the backend (default http://localhost:8000)
//   PORT         where to listen (default 3000)
import express from 'express';
import {createProxyMiddleware} from 'http-proxy-middleware';
import path from 'node:path';
import {fileURLToPath} from 'node:url';

const BACKEND_URL = process.env.BACKEND_URL || 'http://localhost:8000';
const PORT = Number(process.env.PORT || 3000);
const DIST = path.join(path.dirname(fileURLToPath(import.meta.url)), 'dist');

const backend = createProxyMiddleware({
  target: BACKEND_URL,
  changeOrigin: true,
  pathFilter: ['/api', '/mesh'],
});

const app = express();
app.disable('x-powered-by');
app.use(backend);
app.use(express.static(DIST));

const server = app.listen(PORT, '0.0.0.0', () => {
  console.log(`viewer on port ${PORT}, backend ${BACKEND_URL}`);
});
server.on('upgrade', backend.upgrade); // the WebSocket /api/ws
