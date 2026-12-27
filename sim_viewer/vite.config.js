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

import {defineConfig} from 'vite';
import react from '@vitejs/plugin-react';

// `npm run dev`: the dev server passes /api and /mesh on to the backend, as server.js does
const backend = process.env.BACKEND_URL || 'http://localhost:8000';

export default defineConfig({
  plugins: [react()],
  // three.js and React Three Fiber make one chunk of about 1.2 MB (320 kB gzipped)
  build: {chunkSizeWarningLimit: 1500},
  server: {
    proxy: {
      '/api': {target: backend, ws: true, changeOrigin: true},
      '/mesh': {target: backend, changeOrigin: true},
    },
  },
});
