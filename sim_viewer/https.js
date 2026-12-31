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

// The viewer over https, for the other devices on a Wi-Fi network: browsers have WebXR on https (and localhost) only.
// It passes everything on to this computer's viewer, and /control/<port>/ to the control servers of the projects'
// panels, so that the browser talks to one origin and asks about one certificate. It runs on the host's own network
// (docker-compose.yaml, profile "https").
//   HOST_ADDR_HTTPS  this computer's IPv4 address in the network, the only one where it listens
//   HTTPS_PORT       the port (default 3443)
//   VIEWER_PORT      the viewer's port on this computer (default 3000)
//   CONTROL_PORTS    the control servers' ports, with spaces between (default "3001 3002", the drone and the rover)
//   CERT_DIR         where the certificate is kept (default ./certs)
import {execFileSync} from 'node:child_process';
import {X509Certificate} from 'node:crypto';
import fs from 'node:fs';
import https from 'node:https';
import os from 'node:os';
import path from 'node:path';
import express from 'express';
import {createProxyMiddleware} from 'http-proxy-middleware';

const ADDR = process.env.HOST_ADDR_HTTPS || '';
const PORT = Number(process.env.HTTPS_PORT || 3443);
const VIEWER_PORT = Number(process.env.VIEWER_PORT || 3000);
const CONTROL_PORTS = (process.env.CONTROL_PORTS || '3001 3002').split(/\s+/).filter(Boolean).map(Number);
const CERT_DIR = path.resolve(process.env.CERT_DIR || 'certs');

const own = Object.entries(os.networkInterfaces())
  .flatMap(([name, all]) => all.filter(a => a.family === 'IPv4' && !a.internal).map(a => ({name, address: a.address})));
if (!own.some(a => a.address === ADDR)) {
  console.error(`error: HOST_ADDR_HTTPS (${ADDR || 'not set'}) is not an address of this computer. Write one of these in .env:`);
  for (const {name, address} of own) console.error(`  HOST_ADDR_HTTPS=${address}   # ${name}`);
  process.exit(1);
}

/** The certificate for ADDR, signed by itself. It is kept: a browser that has accepted it does not ask again. */
function certificate() {
  const files = {key: path.join(CERT_DIR, `${ADDR}.key`), cert: path.join(CERT_DIR, `${ADDR}.crt`)};
  const read = () => ({key: fs.readFileSync(files.key), cert: fs.readFileSync(files.cert)});
  if (fs.existsSync(files.key) && fs.existsSync(files.cert)) {
    const kept = read();
    if (new Date(new X509Certificate(kept.cert).validTo) > new Date()) return kept;
  }
  execFileSync('openssl', ['req', '-x509', '-newkey', 'ec', '-pkeyopt', 'ec_paramgen_curve:prime256v1', '-nodes',
    '-days', '825', '-subj', '/CN=ZenSim', '-addext', `subjectAltName=IP:${ADDR}`,
    '-addext', 'basicConstraints=critical,CA:FALSE', '-addext', 'extendedKeyUsage=serverAuth',
    '-keyout', files.key, '-out', files.cert], {stdio: ['ignore', 'ignore', 'pipe']});
  fs.chmodSync(files.key, 0o600);
  return read();
}

const answerFailure = what => (err, req, res) => {
  if (res.writeHead) { // (a WebSocket's is a socket)
    if (!res.headersSent) res.writeHead(502, {'Content-Type': 'text/plain'});
    res.end(`${what} does not answer\n`);
  } else {
    res.destroy();
  }
};
const controls = CONTROL_PORTS.map(port => createProxyMiddleware({
  target: `http://127.0.0.1:${port}`,
  pathFilter: `/control/${port}/`,
  pathRewrite: {[`^/control/${port}/`]: '/'},
  on: {error: answerFailure(`The control server at port ${port}`)},
}));
const viewer = createProxyMiddleware({
  target: `http://127.0.0.1:${VIEWER_PORT}`,
  pathFilter: ['/**', '!/control/**'],
  on: {error: answerFailure('The viewer')},
});

const app = express();
app.disable('x-powered-by');
app.use(...controls, viewer);

const {key, cert} = certificate();
const server = https.createServer({key, cert}, app);
server.on('upgrade', (req, socket, head) => {
  const known = !req.url.startsWith('/control/') || CONTROL_PORTS.some(port => req.url.startsWith(`/control/${port}/`));
  if (!known) socket.destroy();
  else for (const proxy of [...controls, viewer]) proxy.upgrade(req, socket, head); // each takes its own paths only
});
server.listen(PORT, ADDR, () => {
  console.log(`viewer for this network: https://${ADDR}:${PORT}/`);
  console.log(`its certificate's SHA-256 fingerprint: ${new X509Certificate(cert).fingerprint256}`);
});
