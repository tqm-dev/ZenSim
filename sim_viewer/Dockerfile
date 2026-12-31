# syntax=docker/dockerfile:1
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 Takuma Hayashi
#
# This file is part of ZenSim.
#
# This program is free software: you can redistribute it and/or modify it under the terms of the GNU Affero
# General Public License as published by the Free Software Foundation; either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
# implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero General Public
# License for more details.
#
# You should have received a copy of the GNU Affero General Public License along with this program. If not, see
# <https://www.gnu.org/licenses/>.

# ZenSim viewer: Node.js (installed with nvm) builds the React app and serves it.

# ---- node: Node.js by nvm ----
FROM debian:trixie-slim AS node
# NODE_VERSION "node" is the latest release when the image is built; give a version
# (for example --build-arg NODE_VERSION=26.14.0) to pin it
ARG NVM_VERSION=v0.41.0
ARG NODE_VERSION=node
ENV NVM_DIR=/opt/nvm
RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl libatomic1 openssl \
 && rm -rf /var/lib/apt/lists/* \
 && mkdir -p ${NVM_DIR} \
 && curl -fsSL https://raw.githubusercontent.com/nvm-sh/nvm/${NVM_VERSION}/install.sh | PROFILE=/dev/null bash \
 && . ${NVM_DIR}/nvm.sh \
 && nvm install ${NODE_VERSION} \
 && ln -s "${NVM_DIR}/versions/node/$(nvm version ${NODE_VERSION})" /opt/node \
 && nvm cache clear
ENV PATH=/opt/node/bin:${PATH}
RUN node --version && npm --version

# ---- build: the React app into dist/ ----
FROM node AS build
WORKDIR /src
COPY package.json package-lock.json ./
RUN npm ci --no-audit --no-fund
COPY index.html vite.config.js ./
COPY src ./src
RUN npm run build

# ---- runner: serves dist/ and passes /api and /mesh on to the backend ----
FROM node AS runner
WORKDIR /app
COPY package.json package-lock.json ./
RUN npm ci --omit=dev --no-audit --no-fund && npm cache clean --force
COPY server.js https.js ./
COPY --from=build /src/dist ./dist
ENV NODE_ENV=production PORT=3000
EXPOSE 3000
CMD ["node", "server.js"]
