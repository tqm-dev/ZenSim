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

"""ZenSim simulator backend (FastAPI): serves the scene and streams the motion of its moving parts.

A machine is a folder with its phy_model.yaml (SIM_MODEL): `model.urdf` names the URDF as
SolidCraft exports it and, for several nodes, `model.nodes` how to make
the part of each (expand_nodes.py), in memory at start: the expanded model is
what it serves and moves (machine.py). Viewers do not read the URDF. It turns the URDF into
a scene of objects: one per moving link (with the fixed links below it) and one per ground
link (a link no moving joint carries). A viewer (sim_viewer/, served by its own container)
draws each object's meshes once and places the moving objects where the stream says.

Physics: MuJoCo (physics_mujoco.py) steps a world of the scene in a thread of its own, by
phy_model.yaml's world.mujoco.timestep. How it treats each part of the URDF is phy_model.yaml's
(physics_config.py): the ground parts are fixed colliders; a kinematic part is placed by
its joint, which a device of the Sim Frontend moves or which follows a position target
at a limited speed (nothing moves it on its own), or follows another joint (URDF mimic: a
rack its pinion, a gear the one that drives it); a dynamic part is free, moved by gravity,
contacts and the propellers on it; a jointed part turns or slides on its joint as forces make it. The stream reads the bodies back from the
physics world.

Items (phy_model.yaml `items`): the workpieces the machine handles, each kind a model of
its own (a URDF of one rigid part, items.py), copied as dynamic bodies (gravity and contacts
move them) as many as are dropped, up to its `max`.

Devices (abstract_device, sim_frontend_api.yaml): each frontend (a node on Renode) connects
to one WebSocket endpoint, starts a session for the devices it declares by their ids and sends
their inputs; the session lasts as long as the connection. While a session holds a device, it
moves its part (phy_model.yaml's `actuator`s) and the part takes no targets.

API (JSON, metres / radians, model frame: Z up; OpenAPI docs at /docs):
  GET  /api/scene            the scene, read once:
                               {"units": "m", "up": "z",
                                "objects": [{"id", "dynamic",
                                             "visuals":    [{"link", "joint", "geometry",
                                                             "color": [r, g, b, a], "srt"}],
                                             "collisions": [{"link", "joint", "geometry", "srt"}]}],
                                "joints": [{name, type, lower, upper, child, velocity,
                                            mimic, group}],
                                "items": {kind: {"label", "visuals", "collisions", "max",
                                                 "size", "mass"}},
                                "panel": the URL of the project's own panel, or null,
                                "name": the machine (the URDF's robot),
                                "physics_hz", "max_substeps"}       (the state's "physics")
                             items: each kind's shapes, in the item's frame (the stream places
                             each item)
                             group: the node of a joint (model.nodes), else null
                             mimic: {joint, multiplier, offset} of a joint that follows another
                             (URDF <mimic>: value = joint's × multiplier + offset), else null;
                             it takes no target
                             A shape's srt places it in its object (its scale is the mesh's).
                             geometry: {"mesh": url} | {"box": [x, y, z]}
                                       | {"cylinder": [radius, length]} (along Z) | {"sphere": r}
                             The scene has no object poses: they come over the WebSocket.
  GET  /mesh/<file>          a mesh (STL) of the scene
  GET  /mesh/items/<kind>/<file>  a mesh (STL) of a kind of items
  GET  /mesh/display/<file>  one of them simplified for drawing: what the scene's visuals name (display_meshes.py)
  GET  /urdf/<file>          the expanded URDF (and its meshes), for other tools
  GET  /api/nodes            {"count"}: how many Zephyr nodes the machine has
                             (sim_frontend/renode/run_nodes.sh asks)
  GET  /api/panel.js         the project's own panel in the viewer: panel.js of the machine's folder (docs/panel.md)
  GET  /api/state            one state message
  WS   /api/ws               WebSocket. On connecting, the server sends the model
                             coordinates of the ground objects once (the client keeps them):
                               {"type": "static", "bodies": {id: {"s", "r", "t"}}}
                             then a state message every frame, for the moving objects:
                               {"type": "state", "t", "joints": {name: value},
                                "bodies": {link: {"s": [sx, sy, sz],        scale
                                                  "r": [qx, qy, qz, qw],    rotation
                                                  "t": [x, y, z]}},         translation
                                "items": {kind: [{"s", "r", "t"}, ...]},    each item
                                "physics": {"substeps", "ms_per_step"},     below
                                "switches": {name: on},
                                "lamps": {name: lit}}                     (lamps.py)
                             in world (model) coordinates; and at first and at each change
                               {"type": "host", "power_saving": the setting | null}  (host_power.py)
                             The client may send:
                               {"type": "joints", "targets": {"<joint>": target, ...}}
                               {"type": "items", "kind", "drop": count}  or
                               {"type": "items", "kind" (optional: all), "clear": true}
                               {"type": "physics", "substeps": n}
                               {"type": "switch", "name", "on": true | false}
                               {"type": "bodies", "reset": true}
                             and gets {"type": "error", "error"} back when one is refused.
                             physics: substeps: how many MuJoCo steps each physics step
                             (scene "physics_hz" of them a second) is split into, from 1 to
                             scene "max_substeps"; every client sees the change, and the next
                             start has 1 again.
                             ms_per_step: the time a physics step took lately
                             switch: hold a switch of the machine on, or let
                             it go. It is on while any client holds it; what a client holds is
                             let go when its connection ends. The backend turns the GPIO input
                             it is wired to on and off (switches.py, io_model.yaml `switches`)
                             bodies: put the parts that forces move (scene "dynamic_parts": the
                             names of the dynamic ones and of the free jointed ones on the
                             ground) back where they started, at rest
  GET  /api/switches         {name: on}
  GET  /api/sensors          {name: {"on", "count"}}: the sensors that watch the items (sensors.py,
                             io_model.yaml `sensors` of type contact or proximity); count: how
                             many times each went on
  POST /api/switches/{name}  {"on": true | false}: as the switch message, held until let go here
  POST /api/joints           {"<joint>": target, ...}: move there and hold (refused for a
                             joint a device of a frontend session moves and a joint that
                             follows another)
  GET  /api/mjcf             a snapshot of the physics model as MJCF, for MuJoCo's viewer
                             (python -m mujoco.viewer --mjcf=<file>);
                             its keyframe "now" holds where everything is at the request
                             (physics_mujoco.Physics.mjcf). A machine with magnets: needs
                             the plugin of physics/magnets_plugin (its install.sh);
                             ?magnets=false leaves their force out
  GET  /api/stats            simulated time, steps, and the time a step takes (drive + physics)
  POST /api/items            {"kind", "count": n, "seed": optional}: drop n items of a kind
                             (phy_model.yaml items.<kind>.drop), at most its `max` -> {"items": total}
  DELETE /api/items          take the items away (?kind=: of one kind)
  POST /api/bodies/reset     as the bodies message

  The trace of the items' motion (item_trace.py; io_model.yaml `trace` has the defaults):
  POST /api/trace            {"rate", "parts", "turn_deg", "seconds"}, all optional: record from
                             now on until stopped, or for `seconds` of simulated time (drops the
                             recording before)
  POST /api/trace/stop       stop recording; what was recorded stays
  GET  /api/trace            {"on", "seconds", "of", "items", "bytes", "full", "started",
                             "settings"}, or null
  GET  /api/trace/report     what turned the items at the watched parts (?turn_deg=, ?part=, repeated,
                             in place of the recording's)
  GET  /api/trace/lifts      for a program or an AI: position and rotation of each item the machine
                             lifted, from the lift on, with an explanation of itself (trace.lift)
  GET  /api/trace/replay     what happened from ?t0= to ?t1= (s of the recording, 10 s at most) at
                             ?fps=: the joints, the moving parts and the items, to show it again
  GET  /api/trace/items/{n}  where item n of the recording went: {"item", "t", "p"}
  GET  /api/trace/samples.csv, /api/trace/contacts.csv   the recording itself

  The Sim Frontend I/F (sim_frontend_api.yaml):
  WS    /abstract_device/ws              one connection for each Zephyr node: JSON messages with "type"
                                         (from the frontend also several in one, an array).
                                         From the frontend: session (first), stepper, pwm, gpio_output,
                                         sync;
                                         to it: session, hall, gpio_input, imu, optical_flow, magnetometer, position, encoder, error,
                                         session_closed, keepalive, sync
  GET   /abstract_device                 the nodes, each with its devices (for checking)
  GET   /abstract_device/{node}/{device_id}
                                         a device's state, a controller's with its channels' (for checking)

  The backend's test API for the dummy sensors (io_model.yaml `sensors` of type hall or gpio_input):
  POST /api/dummy_sensors/{node}/{device_id}/{channel}
                                         {"active": true | false}: the sensor on that pin senses (or
                                         not); its node gets a hall message (a GPIO
                                         input: a gpio_input message)

Settings (environment):
  SIM_MODEL       the machine's phy_model.yaml (required): its URDF, how each part is
                  treated, the actuators that move them, the items. The io_model.yaml next to it
                  (optional) has the sensors, inputs, outputs, switches, lamps and the display
  RATE            stream frames per second (30)
  MAX_LINEAR, MAX_ANGULAR
                  caps on the URDF joint velocity, m/s (0.05) and rad/s (3): the URDF
                  default when the model sets none (10) is too fast to watch
  KEEPALIVE_MS    the keepalive interval of the frontends' WebSocket (2000)
  RENODE_CLOCK    host:port of Renode's external control server, where the frontend's nodes run: their
                  time is the simulated time (renode_clock.py). Unset: none
Run: uvicorn main:app --host 0.0.0.0 --port 8000
"""

import asyncio
import json
import os
import sys
import threading
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Annotated, Literal

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.middleware.gzip import GZipMiddleware
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from pydantic import BaseModel, ConfigDict, Field, TypeAdapter, ValidationError, model_validator

from physics.geometry import srt_matrix
from device_emulation.address import Address
from device_emulation.devices import DeviceError, DeviceHub
from display_meshes import DisplayMeshes
from host_power import HostPower
from machine import Machine
from physics_config import ConfigError
from sim import MAX_SUBSTEPS, Sim
from device_emulation.motion_sensors import MotionSensorArray
from device_emulation.renode_clock import RenodeClock
from device_emulation.sensors import SensorArray
from device_emulation.lamps import LampPanel
from device_emulation.switches import SwitchError, SwitchPanel
from physics.items import ItemModel
from physics import item_trace, magnets
from physics.physics_mujoco import Physics, dynamic_bodies, jointed_parts

RATE = float(os.environ.get("RATE", "30"))
if not os.environ.get("SIM_MODEL"):
    sys.exit("error: set SIM_MODEL to the machine's phy_model.yaml")
SIM_MODEL = Path(os.environ["SIM_MODEL"])
KEEPALIVE_MS = int(os.environ.get("KEEPALIVE_MS", "2000"))
RENODE_CLOCK = os.environ.get("RENODE_CLOCK")

try:
    MACHINE = Machine(SIM_MODEL, float(os.environ.get("MAX_LINEAR", "0.05")), float(os.environ.get("MAX_ANGULAR", "3")))
except (ConfigError, OSError) as e:
    sys.exit(f"error: {e}")
for line in MACHINE.report:
    print(line, flush=True)
URDF_PATH, URDF_DIR = MACHINE.urdf_path, MACHINE.urdf_dir
URDF_TEXT = MACHINE.urdf_text()
model, SCENE, STATIC_POSES, CONFIG, IO = MACHINE.model, MACHINE.scene, MACHINE.static_poses, MACHINE.config, MACHINE.io
PHYSICS_HZ = 1 / CONFIG.world["mujoco"]["timestep"]
for w in CONFIG.warnings:
    print(f"warning: {SIM_MODEL.name}: {w}", flush=True)
for w in IO.warnings:
    print(f"warning: {IO.path.name}: {w}", flush=True)
for j in SCENE["joints"]:
    j["group"] = MACHINE.nodes.group(j["name"])
ITEMS = {}  # kind -> items.ItemModel
for _kind, _its in CONFIG.items.items():
    try:
        ITEMS[_kind] = ItemModel(_kind, _its["urdf"])
    except (OSError, ValueError) as e:
        sys.exit(f"error: {SIM_MODEL.name}: items.{_kind}: {e}")
    print(ITEMS[_kind].describe(), flush=True)
SCENE["items"] = {k: m.scene({**CONFIG.items[k], "label": IO.display["labels"][k]}) for k, m in ITEMS.items()}
SCENE["name"] = MACHINE.name
SCENE["physics_hz"] = PHYSICS_HZ
SCENE["max_substeps"] = MAX_SUBSTEPS
SCENE["dynamic_parts"] = [oid for oid, s in CONFIG.parts.items() if s["type"] == "dynamic"
                          or s["type"] == "jointed" and not s["held"] and s["carrier"] is None]


try:
    physics = Physics(SCENE, STATIC_POSES, model.body_poses({}), URDF_DIR, CONFIG.parts, CONFIG.world, dt=1 / PHYSICS_HZ,
                      dynamic=dynamic_bodies(model, CONFIG.parts),
                      jointed=jointed_parts(model, CONFIG.parts, CONFIG.actuators))
except ValueError as e:
    sys.exit(f"error: {SIM_MODEL.name}: {e}")
print(f"physics ({SIM_MODEL.name}: {CONFIG.summary()}): {physics.describe()}", flush=True)
if CONFIG.magnets:  # before Sim, which builds the model again with the items
    if not magnets.installed():
        sys.exit(f"error: {SIM_MODEL.name}: magnets: MuJoCo has no plugin {magnets.PLUGIN}: build the image again (docker "
                 "compose build sim-backend), or on the host run sim_backend/physics/magnets_plugin/install.sh")
    _zero = {**STATIC_POSES, **model.body_poses({})}
    physics.mesh_dirs.update({m.mesh_prefix: m.dir for m in ITEMS.values()})
    try:
        physics.set_magnets(magnets.build(SCENE["objects"], {k: srt_matrix(v) for k, v in _zero.items()},
                                          ITEMS, CONFIG.items, lambda url: physics._mesh(url), CONFIG.magnets))
    except ValueError as e:
        sys.exit(f"error: {SIM_MODEL.name}: {e}")
    print(physics.magnets.describe(), flush=True)
devices = DeviceHub(CONFIG.actuators, IO.sensors, IO.outputs, IO.zephyr_nodes, keepalive_ms=KEEPALIVE_MS)
switches = SwitchPanel(IO.switches, devices.set_gpio)
lamps = LampPanel(IO.lamps, devices.gpio_output)
PANEL = SIM_MODEL.parent / "panel.js"  # the project's own panel in the viewer (docs/panel.md)
SCENE["panel"] = "/api/panel.js" if PANEL.is_file() else None
sensors = SensorArray(IO.item_sensors, physics, devices.set_gpio)
motion_sensors = MotionSensorArray(IO.sensors, model, physics, CONFIG.world["gravity"],
                                   CONFIG.world["mujoco"]["magnetic"], devices.sample)
_clock = None
if RENODE_CLOCK:
    _host, _, _port = RENODE_CLOCK.rpartition(":")
    if not _host or not _port.isdigit():
        sys.exit(f"error: RENODE_CLOCK must be host:port, not {RENODE_CLOCK!r}")
    _clock = RenodeClock((_host, int(_port)))
try:
    sim = Sim(model, physics, devices, ITEMS, CONFIG.items, _clock, switches, sensors, motion_sensors, lamps)
except ValueError as e:
    sys.exit(f"error: {SIM_MODEL.name}: {e}")
if CONFIG.surfaces:  # the belts: their drive joints' axes, in the world at the joints' zero
    _zero = model.body_poses({})
    _surfaces = {}
    for _oid, _sf in CONFIG.surfaces.items():
        _joint = model.by_name[_sf["joint"]]
        _axis = [sum(srt_matrix(_zero[_joint.child])[r][c] * _joint.axis[c] for c in range(3)) for r in range(3)]
        _surfaces[_oid] = {**_sf, "axis": _axis}
    try:
        physics.set_surfaces(_surfaces)
    except ValueError as e:
        sys.exit(f"error: {SIM_MODEL.name}: {e}")
    print("belts: " + ", ".join(f"{o} <- {s['joint']} (r {s['radius'] * 1000:g} mm)" for o, s in CONFIG.surfaces.items()),
          flush=True)
print("devices: " + (", ".join(f"{d} ({a['type']}) -> {a['part']}" for d, a in CONFIG.actuators.items()) or "none"),
      flush=True)
print("sensors: " + (", ".join([f"{n} ({s['type']}) {s['part']} -> {s['gpio_input']}" for n, s in IO.item_sensors.items()]
                               + [f"{s['name']} ({s['type']}) {s['part']} = {d}" for d, s in IO.sensors.items() if s["part"]])
                     or "none"), flush=True)
print("gpio inputs: " + (", ".join(f"{n} = {d}" for (_, n), d in IO.gpio_inputs.items()) or "none"), flush=True)
print("switches: " + (", ".join(f"{n} -> {s['gpio_input']}" for n, s in IO.switches.items()) or "none"), flush=True)
print("lamps: " + (", ".join(f"{n} <- {s['gpio_output']}" for n, s in IO.lamps.items()) or "none"), flush=True)
print("outputs: " + (", ".join(f"{d} ({o['type']})" + (f" on {o['part']}" if o["part"] else "") for d, o in IO.outputs.items())
                     or "none"), flush=True)


def mesh_path(url):
    """The file of a mesh of the scene (/mesh/<file>, /mesh/items/<kind>/<file>), or None: another URL."""
    kind, _, name = url.removeprefix("/mesh/items/").partition("/") if url.startswith("/mesh/items/") \
        else (None, "", url.removeprefix("/mesh/"))
    path = (ITEMS[kind].dir if kind else URDF_DIR) / name
    return path if path.is_file() else None


def versioned_meshes(node):
    """A copy of the scene whose mesh URLs carry the file's modification time (?v=): a browser
    may keep using a cached STL, even on a forced reload, so a changed file needs a new URL."""
    if isinstance(node, list):
        return [versioned_meshes(v) for v in node]
    if not isinstance(node, dict):
        return node
    out = {k: versioned_meshes(v) for k, v in node.items()}
    url = node.get("mesh")
    if isinstance(url, str) and url.startswith("/mesh/") and (path := mesh_path(url)):
        out["mesh"] = f"{url}?v={path.stat().st_mtime_ns}"
    return out


TRACE_NODES = item_trace.node_frames(SCENE["objects"], STATIC_POSES, MACHINE.nodes.group, srt_matrix)
try:
    DISPLAY = DisplayMeshes(SCENE, mesh_path, IO.display["tolerance"], os.environ.get("MESH_CACHE"))
except ModuleNotFoundError as e:
    sys.exit(f"error: no Python module {e.name}: build the image again (docker compose build sim-backend), or on the "
             "host install sim_backend/requirements.txt")
print(DISPLAY.describe(), flush=True)
SCENE_JSON = json.dumps(versioned_meshes(DISPLAY.scene), separators=(",", ":"))
STATIC_JSON = json.dumps({"type": "static", "bodies": STATIC_POSES}, separators=(",", ":"))


@asynccontextmanager
async def lifespan(app):
    stop = threading.Event()
    thread = threading.Thread(target=sim.run, args=(1 / PHYSICS_HZ, stop), daemon=True)
    thread.start()
    print(f"serving {MACHINE.name} ({URDF_PATH}{', nodes expanded' if MACHINE.nodes.count > 1 else ''}): "
          f"{len(model.moving)} moving joints", flush=True)
    yield
    devices.close_all("shutdown")
    stop.set()
    thread.join(timeout=1)


app = FastAPI(title="ZenSim simulator backend", lifespan=lifespan)
# the STL meshes shrink to about 30 % (37 MB to about 11 MB): matters on a phone's link
app.add_middleware(GZipMiddleware, minimum_size=1024, compresslevel=5)
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["GET", "POST", "DELETE"],
                   allow_headers=["Content-Type"])


@app.get("/api/nodes", summary="How many nodes the machine has")
def get_nodes():
    return {"count": max(IO.zephyr_nodes)}


def json_response(text):
    return Response(text, media_type="application/json")


def file_in(folder, name, suffixes):
    """A file directly in `folder` (no subfolders, no hidden files) with one of `suffixes`."""
    path = folder / name
    if "/" in name or "\\" in name or name.startswith(".") or path.suffix.lower() not in suffixes or not path.is_file():
        raise HTTPException(404, "not found")
    return path


# ---- files ----
@app.get("/mesh/{name}", summary="A mesh (STL) of the scene")
def mesh(name: str):
    return FileResponse(file_in(URDF_DIR, name, {".stl"}), media_type="model/stl")


@app.get("/api/panel.js", summary="The project's own panel, a module for the viewer")
def panel():
    if not PANEL.is_file():
        raise HTTPException(404, "not found")
    return FileResponse(PANEL, media_type="text/javascript", headers={"Cache-Control": "no-cache"})


@app.get("/mesh/display/{name}", summary="A mesh (STL) simplified for drawing")
def display_mesh(name: str):
    if name not in DISPLAY.files:
        raise HTTPException(404, "not found")
    return Response(DISPLAY.files[name], media_type="model/stl")


@app.get("/mesh/items/{kind}/{name}", summary="A mesh (STL) of a kind of items")
def item_mesh(kind: str, name: str):
    if kind not in ITEMS:
        raise HTTPException(404, "not found")
    return FileResponse(file_in(ITEMS[kind].dir, name, {".stl"}), media_type="model/stl")


@app.get("/urdf/{name}", summary="The URDF the backend uses (nodes expanded) and its meshes, for other tools")
def urdf(name: str):
    if name == URDF_PATH.name:
        return Response(URDF_TEXT, media_type="application/xml")
    return FileResponse(file_in(URDF_DIR, name, {".stl"}), media_type="model/stl")


@app.get("/api/mjcf", summary="A snapshot of the physics model as MJCF, with a keyframe 'now'")
def mjcf(magnets: bool = True):
    with sim.lock:
        text = physics.mjcf(MACHINE.name, magnets)
    return Response(text, media_type="application/xml",
                    headers={"Content-Disposition": f'attachment; filename="{MACHINE.name}.xml"'})


# ---- scene and state ----
@app.get("/api/scene", summary="The scene: objects, their meshes, colours and placement, and the joints")
def scene():
    return json_response(SCENE_JSON)


@app.get("/api/state", summary="The current state (same as a WebSocket state message)")
def state():
    return json_response(sim.snapshot)


@app.get("/api/stats", summary="Simulated time, steps, and the time a physics step takes")
def stats():
    return sim.stats()


@app.post("/api/joints", summary="Move joints to targets and hold")
def set_joints(targets: dict[str, float]):
    try:
        sim.set_targets(targets)
    except ValueError as e:
        raise HTTPException(400, str(e))
    return {"ok": True}


# ---- the switches (switches.py) ----
class SwitchSet(BaseModel):
    model_config = ConfigDict(extra="forbid")
    on: bool


@app.get("/api/switches", summary="The machine's switches: which are on")
def get_switches():
    return switches.states()


@app.post("/api/switches/{name}", summary="Hold a switch on, or let it go")
def set_switch(name: str, req: SwitchSet):
    try:
        return {"name": name, "on": switches.set(name, req.on, "http")}
    except SwitchError as e:
        raise HTTPException(404, str(e))


@app.get("/api/sensors", summary="The sensors that watch the items: which are on, and how often they went on")
def get_sensors():
    return sensors.states()


# ---- the items ----
class ItemDrop(BaseModel):
    model_config = ConfigDict(extra="forbid")
    kind: str
    count: int = Field(ge=1)
    seed: int | None = None


@app.post("/api/items", summary="Drop items of a kind (phy_model.yaml items.<kind>.drop)")
def drop_items(req: ItemDrop):
    try:
        return {"items": sim.drop_items(req.kind, req.count, req.seed)}
    except ValueError as e:
        raise HTTPException(400, str(e))


@app.delete("/api/items", summary="Take the items away (all, or those of one kind)")
def clear_items(kind: str | None = None):
    try:
        sim.clear_items(kind)
    except ValueError as e:
        raise HTTPException(400, str(e))
    return {"items": 0}


@app.post("/api/bodies/reset", summary="Put the parts that forces move back where they started, at rest")
def reset_bodies():
    sim.reset_bodies()
    return {"ok": True}


# ---- the trace of the items' motion ----
class TraceStart(BaseModel):
    model_config = ConfigDict(extra="forbid")
    seconds: float | None = Field(default=None, gt=0)
    rate: float | None = Field(default=None, gt=0, le=PHYSICS_HZ)
    parts: list[str] | None = None
    turn_deg: float | None = Field(default=None, gt=0)


_trace_lock = threading.Lock()
_trace_made = (None, None)   # a stopped recorder and its Recording: made once, asked for often


def trace_copy():
    global _trace_made
    with _trace_lock:
        with sim.lock:
            recorder = sim.recorder
            if recorder is None:
                raise HTTPException(404, "nothing recorded yet (POST /api/trace)")
            if _trace_made[0] is recorder:
                return _trace_made[1]
            copied, stopped = recorder.copy(), not recorder.on
        recording = item_trace.Recording(*copied)
        _trace_made = (recorder, recording) if stopped else (None, None)
        return recording


@app.post("/api/trace", summary="Record the items' motion and contacts from now on")
def trace_start(req: TraceStart | None = None):
    settings = {"seconds": None, **IO.trace, **(req.model_dump(exclude_none=True) if req else {})}
    try:
        recorder = item_trace.Recorder(physics, TRACE_NODES, settings,
                                       {k: {"label": IO.display["labels"][k], "size": list(m.size)}
                                        for k, m in ITEMS.items()})
    except ValueError as e:
        raise HTTPException(400, str(e))
    with sim.lock:
        sim.recorder = recorder
        return recorder.status()


@app.post("/api/trace/stop", summary="Stop recording (what was recorded stays)")
def trace_stop():
    with sim.lock:
        if sim.recorder is None:
            raise HTTPException(404, "nothing recorded yet (POST /api/trace)")
        sim.recorder.stop()
        return sim.recorder.status()


@app.get("/api/trace", summary="How far the recording is (null: none)")
def trace_status():
    with sim.lock:
        return sim.recorder.status() if sim.recorder else None


@app.get("/api/trace/report", summary="What turned the items at the watched parts")
def trace_report(turn_deg: Annotated[float | None, Query(gt=0)] = None,
                 part: Annotated[list[str] | None, Query()] = None):
    return item_trace.analyse(trace_copy(), turn_deg, part)


@app.get("/api/trace/lifts", summary="For a program or an AI: how the items moved from their lift on")
def trace_lifts():
    try:
        text = item_trace.lifts_json(item_trace.lifts(trace_copy()))
    except ValueError as e:
        raise HTTPException(400, str(e))
    return Response(text, media_type="application/json",
                    headers={"Content-Disposition": f'attachment; filename="{MACHINE.name}-lifts.json"'})


@app.get("/api/trace/replay", summary="What happened in a time of the recording, frame by frame")
def trace_replay(t0: Annotated[float, Query(ge=0)], t1: Annotated[float, Query(ge=0)],
                 fps: Annotated[float, Query(gt=0, le=100)] = 50):
    if not t0 <= t1 <= t0 + 10:
        raise HTTPException(400, "t1 must be t0 or later, by 10 s at most")
    return json_response(json.dumps(trace_copy().replay(t0, t1, fps, model.body_poses), separators=(",", ":")))


@app.get("/api/trace/items/{n}", summary="Where an item of the recording went")
def trace_item(n: int):
    recording = trace_copy()
    if not 0 <= n < len(recording.items):
        raise HTTPException(404, f"no item {n} in the recording")
    return recording.path(n)


@app.get("/api/trace/{what}.csv", summary="The recording as CSV")
def trace_csv(what: Literal["samples", "contacts"]):
    return StreamingResponse(trace_copy().csv(what), media_type="text/csv",
                             headers={"Content-Disposition": f'attachment; filename="trace-{what}.csv"'})


# ---- WebSocket ----
def handle_command(msg, page):
    """Apply a message of the client `page` (its connection); raises ValueError when it is refused."""
    if not isinstance(msg, dict):
        raise ValueError("expected a JSON object")
    kind = msg.get("type")
    if kind == "joints":
        targets = msg.get("targets") or {}
        if not isinstance(targets, dict):
            raise ValueError("targets must be an object")
        sim.set_targets({name: float(q) for name, q in targets.items()})
    elif kind == "items":
        if msg.get("clear"):
            sim.clear_items(msg.get("kind"))
        else:
            sim.drop_items(msg.get("kind"), msg.get("drop"), msg.get("seed"))
    elif kind == "physics":
        sim.set_substeps(msg.get("substeps"))
    elif kind == "bodies":
        if msg.get("reset") is not True:
            raise ValueError("bodies: give reset: true")
        sim.reset_bodies()
    elif kind == "switch":
        switches.set(msg.get("name"), msg.get("on"), page)
    else:
        raise ValueError(f"unknown message type: {kind}")


host_power = HostPower()


@app.websocket("/api/ws")
async def ws_endpoint_sim_viewer(ws: WebSocket):
    await ws.accept()
    await ws.send_text(STATIC_JSON)  # the ground objects, once

    async def send_states():
        period = 1.0 / RATE
        told = ...  # nothing yet
        while True:
            if host_power.saving != told:
                told = host_power.saving
                await ws.send_text(json.dumps({"type": "host", "power_saving": told}))
            await ws.send_text(sim.snapshot)
            await asyncio.sleep(period)

    sender = asyncio.create_task(send_states())
    try:
        while True:
            text = await ws.receive_text()
            try:
                handle_command(json.loads(text), ws)
            except (ValueError, TypeError) as e:
                await ws.send_text(json.dumps({"type": "error", "error": str(e)}))
    except WebSocketDisconnect:
        pass
    finally:
        sender.cancel()
        switches.release_all(ws)


# ---- The Sim Frontend I/F (abstract_device: sim_frontend_api.yaml) ----
class Message(BaseModel):
    model_config = ConfigDict(extra="forbid")


class DeclaredChannel(Message):
    channel: int = Field(ge=0)
    type: Literal["stepper", "servo", "esc", "motor", "hall", "gpio_input", "gpio_output"]


class DeclaredController(Message):
    device_id: int = Field(ge=0)
    type: Literal["gpio", "pwm", "stepper"]
    channels: list[DeclaredChannel] = Field(min_length=1)


class DeclaredSensor(Message):
    device_id: int = Field(ge=0)
    type: Literal["pressure", "imu", "optical_flow", "magnetometer", "position", "encoder"]


class SessionMessage(Message):
    type: Literal["session"]
    node: int = Field(ge=1)
    devices: list[Annotated[DeclaredController | DeclaredSensor, Field(discriminator="type")]] = Field(min_length=1)


class StepInput(Message):
    count: int = Field(ge=0, le=(1 << 32) - 1)
    interval_ns: int = Field(ge=0)


class StepperMessage(Message):
    type: Literal["stepper"]
    device_id: int = Field(ge=0)
    channel: int = Field(ge=0)
    enabled: bool | None = None
    direction: Literal["positive", "negative"] | None = None
    microstep: Literal[1, 2, 4, 8, 16, 32, 64, 128, 256] | None = None
    step: StepInput | None = None

    @model_validator(mode="after")
    def not_empty(self):
        if not self.model_fields_set - {"type", "device_id", "channel"}:
            raise ValueError("give at least one input")
        return self


class GpioOutputMessage(Message):
    type: Literal["gpio_output"]
    device_id: int = Field(ge=0)
    channel: int = Field(ge=0)
    active: bool


class PwmMessage(Message):
    type: Literal["pwm"]
    device_id: int = Field(ge=0)
    channel: int = Field(ge=0)
    period_ns: int = Field(ge=1)
    pulse_ns: int = Field(ge=0)


class SyncMessage(Message):
    type: Literal["sync"]
    ref: int | str


FrontendMessage = Annotated[SessionMessage | StepperMessage | GpioOutputMessage | PwmMessage | SyncMessage,
                            Field(discriminator="type")]
FRONTEND_MESSAGE = TypeAdapter(FrontendMessage)
FRONTEND_MESSAGES = TypeAdapter(list[FrontendMessage])  # several in one WebSocket message


def message_error(e):
    """A ValidationError, short: where and what."""
    return "; ".join(f"{'.'.join(map(str, err['loc'][1:])) or 'message'}: {err['msg']}" for err in e.errors())


def device_error(e):
    return JSONResponse({"detail": e.detail}, status_code=e.status)


@app.websocket("/abstract_device/ws")
async def ws_endpoint_abstract_device(ws: WebSocket):
    """One Zephyr node: its session lasts as long as the connection (sim_frontend_api.yaml)."""
    await ws.accept()
    loop = asyncio.get_running_loop()
    queue = asyncio.Queue()

    def outbox(msg):  # from any thread: the hub calls it under its lock
        loop.call_soon_threadsafe(queue.put_nowait, msg)

    async def send_all():
        """The session's messages in order; a keepalive when there is nothing for a while."""
        while True:
            try:
                msg = await asyncio.wait_for(queue.get(), devices.keepalive_ms / 1000)
            except TimeoutError:
                msg = {"type": "keepalive"}
            await ws.send_text(json.dumps(msg, separators=(",", ":")))
            if msg["type"] == "session_closed":
                await ws.close(1000, msg["reason"])
                return

    async def refuse(detail):
        await ws.send_text(json.dumps({"type": "error", "detail": detail}))
        await ws.close(1008)

    sid = None
    sender = None
    try:
        try:
            first = FRONTEND_MESSAGE.validate_json(await ws.receive_text())
        except ValidationError as e:
            return await refuse(message_error(e))
        if not isinstance(first, SessionMessage):
            return await refuse(f"start with a session message, not {first.type}")
        try:
            sid = devices.start_session(first.node, [(d.device_id, d.type, [(c.channel, c.type) for c in d.channels]
                                                      if isinstance(d, DeclaredController) else None)
                                                     for d in first.devices], outbox)
        except DeviceError as e:
            return await refuse(e.detail)
        sender = asyncio.create_task(send_all())
        while True:
            text = await ws.receive_text()
            try:
                msgs = (FRONTEND_MESSAGES.validate_json(text) if text.startswith("[")
                        else [FRONTEND_MESSAGE.validate_json(text)])
            except ValidationError as e:
                outbox({"type": "error", "detail": message_error(e)})
                continue
            for msg in msgs:
                if isinstance(msg, SyncMessage):
                    outbox({"type": "sync", "ref": msg.ref})
                elif isinstance(msg, SessionMessage):
                    outbox({"type": "error", "detail": "one session per connection: connect again"})
                else:
                    inputs = msg.model_dump(exclude_unset=True, exclude={"type", "device_id", "channel"})
                    try:
                        devices.apply(first.node, sid, msg.device_id, msg.channel, msg.type, inputs)
                    except DeviceError as e:
                        outbox({"type": "error", "device_id": msg.device_id, "channel": msg.channel, "detail": e.detail})
    except (WebSocketDisconnect, RuntimeError):
        pass  # gone, or closed by send_all (session_closed)
    finally:
        if sid is not None:
            devices.end_session(first.node, sid)
        if sender is not None:
            if sender.done():
                if not sender.cancelled():
                    sender.exception()  # retrieved: a send to a connection that is gone
            else:
                sender.cancel()


@app.get("/abstract_device", summary="The nodes, each with its devices (for checking)")
def list_devices():
    return devices.info()


@app.get("/abstract_device/{node}/{device_id}", summary="A device's state (for checking)")
def device_state(node: int, device_id: int):
    try:
        return devices.state(node, device_id, sim.values)
    except DeviceError as e:
        return device_error(e)


class DummySensor(BaseModel):
    model_config = ConfigDict(extra="forbid")
    active: bool


@app.post("/api/dummy_sensors/{node}/{device_id}/{channel}", summary="Make a dummy sensor sense (the backend's test API)")
def set_dummy_sensor(node: int, device_id: int, channel: int, req: DummySensor):
    try:
        return devices.set_dummy(Address(node, device_id, channel), req.active)
    except DeviceError as e:
        return device_error(e)
