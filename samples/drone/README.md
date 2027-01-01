# Drone

Four quadrotor drones, each flown by the quadrotor application (`app/rdd2`) of [CogniPilot Cerebri](https://github.com/CogniPilot/cerebri), open-source flight control for Zephyr. You fly them from the browser with buttons, keys or a VR headset's controllers, or let a simple autopilot fly all at once without collisions.
The flight control runs in the Zephyr application (a node for each drone, on Renode's Cortex-M33). It receives the sensor values from the Backend's physics (MuJoCo) and sends signals to the ESCs of its drone's four motors. The commands reach it over Ethernet (Renode has no Wi-Fi), from one control server for all, in a Linux container of its own.

```
Backend [motion of the airframe → IMU 500 Hz] ─ sim_frontend (sensor API) ─→ zros_drivers (reads at 200 Hz) ─┐
Backend [position, distance, magnetic field 50 Hz] ─ sim_frontend ─→ position_sensors.c (position, field) ─┤
Browser (panel.js) ─ WebSocket, HTTP ─→ control server (control/)                                             │
  ←─ UDP over Ethernet ─→ pilot.c (receiver channels) ─ input ─→ Cerebri's RC input ──────────────────────────┤
                                                                                                              ↓
  Cerebri: attitude and position estimation → velocity mode → position → attitude → rate control → motor mixing → PWM
  → ESCs in the Backend → propeller thrust and reaction torque → the airframe moves
```

## Starting

At the root of the repository:

```bash
git submodule update --init                    # only the first time: fetches Cerebri and others into modules/
PROJECT_DIR=samples/drone docker compose --profile build up
```

In another terminal, the control server (it can be started and stopped on its own):

```bash
docker compose -f samples/drone/docker-compose.yaml up
```

- The first build needs a network connection: it fetches the Python packages that generate the control laws from PyPI into `app/.cyecca-python/`.
- For about 3 seconds after the start, the IMU is calibrated. Take off after that.
- Add `--build` at the end once after the viewer's source has changed. Stop with Ctrl+C.

- To fly from another device, over a VPN, set [`HOST_ADDR_HTTP` in `.env`](../../README.md#opening-from-another-device-vpn): the control server reads the same file. If you open the viewer by a name instead of the address, set `VIEWER_ORIGINS` as well (e.g. `http://<name>:3000`, with commas between several). For a device on the same Wi-Fi, a headset without a cable included, set [`HOST_ADDR_HTTPS`](../../README.md#connecting-by-wi-fi) there.

## Flying

Open http://localhost:3000/ and use the buttons at the bottom of the screen or the keys. Press **Take off** and **Land** once; the others act only while held. Directions are as seen from the nose (the orange mark).

| Key | Motion |
|---|---|
| T / L | Take off (climbs to 1 m and stops) / land |
| W / S / A / D | Forward / back / left / right (1 m/s) |
| Q / E | Turn left / turn right |
| R / F | Up / down (height 0.3 to 5 m) |

With nothing pressed, Cerebri holds the height and position. When you stop moving, the drone returns to and stops at the point given by the time you held the key × the speed (at 1 m/s it overshoots by about 0.7 m and comes back). The floor is 8 m square. Outside it the height and velocity cannot be measured, and the drone continues on its estimated velocity alone, so its position slowly drifts. "Reset to start" in the panel on the right puts it back at the center of the floor (pressed in flight, it stops the motors).

When no command comes for 0.5 s (the control server or the page is gone), the drone holds its place.

### With a headset's controllers

In VR/AR (see the [README](../../README.md#viewing-in-vrar)), press **Controllers: you** on the panel at your hand. The controllers then fly the drone until you press it again (**Controllers: drone**) or leave the headset. The further a stick is pushed, the faster the drone goes, finer near the middle.

The sticks are those of a drone's radio, in mode 1 at first. **Sticks: mode 1** on the panel changes to mode 2 and back (for all pages, until the control server starts again; `STICK_MODE=2` starts it in mode 2).

| Controller | Mode 1 | Mode 2 |
|---|---|---|
| Left stick, up and down | Forward and back (up to 1 m/s) | Up and down (up to 0.6 m/s) |
| Left stick, left and right | Turn (up to 57°/s) | Turn |
| Right stick, up and down | Up and down (up to 0.6 m/s) | Forward and back (up to 1 m/s) |
| Right stick, left and right | Left and right (up to 1 m/s) | Left and right |
| A / B | Take off / land | Take off / land |

The left controller's buttons keep their meaning in the viewer. While a hand points at the panel, its stick scrolls the panel and does not fly.

### Autopilot

**Fly the plan** flies the plan under **Plan**, **Stop** ends it and the drones hold their places. All drones fly at once. At first the plan sends each to the place of the one opposite and back (with one drone: a square of 1 m). Flying one by hand ends its part; the others go on. Other programs can use the same API (to try it: http://localhost:3001/docs):

```bash
# The same steps for all; for one drone only, .../api/autopilot?drone=2
curl -X POST localhost:3001/api/autopilot -H 'Content-Type: application/json' -d '{"steps": [
  {"do": "takeoff"}, {"do": "move", "forward": 1, "up": 0.5, "speed": 0.5}, {"do": "turn", "left": 90},
  {"do": "wait", "seconds": 2}, {"do": "land"}]}'
# Each its own
curl -X POST localhost:3001/api/autopilot -H 'Content-Type: application/json' -d '{"drones": {
  "1": [{"do": "takeoff"}, {"do": "go", "x": 1.5, "y": 1.5}, {"do": "land"}],
  "3": [{"do": "takeoff"}, {"do": "go", "x": -1.5, "y": -1.5}, {"do": "land"}]}}'
curl localhost:3001/api/autopilot              # what each does: idle, running, done, stopped or failed, and the step
curl -X DELETE localhost:3001/api/autopilot    # stop
curl localhost:3001/api/drones                 # where the drones are
```

| Step | Settings |
|---|---|
| `takeoff`, `land` | None |
| `move` | `forward`, `left`, `up` [m] (negative: the other way), in the heading at the start of the step; `speed` [m/s] (default 0.5, up to 1) |
| `go` | `x`, `y` [m]: a place in the room (the middle of the floor is 0, 0), at the height and in the heading of now; `speed` as for `move` |
| `turn` | `left` [°] (negative: right); `speed` [°/s] (default 45, up to 57) |
| `wait` | `seconds`, of the simulation |

It goes by the position that the drone sends back, so the distances are right when the simulation runs slower than real time.

**Keeping apart**: each step starts when all the drones are through the one before. On the way they keep 1.2 m between their centres (`APART` in `control/airspace.py`; the propellers touch at 0.79 m) and fly round each other, at any height. A drone on the ground or flown by hand is flown round as well. Where there is no way through, or another drone stands where one is to go, the step fails after a while and the drone holds its place. Drones flown by hand are not kept apart.

### Several drones

`places` in `machine/phy_model.yaml` has a line for each drone, eight at the most: where it stands. After a change, restart `sim-backend` and `renode-sim`; no build is needed. Each drone is flown by a node of its own, all with the same program. One control server is for all of them.

**Drone: 1** on the panel changes which drone the keys and the controllers fly: the next one, and after the last **all**. The others hold their places. With the API:

```bash
curl -X POST localhost:3001/api/target -H 'Content-Type: application/json' -d '{"drone": 2}'   # null: all
```

### The control server's interface

By hand, a client connects to `ws://localhost:3001/ws` and sends the held keys and the headset's controllers as the browser has them, at least every 0.5 s: `{"keys": ["KeyW"], "inputSources": [...]}`, with the names and numbers of WebXR (see `control/remote_control.py`). What each does is decided in `control/server.py`. Pages of other addresses than the viewer's are refused (`VIEWER_ORIGINS`).

ZenSim publishes the drones' UDP ports at `127.0.0.1:5010` of this computer and those after it (`NODE_UDP_PORTS`), and the control server sends there (`DRONE`: the first). The packets are described in `app/src/pilot.c`.

## Open-source software used

These are git submodules in `modules/`. **Their source is not modified.**

| Repository | What is used | License |
|---|---|---|
| [CogniPilot/cerebri](https://github.com/CogniPilot/cerebri) | The flight control itself (`app/rdd2`), PWM output, RC input, the list of topics | Apache-2.0 |
| [CogniPilot/cyecca](https://github.com/CogniPilot/cyecca) | The control laws and the attitude and position estimation. CasADi generates C from them during the build | Apache-2.0 |
| [CogniPilot/zros](https://github.com/CogniPilot/zros) | Topics between threads | Apache-2.0 |
| [CogniPilot/zros_drivers](https://github.com/CogniPilot/zros_drivers) | Reading and calibrating the IMU | Apache-2.0 |
| [CogniPilot/synapse_pb](https://github.com/CogniPilot/synapse_pb) | Message types | Apache-2.0 |
| [zephyrproject-rtos/nanopb](https://github.com/zephyrproject-rtos/nanopb) | Protocol Buffers | zlib |

The airframe's 3D model is from [CogniPilot/rdd2](https://github.com/CogniPilot/rdd2) (`rdd2_description/meshes`, Copyright 2023 CogniPilot Foundation, Apache-2.0: [machine/LICENSE.rdd2](machine/LICENSE.rdd2)), the drone that `app/rdd2` is written for. Its meshes were rebuilt as solids in SolidCraft: finely detailed plastic parts with fewer facets, the propeller blades from sections of the mesh. The battery, the power board, the IMU, the flow sensor and the floor are not from there.

Only what surrounds the submodules' source differs from upstream:

- Build entry: this version of Zephyr cannot read the CMake files of Cerebri and zros as external modules as they are (they need poetry, and `depends` in `module.yml` is empty), so `modules/cerebri_zephyr/` (shared with the rover sample) loads the upstream folders `lib`, `drivers` and `zros`.
- Not built: recording to an SD card, sending and receiving over Ethernet, the shell's `topic` command (it does not fit this version of Zephyr's shell API), and from `app/rdd2` the splash screen, the LEDs and the log-linear control (`log_linear_*.c`).
- The airframe's weight, the motors' layout and coefficients and the gains are set through upstream's Kconfig options in `app/prj.conf`. The gains are those of upstream's real vehicle `mr_vmu_tropic`, except the yaw rate gain, which is the Kconfig default (with the real vehicle's value, turns overshot).

## Structure

| Path | Contents |
|---|---|
| `machine/drone_rdd2.solidcraft` | The SolidCraft design (the RDD2 airframe and propellers, battery, IMU and flow sensor, floor) |
| `machine/urdf/drone/` | The URDF and STL files exported from it |
| `machine/phy_model.yaml` | How many drones and where, the motors' speed, the propellers' thrust, the earth's magnetic field. The airframe is `type: dynamic` (a freely moving part) |
| `machine/io_model.yaml` | The sensors and their rates |
| `machine/panel.js` | The panel in the browser: the buttons and their keys, and the autopilot's plan |
| `docker-compose.yaml`, `control/` | The control server: `server.py` (what each key, stick and button does, the API), `autopilot.py`, `airspace.py` (keeps the drones apart), `link.py` (UDP to a drone), `remote_control.py` (reads the browser's keys and controllers) |
| `app/prj.conf` | Cerebri's settings (airframe values, gains) |
| `app/src/pilot.c` | Piloting: receives the control commands by UDP, turns them into the receiver's channel values and answers with the drone's position. The climb to the take-off height, the limits of height and speed, holding the place without commands and the stop after landing are here too |
| `app/src/position_sensors.c` | Passes the magnetic field and the position to Cerebri. Cerebri is made to receive its position over Ethernet from cameras in the room: the simulated position sensor stands for them, the same frame for all the drones. The height is from the distance sensor |
| `app/boards/mps2_an521_cpu0.overlay` | The ESCs and sensors with the Backend's device IDs, the take-off height and the highest speeds |
| `app/scripts/gen_drone.py` | Generates the ESCs' pulse widths and maximum speed from `phy_model.yaml` at build time |

## Changing it

- Take-off height, height limit, highest speeds: `pilot` in `app/boards/mps2_an521_cpu0.overlay`. Rebuild. The speeds of the full axes are `FULL` in `control/server.py`.
- What the keys, sticks and buttons do: `by_hand()` in `control/server.py`. Then `docker compose -f samples/drone/docker-compose.yaml restart`. The buttons on the screen: `machine/panel.js`. Reload the page.
- How height and position are held, attitude gains: `CONFIG_CEREBRI_RDD2_*` in `app/prj.conf`.
- Motor power, air drag: `machine/phy_model.yaml`. If you change the airframe's weight or the thrust, also change `THRUST_TRIM`, `THRUST_DELTA` (weight [mN]), `MOTOR_CT` and `MOTOR_CM` in `app/prj.conf`.
- The airframe's shape: edit `drone_rdd2.solidcraft`, set the joints back to 0, save, and run `scripts/export_urdf.py samples/drone`. It exports with the settings in `machine/urdf_export.toml`; the export in SolidCraft's window has no `chord` setting, and its STL files are very large. If you move the motors, also change `MOTOR_L_MM` in `app/prj.conf`.
