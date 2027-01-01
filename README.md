# ZenSim

ZenSim (**Z**ephyr **E**mbedded **N**ode **Sim**ulator) runs [Zephyr RTOS](https://www.zephyrproject.org/) on multiple [Renode](https://antmicro.com/platforms/renode/) nodes, without the real hardware.  
The 3D models are created with 3D CAD software such as [SolidCraft](https://solidcraft.io/).

> [!NOTE]
> ZenSim is still under development, and we are looking for contributors. Issues and pull requests are welcome.

## Sample projects

<table>
  <tr>
    <th>Design (<a href="https://solidcraft.io/">SolidCraft</a>)</th>
    <th>Simulation (ZenSim)</th>
  </tr>
  <tr>
    <td colspan="2"><b><a href="samples/pinball/README.md">Pinball</a></b>: The flippers go up while their buttons are pressed, and the bumpers score points.</td>
  </tr>
  <tr>
    <td width="50%"><img src="docs/images/solidcraft_pinball.png" alt="The pinball design in SolidCraft"></td>
    <td width="50%"><img src="docs/images/zensim_pinball.gif" alt="The pinball sample running in ZenSim"></td>
  </tr>
  <tr>
    <td colspan="2"><b><a href="samples/drone/README.md">Drone</a></b>: Four drones take off, fly a plan without hitting each other and land, under <a href="https://github.com/CogniPilot/cerebri">CogniPilot Cerebri</a>'s flight control (played at 2× speed).</td>
  </tr>
  <tr>
    <td width="50%"><img src="docs/images/solidcraft_drone.png" alt="The drone design in SolidCraft"></td>
    <td width="50%"><img src="docs/images/zensim_drone.gif" alt="The drone sample running in ZenSim: four drones flying at once"></td>
  </tr>
  <tr>
    <td colspan="2"><b><a href="samples/rover/README.md">Rover</a></b>: Follows the figure-eight course by itself, then is driven by hand, under <a href="https://github.com/CogniPilot/cerebri">CogniPilot Cerebri</a>'s vehicle control (played at 1.5× speed).</td>
  </tr>
  <tr>
    <td width="50%"><img src="docs/images/solidcraft_rover.png" alt="The rover design in SolidCraft"></td>
    <td width="50%"><img src="docs/images/zensim_rover.gif" alt="The rover sample running in ZenSim"></td>
  </tr>
</table>

| `Samples` | Contents | Nodes | Details |
|---|---|---|---|
| `pinball` (default) | A simple pinball machine (switches in the browser and contact sensors on the bumpers → GPIO inputs → servo flippers, score and a lamp on a GPIO output) | 1 | [README](samples/pinball/README.md) |
| `drone` | Four quadrotor drones, a node each ([CogniPilot](https://cognipilot.com/) Cerebri, open-source flight control for Zephyr: IMU, magnetometer, position and distance → flight control → ESCs). Commands over Ethernet from one control server in a container of its own (keys, a headset's controllers, a simple autopilot that flies all at once and keeps them apart). Uses submodules | 4 | [README](samples/drone/README.md) |
| `rover` | A four-wheeled vehicle ([CogniPilot](https://cognipilot.com/) Cerebri for UGVs: IMU and wheel encoder → manual driving and an automatic figure-eight course → steering servo and DC motor). Commands over Ethernet from a control server, as with the drone (keys, a headset's controllers). Uses submodules | 1 | [README](samples/rover/README.md) |

## Architecture

The application layer (App) and the common API layer (API) are the same code on the real device and in the simulator. The two differ from the device drivers down.

<p align="center">
  <img src="docs/zensim_architecture_overview.svg" alt="Architecture overview: below the shared App and API, the real device is on the left and the simulator on the right. The real device is Zephyr on MCU ×N (device drivers) and the parts. The simulator has three blocks side by side: Zephyr on Renode ×N (Cortex-M33, with sim_frontend and the fake drivers), the Backend (sim_backend, MuJoCo physics, URDF+STL 3D model) and the Viewer (Node.js). sim_frontend (WS client) and sim_backend (FastAPI) are connected by a WebSocket, and the Backend's simulation time advances Renode's virtual time (Clock). sim_backend and the browser are connected by HTTP / WebSocket, and the 3D model is exported from Solid Craft. The same 3D model is 3D-printed to build the real machine">
</p>

- Real device: device drivers (step-dir, PWM, sensors, ...) operate the real parts (motors, servos, sensors). The project decides the type and number of boards.
- Simulator: Zephyr runs on Renode's Cortex-M33 (mps2-an521); the project decides the number of nodes. Fake drivers sit below the API, and `sim_frontend` sends their values to the Backend (`sim_backend`, FastAPI) over a WebSocket. The Backend moves the parts with a physics engine (MuJoCo) and the 3D model (URDF+STL). Zephyr's time follows the Backend's simulation time: for each physics step, Renode's External Control API advances the virtual time by the same amount. The 3D models are exported from SolidCraft.
- The browser (WebGL) gets its page from the Viewer (Node.js) and talks to the Backend over HTTP / WebSocket.

### Binding devices to nodes

Each device of the machine (motor, sensor, ...) has an id, numbered across the whole machine. A node declares the ids of the devices it runs, and the Backend binds them to the node's connection.

The Backend does not need to know the node's address: the connection stands for the node. A device is bound to one connection at a time; when a second one declares it, the first is closed.

The application and the Backend share no code or settings, only this interface ([`sim_frontend_api.yaml`](sim_backend/device_emulation/sim_frontend_api.yaml)): the build reads no file of the machine.

Where a node gets its ids from depends on the applications:

| | Same application on all nodes | An application for each node |
|---|---|---|
| For | Copies of the same part of a machine (the `drone` sample) | Nodes that do different work |
| Device ids | The devicetree has those of node 1. A node adds `device-id-offset` × (`n` − 1) | Each application's devicetree has its own |

#### The same application on all nodes (`device-id-offset`)

<p align="center">
  <img src="docs/nodes_and_devices.svg" alt="Binding devices to nodes: node n has the IP address 192.0.2.n, and its device ids are those in the devicetree + offset × (n − 1): with an offset of 100, 0, 1, 2 for node 1 and 100, 101, 102 for node 2. It declares them in the session message of its own WebSocket. The Backend binds the devices to that session">
</p>

1. **The node works out its device ids.** All nodes run the same build, and its devicetree has the device ids of node 1 (`device-id` in the `zen,sim-backend` node). A node gets its number `n` from the end of its IP address (`192.0.2.<n>`), and from it its own ids:

   device id = id in the devicetree + offset × (`n` − 1)

   The offset is `device-id-offset` in the devicetree (100 in the samples), the same as `device_id_offset` in `phy_model.yaml`. It is only the distance between the ids of two nodes: a node may have any number of devices up to that. A device marked `master-node-only`, such as one that the whole machine shares, is on node 1 only.

2. **The node declares them.** Every node opens one WebSocket to the same address of the Backend (`/abstract_device/ws`). Its first message, `session`, lists the ids and types of its devices.
3. **The Backend binds them to the connection.** It checks the ids and types against `phy_model.yaml` and `io_model.yaml`. From then on, a sensor's values go only to the connection that has the sensor. When the connection ends, its devices are free again.

How to write the machine for this is in [`docs/phy_model.md`](docs/phy_model.md#modelnodes).

#### An application for each node

For nodes that do different work, such as one for the motors and one for the sensors. Every node has a MAC address of its own, which tells the nodes apart, and runs its own build.

<p align="center">
  <img src="docs/nodes_and_devices_by_app.svg" alt="Binding devices to nodes with an application each: node 1 runs App 1, whose devicetree has the device ids 0, 1, 2, and node 2 runs App 2, whose devicetree has 3, 4. The nodes have different MAC addresses. Each declares its ids in the session message of its own WebSocket, and the Backend binds the devices to that session">
</p>

1. **The devicetree has the node's own device ids.** `device-id` is the id in the Backend as it is, without an offset. Give each device to one application only, and leave out `device-id-offset`. In each application's configuration:

   ```
   # The IP address from the MAC address: 192.0.2.<last byte>
   CONFIG_ZEN_SIM_FRONTEND_IPV4_FROM_MAC=y
   # The device ids as the devicetree has them
   CONFIG_ZEN_SIM_FRONTEND_NODE_INDEX=0
   ```

2. **The node declares them**, and 3. **the Backend binds them to the connection**, as above.

In `phy_model.yaml` and `io_model.yaml`, write the id of every device, without `model.nodes`.

The applications are folders in the project's `app/`, without a `CMakeLists.txt` above them. `--profile build` builds each one. `app/scripts/run_nodes.sh` says which node runs which:

```bash
# Node 1 (MAC address 02:00:5e:00:53:01) runs app/motors, node 2 (...:02) app/sensors
exec /sim_frontend/renode/run_nodes.sh motors,sensors
```

| Path | Contents |
|---|---|
| `sim_frontend/` | The Sim Frontend library (a Zephyr module): hooks into the fake drivers, and the WebSocket to the Backend |
| `sim_frontend/renode-sim-builder/`, `renode-sim/` | The container that builds the Zephyr application, and the one that runs it on Renode |
| `sim_frontend/renode/` | The Renode board definition and the scripts that build the applications and start the nodes |
| `sim_backend/` | The Backend (FastAPI, physics): `physics/` (physics), `device_emulation/` (device emulation, with the interface specification `sim_frontend_api.yaml`), and at the top level what both of them use |
| `sim_viewer/` | The viewer (Node.js + React Three Fiber) |
| `modules/` | External Zephyr modules used by the samples (git submodules), and the code that loads them |
| `docs/` | The diagrams and how to write [`phy_model.yaml`](docs/phy_model.md), [`io_model.yaml`](docs/io_model.md) and [`panel.js`](docs/panel.md) |
| `scripts/export_urdf.py` | Exports a project's SolidCraft designs to URDF and STL, with the settings in its `machine/urdf_export.toml` |
| `samples/` | The sample projects. Each has `machine/` (the machine folder: `phy_model.yaml` (physics), `io_model.yaml` (sensors, buttons, lamps, display), `panel.js` (the project's own panel in the viewer), the SolidCraft design and the URDF), `app/` (the Zephyr application) and `VERSION` (the version of the whole project: the 3D models and settings as well as the application). They are listed under "Sample projects" above |

Nothing specific to one device goes into the Backend, the viewer or `sim_frontend`: it belongs in the project's machine folder (`machine/`) and Zephyr application (`app/`).

## Getting started

All services are in `docker-compose.yaml`.

```bash
# Only the first time, for projects that use external modules (see the table above)
$ git submodule update --init

# Build the application, then start → http://localhost:3000/ (API: http://localhost:8000/docs)
$ docker compose --profile build up

# Start without building the application (when it is already built)
$ docker compose up

# Build only
$ docker compose run --rm renode-sim-builder

# Apply changes to the code, phy_model.yaml, io_model.yaml or the URDF
$ docker compose restart sim-backend

# Export the URDF and STL files from the saved SolidCraft design (on the host, needs solidcraft-cli)
$ scripts/export_urdf.py samples/<project-name>

# Choose a project by the path of its folder (the default is samples/pinball). Use the same PROJECT_DIR with the other commands too
$ PROJECT_DIR=samples/<project-name> docker compose --profile build up
```

### When the simulation is slow

Desktops usually save power by default (the profile "balanced"). The CPU's clock then stays low while ZenSim runs, and the simulation can fall behind real time, which makes the controls respond late. The viewer says so when it finds such a setting on the computer that runs ZenSim (Linux). There, not in a container:

```bash
$ powerprofilesctl set performance   # or the power mode in the desktop's settings
$ powerprofilesctl set balanced      # back again
```

## Opening from another device (VPN)

By default the viewer answers only on this computer (`localhost`). To open it from other devices too, over a VPN such as Tailscale or WireGuard, write this computer's IPv4 address there in `.env`, next to `docker-compose.yaml` (git ignores the file), and start as usual:

```bash
HOST_ADDR_HTTP=<this computer's address in the VPN>
```

The viewer is then at `http://<HOST_ADDR_HTTP>:3000/`, and still at `localhost`. Without the file, it is at `localhost` only. The address must exist when the containers start: connect the VPN first.

There is no login: whoever reaches the address can operate the simulation, and Docker's published ports are not subject to `ufw`. Limit the access in the VPN, and do not use an address that is open to the internet. VR/AR does not work this way, as browsers allow it only at `localhost` or over https: see [Connecting by Wi-Fi](#connecting-by-wi-fi).

## Viewing in VR/AR

The simulation can be viewed in VR/AR (WebXR) in its real size: you can walk around it. Connect the headset by USB or Wi-Fi, then press **Enter VR** in its browser, or **Enter AR** to see the room behind the model.

Only Meta Quest headsets are supported at present (tested on Quest 2).

### Connecting by USB

The headset needs developer mode, and the PC needs `adb` (Android SDK Platform-Tools). Nothing is opened to the network.

1. Turn on developer mode on the headset (in the Meta Horizon phone app).
2. Start as usual (`docker compose up`), and in another terminal run:

   ```bash
   $ sim_viewer/quest_usb.sh
   ```

3. Connect the headset by USB, and the first time allow USB debugging in the headset. The viewer opens in its browser, again each time it is connected.

### Connecting by Wi-Fi

No cable, `adb` or developer mode is needed. The headset and the PC must be in the same network.

1. Write the PC's IPv4 address in that network in `.env`, next to `docker-compose.yaml` (with a wrong one, the start lists those there are):

   ```bash
   HOST_ADDR_HTTPS=<this computer's address in the Wi-Fi network>
   ```

2. Start with the profile `https` (add `--build` the first time). Start a sample's control server after writing `.env` too.

   ```bash
   $ docker compose --profile https up
   ```

3. Open `https://<HOST_ADDR_HTTPS>:3443/` in the headset's browser. The certificate is the PC's own, made at the first start, so the browser warns once: go on with **Advanced**. The start prints the certificate's fingerprint, to compare.

If the PC has a firewall, allow TCP port 3443 (`HTTPS_PORT`) from that network. A new address needs a new `HOST_ADDR_HTTPS`, and the browser warns again.

There is no login: anyone in the network can open the viewer and operate the simulation. Use it only in a network that you trust, not in a public one.

### Controllers

A project can let the controllers drive its machine instead (the drone and the rover: **Controllers: you** on their panel).

| Controller | Action |
|---|---|
| Left thumbstick | Move forward, back, left and right |
| Right thumbstick, left and right | Turn |
| Right thumbstick, up and down, while pointing at a panel | Scroll it |
| Hold the right grip button, right thumbstick up and down | Go up and down |
| A or X | Put the model back in front of you |
| Point at the panels with the other hand, and pull the trigger | Press a button, move a slider and so on, as with the mouse |
| Menu button (☰, on the left controller) | Show the panels at the left hand (they are there at first), or hide them |
| B | Show the panels at the right hand, or hide them |

The panels are those of the page: the side panel, the switches and the messages. Downloads are left out. To leave, press **Exit** on them.

The drone sample in VR, seen from the headset and flown with its controllers:

<p align="center">
  <img src="docs/images/zensim_drone_vr.gif" alt="The drone sample in VR on a Meta Quest: four drones in their real size, and the panels at the hand">
</p>

## License

Copyright (C) 2026 Takuma Hayashi

ZenSim and its sample projects, their 3D models included, are licensed under the GNU Affero General Public License, version 3 or (at your option) any later version (`AGPL-3.0-or-later`): see [LICENSE](LICENSE). The git submodules in `modules/`, and the parts marked in the files themselves, are under their own licenses. The airframe of the drone sample's 3D model is made from that of [CogniPilot RDD2](https://github.com/CogniPilot/rdd2) (Copyright 2023 CogniPilot Foundation, Apache-2.0: [samples/drone/machine/LICENSE.rdd2](samples/drone/machine/LICENSE.rdd2)).
