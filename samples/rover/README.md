# Rover

A four-wheeled vehicle (front-wheel steering, rear-wheel drive) driven by the UGV application of [CogniPilot Cerebri](https://github.com/CogniPilot/cerebri), open source for Zephyr (`app/b3rb`, for NXP's B3RB). You can drive it from the browser with buttons, keys or a VR headset's controllers, and it also follows the figure-eight line on the floor by itself.
The control runs in the Zephyr application (one node, on Renode's Cortex-M33). It receives the sensor values from the Backend's physics (MuJoCo) and sends signals to the steering servo and the drive motor. The commands reach it over Ethernet, from a control server that runs in a Linux container of its own. The vehicle moves by the friction between its wheels and the floor.

```
Backend [motion of the vehicle → IMU 500 Hz] ─ sim_frontend (sensor API) ─→ zros_drivers ─────────────┐
Backend [rear axle → encoder 100 Hz] ───────── sim_frontend (sensor API) ─→ Cerebri's wheel odometry ─┤
Browser (panel.js) ─ WebSocket ─→ control server (control/)                                           │
  ←─ UDP over Ethernet ─→ driver.c (receiver channels, course) ─→ Cerebri's RC input and trajectory ──┤
                                                                                                      ↓
  Cerebri: position and heading estimation → manual: speed and steering angle of the sticks / auto: those that follow the trajectory → PWM
  → steering servo and DC motor in the Backend → differential → rear wheels → the vehicle moves
```

## Starting

At the root of the repository:

```bash
git submodule update --init                    # only the first time: fetches Cerebri and others into modules/
PROJECT_DIR=samples/rover docker compose --profile build up
```

In another terminal, the control server (it can be started and stopped on its own):

```bash
docker compose -f samples/rover/docker-compose.yaml up
```

- The first build needs a network connection: it fetches the Python packages that generate the control laws from PyPI into `app/.cyecca-python/`.
- For about 3 seconds after the start, the IMU is calibrated. Drive after that.
- Add `--build` at the end once after the viewer's source has changed. Stop with Ctrl+C.
- To drive from another device, over a VPN, set [`HOST_ADDR_HTTP` in `.env`](../../README.md#opening-from-another-device-vpn): the control server reads the same file. For a device on the same Wi-Fi, a headset without a cable included, set [`HOST_ADDR_HTTPS`](../../README.md#connecting-by-wi-fi) there.

## Driving

Open http://localhost:3000/ and use the buttons at the bottom of the screen or the keys.

| Key | Motion |
|---|---|
| W / S | Forward / back (0.8 m/s, while held) |
| A / D | Steer the front wheels left / right (0.35 rad, while held; press together with W or S) |
| C | Follow the course (press once; one lap takes about 22 seconds and ends where it began) |
| Space | Stop |

The course is a figure eight that **starts from the position and heading at the moment you press the key** (straight ahead, around to the left, through the crossing, around to the right). To follow the line on the floor, press "Reset to start" in the panel on the right and then C. The deviation from the line is about 5 cm at most. Pressing W, S, A or D on the way returns to manual driving. The floor is 5 m square with a 6 cm high wall around the edge.

When no command comes for 0.5 s (the control server is gone), the rover stops, also on the course.

### With a headset's controllers

In VR/AR (see the [README](../../README.md#viewing-in-vrar)), press **Controllers: you** on the panel at your hand. The controllers then drive the rover until you press it again (**Controllers: rover**) or leave the headset. The further a stick is pushed, the faster the rover goes and the more it steers, finer near the middle.

| Controller | Motion |
|---|---|
| Left stick, up and down | Forward / back (up to 0.8 m/s) |
| Right stick, left and right | Steer (up to 0.35 rad) |
| A / B | Follow the course / stop |

The left controller's buttons keep their meaning in the viewer. While a hand points at the panel, its stick scrolls the panel and does not drive.

### The control server's interface

A client connects to `ws://localhost:3002/ws` and sends the held keys and the headset's controllers as the browser has them (see `control/remote_control.py`). `http://localhost:3002/api/rover` says where the rover is and what it does. ZenSim publishes the rover's UDP port at `127.0.0.1:5010` of this computer (`NODE_UDP_PORTS`), and the control server sends there (`ROVER`). The packets are described in `app/src/driver.c`.

## Open-source software used

These are git submodules in `modules/`. **Their source is not modified.**

| Repository | What is used | License |
|---|---|---|
| [CogniPilot/cerebri](https://github.com/CogniPilot/cerebri) | The control itself (`app/b3rb`), PWM output, RC input, wheel odometry, the list of topics | Apache-2.0 |
| [CogniPilot/cyecca](https://github.com/CogniPilot/cyecca) | The equations of the control laws and the estimation. CasADi generates C from them during the build | Apache-2.0 |
| [CogniPilot/zros](https://github.com/CogniPilot/zros) | Topics between threads | Apache-2.0 |
| [CogniPilot/zros_drivers](https://github.com/CogniPilot/zros_drivers) | Reading and calibrating the IMU | Apache-2.0 |
| [CogniPilot/synapse_pb](https://github.com/CogniPilot/synapse_pb) | Message types | Apache-2.0 |
| [zephyrproject-rtos/nanopb](https://github.com/zephyrproject-rtos/nanopb) | Protocol Buffers | zlib |

Only what surrounds the source differs from upstream:

- The build entry is `modules/cerebri_zephyr/` (shared with the drone sample). The splash screen, the LEDs, recording to an SD card, sending and receiving over Ethernet and the shell's `topic` command are not built.
- The gains of the automatic driving are raised in `app/prj.conf`. With upstream's Kconfig defaults (0.1), the vehicle strayed up to 0.6 m from the line.
- `app/src/heading_wrap.c`: in upstream's automatic driving, once the estimated heading passes ±180°, its difference from the course's heading is off by a full turn and the vehicle leaves the course. At link time this goes in front of the error function `se2_error` and keeps the difference within ±180°.

## Structure

| Path | Contents |
|---|---|
| `machine/rover.solidcraft` | The SolidCraft design (body, wheels, steering knuckles, drive gear, IMU board, floor and course line) |
| `machine/urdf/rover/` | The URDF and STL files exported from it |
| `machine/phy_model.yaml` | The servo's and motor's specifications, friction. The body is `type: dynamic`, the wheels and steering knuckles are `type: jointed`, and the rear wheels are on a differential gear |
| `machine/io_model.yaml` | The sensors and their rates |
| `machine/panel.js` | The panel in the browser: the buttons and their keys |
| `docker-compose.yaml`, `control/` | The control server: `server.py` (what each key, stick and button does), `link.py` (UDP to the rover), `remote_control.py` (reads the browser's keys and controllers) |
| `app/prj.conf` | Cerebri's settings (wheel radius, wheelbase, gains) |
| `app/src/driver.c` | Driving: receives the control commands by UDP, turns them into the receiver's channel values, answers with the rover's position, and passes the course of the automatic driving to Cerebri (upstream, a computer connected over Ethernet does that) |
| `app/src/encoder_radians.c` | Converts the encoder's unit: Zephyr's sensor API uses degrees, Cerebri uses radians like the B3RB's driver |
| `app/src/course.c` | The course: turns the figure eight into the seven quintic Bézier curves that Cerebri receives |
| `app/boards/mps2_an521_cpu0.overlay` | The servo, motor and sensors with the Backend's device IDs, the limits of driving by hand and the speed of the course. The PWM values are those of the B3RB's board |

## Changing it

- What the keys, sticks and buttons do, driving speed, steering angle: `by_hand()`, `FULL_SPEED` and `FULL_STEER` in `control/server.py`. Then `docker compose -f samples/rover/docker-compose.yaml restart`. The buttons on the screen: `machine/panel.js`. Reload the page.
- Limits of the speed and the steering angle, size and speed of the course: `driver` in `app/boards/mps2_an521_cpu0.overlay`. Rebuild. If you change the course's size, change the line on the floor too (user parameter `course_r`).
- How strongly it follows the line: `CONFIG_CEREBRI_B3RB_GAIN_*` in `app/prj.conf`.
- Motor power, friction with the floor: `machine/phy_model.yaml`.
- The vehicle's shape: edit `rover.solidcraft` and export the URDF to `machine/urdf/rover/` (with `mimic` enabled, after setting the joints back to 0). If you change the wheel radius `wheel_r` or the wheelbase `wheel_base`, change `app/prj.conf` too.
