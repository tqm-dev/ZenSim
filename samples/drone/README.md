# Drone

A quadrotor drone flown by the quadrotor application (`app/rdd2`) of [CogniPilot Cerebri](https://github.com/CogniPilot/cerebri), open-source flight control for Zephyr. Buttons in the browser make it take off, land and move.
The flight control runs in the Zephyr application (one node, on Renode's Cortex-M33). It receives the sensor values from the Backend's physics (MuJoCo) and sends signals to the ESCs of the four motors.

```
Backend [motion of the airframe → IMU 500 Hz] ─ sim_frontend (sensor API) ─→ zros_drivers (reads at 200 Hz) ─┐
Backend [distance, ground velocity, magnetic field 50 Hz] ─ sim_frontend ─→ position_sensors.c (position, field) ─┤
Browser buttons ─ GPIO ─→ pilot.c (receiver channels) ─ input ─→ Cerebri's RC input ──────────────────────────┤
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

- The first build needs a network connection: it fetches the Python packages that generate the control laws from PyPI into `app/.cyecca-python/`.
- For about 3 seconds after the start, the IMU is calibrated. Take off after that.
- Add `--build` at the end once after the viewer's source has changed. Stop with Ctrl+C.

## Flying

Open http://localhost:3000/ and use the buttons at the bottom of the screen or the keys. Press **Take off** and **Land** once; the others act only while held. Directions are as seen from the nose (the orange mark).

| Key | Motion |
|---|---|
| T / L | Take off (climbs to 1 m and stops) / land |
| W / S / A / D | Forward / back / left / right (1 m/s) |
| Q / E | Turn left / turn right |
| R / F | Up / down (height 0.3 to 5 m) |

With nothing pressed, Cerebri holds the height and position. When you stop moving, the drone returns to and stops at the point given by the time you held the key × the speed (at 1 m/s it overshoots by about 0.7 m and comes back). The floor is 8 m square. Outside it the height and velocity cannot be measured, and the drone continues on its estimated velocity alone, so its position slowly drifts. "Reset to start" in the panel on the right puts it back at the center of the floor (pressed in flight, it stops the motors).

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

Only what surrounds the source differs from upstream:

- Build entry: this version of Zephyr cannot read the CMake files of Cerebri and zros as external modules as they are (they need poetry, and `depends` in `module.yml` is empty), so `modules/cerebri_zephyr/` (shared with the rover sample) loads the upstream folders `lib`, `drivers` and `zros`.
- Not built: recording to an SD card, sending and receiving over Ethernet, the shell's `topic` command (it does not fit this version of Zephyr's shell API), and from `app/rdd2` the splash screen, the LEDs and the log-linear control (`log_linear_*.c`).
- The airframe's weight, the motors' layout and coefficients and the gains are set through upstream's Kconfig options in `app/prj.conf`. The gains are those of upstream's real vehicle `mr_vmu_tropic`, except the yaw rate gain, which is the Kconfig default (with the real vehicle's value, turns overshot).

## Structure

| Path | Contents |
|---|---|
| `machine/drone.solidcraft` | The SolidCraft design (airframe, propellers, IMU and flow sensor boards, floor) |
| `machine/urdf/drone/` | The URDF and STL files exported from it |
| `machine/phy_model.yaml` | The motors' speed, the propellers' thrust, the earth's magnetic field. The airframe is `type: dynamic` (a freely moving part) |
| `machine/io_model.yaml` | The sensors and their rates, the buttons |
| `app/prj.conf` | Cerebri's settings (airframe values, gains) |
| `app/src/pilot.c` | Piloting: turns the buttons into the receiver's channel values. The climb to the take-off height, the height limit and the stop after landing are here too |
| `app/src/position_sensors.c` | Passes the magnetic field and the position to Cerebri. Cerebri is made to receive its position over Ethernet from cameras in the room; instead, this gives the height from the distance sensor and a position integrated from the optical flow's velocity |
| `app/boards/mps2_an521_cpu0.overlay` | The ESCs, sensors and buttons with the Backend's device IDs, the take-off height and the speeds |
| `app/scripts/gen_drone.py` | Generates the ESCs' pulse widths and maximum speed from `phy_model.yaml` at build time |

## Changing it

- Take-off height, speed of motion, height limit: `pilot` in `app/boards/mps2_an521_cpu0.overlay`. Rebuild.
- How height and position are held, attitude gains: `CONFIG_CEREBRI_RDD2_*` in `app/prj.conf`.
- Motor power, air drag: `machine/phy_model.yaml`. If you change the airframe's weight or the thrust, also change `THRUST_TRIM`, `THRUST_DELTA` (weight [mN]), `MOTOR_CT` and `MOTOR_CM` in `app/prj.conf`.
- The airframe's shape: edit `drone.solidcraft` and export the URDF to `machine/urdf/drone/` (after setting the joints back to 0). The motors' positions are the user parameter `arm_len` (also change `MOTOR_L_MM` in `app/prj.conf`).
