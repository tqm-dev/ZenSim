# Simple pinball

Two flippers at the lower end of a board tilted by 8° go up while you hold their buttons. Hit the ball back so that it does not drain. Hitting the three bumpers at the far end scores points (100 for the center one, 50 for the left and right ones).
The buttons are in the browser and reach the Zephyr application (one node, on Renode's Cortex-M33) as GPIO inputs. The application receives them as interrupts and moves the flippers' servos by PWM.
The contact sensors on the bumpers arrive as GPIO inputs too, and the application keeps the score. Each time it goes up, the application lights the score lamp in the browser for 0.5 s by a GPIO output.

```
Browser ─ switch operation → Backend [switch → GPIO input ON/OFF] → sim_frontend → GPIO (gpio-emul)
  → interrupt → application → PWM → servos in the Backend → flippers

Ball hits a bumper → Backend [sensor decision → GPIO input ON/OFF] → sim_frontend → GPIO → interrupt → application adds the points
  → GPIO output → sim_frontend → Backend [GPIO output → lamp] → score lamp in the browser
```

## Starting

At the root of the repository:

```bash
docker compose --profile build up
```

Add `--build` at the end once after the viewer's source has changed. Stop with Ctrl+C.
This is the default project, so `PROJECT_DIR` is not needed (if you have chosen another one with `export PROJECT_DIR=...`, add `PROJECT_DIR=samples/pinball`).

## Playing

1. Open http://localhost:3000/.
2. Under "Ball" in the panel on the right, set the number to 1 and press "Drop 1" (up to three balls at the same time).
3. **←** raises the left flipper and **→** the right one. The buttons at the bottom of the screen work too (mouse or touch).

A ball that falls between the flippers disappears. Drop the next one the same way.

The **Score** lamp above the buttons lights each time you score. The score itself appears in the log of `renode-sim` as a yellow band like `★★★ SCORE 250 ★★★  bumper-top +100` (`docker compose logs -f renode-sim`; for the score alone, append `| grep --line-buffered SCORE`). It is the total since the node started, and `docker compose restart renode-sim` sets it back to 0.

## Structure

| Path | Contents |
|---|---|
| `machine/pinball.solidcraft`, `ball.solidcraft` | The SolidCraft designs (the table with the flippers, and the ball) |
| `machine/urdf/pinball/`, `ball/` | The URDF and STL files exported from the two designs |
| `machine/phy_model.yaml` | Which servo moves which joint, friction and bounce, how the ball is dropped |
| `machine/io_model.yaml` | The switches (connected GPIO), the bumper sensors (type, condition, connected GPIO) and the score lamp (connected GPIO) |
| `machine/panel.js` | The panel in the browser: the flippers' buttons (labels, keys) and the score lamp |
| `app/src/main.c` | Moves the servos on the buttons' interrupts and counts the score on the bumper sensors' interrupts, and lights the score lamp. Uses only the GPIO and PWM driver APIs |
| `app/boards/mps2_an521_cpu0.overlay` | The pins of the buttons, sensors and lamp, the bumpers' points, how long the lamp stays lit, the servos, the Backend's device IDs |
| `app/scripts/gen_servos.py` | Generates the servos' signal and angle ranges from `phy_model.yaml` and the URDF at build time |
| `app/scripts/run_nodes.sh` | Starts the node (Renode) |

## Changing it

- Keys and labels: `machine/panel.js` (reload the page). The connected GPIO input is `gpio_input` under `switches` in `io_model.yaml` (restart the Backend).
- Bumper sensors: their shape and position are the components `bumper_*_sensor` in `pinball.solidcraft` (1 mm thick rings around the bumpers). The type (`contact`, `proximity`) and the condition (force `min_force`, distance `range`, `hold_ms`) are under `sensors` in `io_model.yaml` (the condition in `params`). The points are `points` in `app/boards/mps2_an521_cpu0.overlay`.
- Score lamp: the label is in `machine/panel.js`; how long it stays lit is `on-ms` in `app/boards/mps2_an521_cpu0.overlay`.
- How the ball bounces: the second value of `solref` in `phy_model.yaml` (the damping ratio; smaller bounces more).
- How far the flippers swing: the user parameter `swing` (55°) in `pinball.solidcraft`. Set the joints back to 0, save, run `scripts/export_urdf.py samples/pinball` and rebuild (the application's angles follow).
- The bumpers' positions, the board's tilt (8°) and the outlines of the flippers and guides are plain numbers in the design. The tilt comes from the coordinate system of the joint `board_mount`, and the parameter `slope` changes only the length of the legs, so change both together.
