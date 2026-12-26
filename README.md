# marty-gazebo

A simulator for AUV Marty in the SAUVC pool, built on **Gazebo Fortress** and **ROS 2 Humble**.

It uses the same topics as our Stonefish simulator, so `pecka_tvmc` runs on it unchanged. It also gives
live pictures from two cameras, so missions can make decisions from what Marty sees.

![Marty in the pool, with the gate, a flare and the tubs behind him](docs/images/marty-chase.jpg)

**Contents:** [Install](#install) · [Run](#run) · [Options](#options) · [Cameras](#cameras) · [How it works](#how-it-works) ·
[Write a mission](#write-your-own-mission) · [Change Marty](#change-marty) · [Tests](#tests) · [Known limits](#known-limits) ·
[Problems](#problems)

## Install

You need Ubuntu 22.04 with [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html).

**1. Install Gazebo and the Python packages**

```bash
sudo apt install ros-humble-ros-gz python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml python3-pip git
pip3 install "python-statemachine>=2.6,<3"
```

**2. Install pecka_tvmc** (skip this if you already have it in `~/auv_ws`)

```bash
cd ~
git clone https://github.com/Mohit427/pecka-dive-turn-mission.git
~/pecka-dive-turn-mission/install.sh --use-bundled
source /opt/ros/humble/setup.bash
cd ~/auv_ws && colcon build --packages-select pecka_tvmc
```

**3. Get this repo.** There is nothing to build.

```bash
cd ~
git clone https://github.com/Mohit427/marty-gazebo.git
```

## Run

Run these two lines in **every** terminal first:

```bash
source /opt/ros/humble/setup.bash
source ~/auv_ws/install/setup.bash
```

**Terminal 1: Gazebo and pecka**

```bash
ros2 launch ~/marty-gazebo/launch/pool.launch.py
```

**Terminal 2: the referee.** Start it before the mission. It checks Marty's true position.

```bash
python3 ~/marty-gazebo/missions/check_watchman.py
```

**Terminal 3: the watchman mission**

```bash
python3 ~/marty-gazebo/missions/run_watchman.py
```

Marty dives to 1 m, swims out, looks left and right, turns around, swims home and rises. It takes about
a minute and a half. Then the referee prints:

```
PASS  all states ran, in order           dive swim_out look_left look_right turn_home swim_home rise done
PASS  swam out at least 3 m              12.12 m
PASS  look_left within 10 deg of -60     -60 deg
PASS  look_right within 10 deg of 60     59 deg
PASS  turn_home within 10 deg of 180     180 deg
PASS  patrol depth within 0.15 m         0.08 m off at worst
PASS  came home within 1 m               0.81 m away
PASS  rose to 0.4 m, within 0.15 m       0.39 m
RESULT: PASS
```

![The same run: his path from above, and his depth over time](docs/images/watchman-run.png)

Close the Gazebo window, or press Ctrl+C in terminal 1, to stop everything. Restart Gazebo before another run:
Marty ends facing the other way.

## Options

Add these to the `ros2 launch` line, for example `cameras:=front`.

| Option | Choices (default first) | Meaning |
|---|---|---|
| `gui:=` | `true`, `false` | show the Gazebo window |
| `cameras:=` | `both`, `front`, `none` | which camera pictures to send to ROS |
| `nvidia:=` | `true`, `false` | `false` draws on the CPU |
| `pecka:=` | `true`, `false` | start pecka_tvmc too |

**Light mode**, for a PC without an NVIDIA card:

```bash
ros2 launch ~/marty-gazebo/launch/pool.launch.py gui:=false nvidia:=false cameras:=front
```

## Cameras

| Front camera | Down camera |
|---|---|
| ![Front camera: the gate and a red flare](docs/images/front-camera.jpg) | ![Down camera: the pool tiles](docs/images/down-camera.jpg) |
| `/oak/rgb/image_raw`, 640 x 360 | `/emulation/camera/down/image_raw`, 1280 x 720 |

Watch a camera live:

```bash
ros2 run rqt_image_view rqt_image_view /oak/rgb/image_raw
```

Find a colour (`red`, `orange`, `yellow` or `blue`) in the front camera:

```bash
python3 ~/marty-gazebo/vision/find_colour.py --colour orange
```

It publishes `/vision/target` for every picture:

| Field | Meaning |
|---|---|
| `point.x` | degrees to the right (negative = left) |
| `point.y` | degrees down (negative = up) |
| `point.z` | share of the picture it fills, 0 to 1 (0 = not seen) |

It averages everything of that colour, so it works best when only one such object is in view.

## How it works

```mermaid
flowchart LR
    M[Mission] -->|targets| P[pecka_tvmc]
    P -->|"thrust_raw, -100 to 100"| B[gz_bridge]
    B -->|newtons for 7 motors| G[Gazebo]
    G -->|IMU and position| B
    B -->|"/imu/data, /sensors/depth"| P
    P -->|sensor_data| M
    G -->|camera pictures| V[Vision]
    V -->|"/vision/target"| M
    B -->|exact position| R[Referee]
```

The vision arrow is ready to use, but no mission in this repo uses it yet.

`gz_bridge` is the only part that knows about Gazebo. It reorders the thrusters, converts the axes and adds sensor noise.

| File | What it does |
|---|---|
| `launch/pool.launch.py` | starts everything |
| `worlds/pool.sdf` | physics, water and light |
| `models/arena/` | floor, gate, flares and tubs |
| `models/marty/model.sdf` | the robot; written by a tool, so do not edit it |
| `bridge/gz_bridge.py` | translates between Gazebo and pecka |
| `config/bridge.yaml` | thruster order and direction, sensor noise |
| `config/gains.yaml` | PID gains for Gazebo only |
| `config/marty_numbers.yaml` | mass, volume, drag and added mass |
| `missions/watchman_mission.py` | the watchman state machine |
| `missions/run_watchman.py` | starts it with Gazebo's gains |
| `missions/check_watchman.py`, `check_run.py` | the referee |
| `vision/find_colour.py` | finds a colour in the front camera |
| `tools/weigh_marty.py` | works out Marty's numbers from his 3D parts |
| `tools/make_model.py` | turns those numbers into `model.sdf` |
| `tools/check_physics.py` | pushes Marty and checks how he moves |

![The pool: start area in front, orange flare on the left, tubs at the far end](docs/images/pool.jpg)

## Write your own mission

`missions/watchman_mission.py` is a good one to copy. Every mission does three things:

1. **Listen** to `/pecka_tvmc/sensor_data` for depth and heading, and to `/vision/target` if it uses the camera.
2. **Decide** with a state machine.
3. **Send** targets and thrust to `pecka_tvmc/control/...` at least every 2 seconds, or pecka stops the motors.

Use the gains in `config/gains.yaml`. **Never copy them to the real robot.**

## Change Marty

| To change | Do this |
|---|---|
| Weight or drag | edit `config/marty_numbers.yaml`, then run `python3 tools/make_model.py` |
| Thruster order or direction, sensor noise | edit `config/bridge.yaml` |
| His 3D parts | change them in `marty-sim`, then run `python3 tools/weigh_marty.py ~/marty-sim/data` and `make_model.py` |
| The pool | edit `models/arena/model.sdf` |

Restart Gazebo afterwards. `weigh_marty.py` overwrites edits to `marty_numbers.yaml`.

**Where his numbers come from**

- **Calculated from the 3D parts:** mass (18.449 kg), volume (17,488 cm³), balance and inertia. Mass and volume match Stonefish.
- **Estimated:** drag, from his silhouette with a drag coefficient of 1.0. Added mass, from published figures for the
  BlueROV2, a similar robot, scaled to Marty and capped.
- **Not yet checked against the real Marty.** Time him in the pool, then correct `drag` and `added_mass`.

![Marty up close](docs/images/marty-close.jpg)

## Tests

Measured on 26 December 2026 on a PC with a GTX 1050 (2 GB) and 8 CPU cores.

| Test | Result |
|---|---|
| Physics check | 5 of 5 |
| Watchman mission, 10 runs | 7 of the 8 checks passed every time. "Came home within 1 m" passed 8 of 10 (0.81 to 1.08 m) |
| Window, both cameras and the mission | 26 and 22 pictures a second, at normal speed |
| Light mode and the mission | 29 pictures a second, at 0.97x speed |

"Came home" is close to its limit because Marty steers home by clock, and drifts sideways while he turns.

To run the physics check, start the first line, then the second in another terminal:

```bash
python3 ~/marty-gazebo/tools/check_physics.py
ros2 launch ~/marty-gazebo/launch/pool.launch.py gui:=false cameras:=none pecka:=false
```

## Known limits

- **The pictures do not look like real water.** Colours do not fade with distance, so do not train YOLO on them alone.
- **Coriolis is off.** Gazebo 6.18 seems to apply it with the wrong sign: Marty's nose bobbed more and more while
  swimming, and a separate calculation bobs the same way only when that sign is flipped. The real Marty may lift his
  nose more at speed.
- **Added mass must stay below his own mass** (18.4 kg), or Gazebo Fortress becomes unstable.
- **There is no DVL or sonar.**
- **Light mode has not been tried on Intel or AMD graphics**, only on this PC's CPU.
- **The gate and tubs can be swum through**, as in Stonefish. The flares are solid but fixed in place. The AprilTag
  board is not included.
- Gazebo's release list gives Fortress support until May 2027.

## Problems

| You see | Try |
|---|---|
| `Package 'pecka_tvmc' not found` | run the two `source` lines in that terminal |
| `No module named 'statemachine'` | `pip3 install "python-statemachine>=2.6,<3"` |
| The simulation runs below 1.0x speed | use `cameras:=front` or `gui:=false`; mission timing is off when it runs slowly |
| The referee says "no ground truth received" | start Gazebo first, then the referee, then the mission |
| Marty shakes from side to side | the mission is using Stonefish gains; start it with `run_watchman.py` |

## Credits

Marty's 3D parts, the arena models and the tile picture come from
[auvsociety/marty-sim](https://github.com/auvsociety/marty-sim), under the MIT licence. See [LICENSE](LICENSE).
