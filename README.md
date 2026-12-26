# marty-gazebo

AUV Marty in the SAUVC pool, in Gazebo Fortress with ROS 2 Humble. It uses the same topics as the
Stonefish simulator, so `pecka_tvmc` runs unchanged. Mission plans do too, with Gazebo's own PID gains.

## Install

Ubuntu 22.04 with ROS 2 Humble, and `pecka_tvmc` already built.

```bash
sudo apt install ros-humble-ros-gz python3-numpy python3-scipy python3-yaml python3-pil
```

## Run

Source ROS and the pecka workspace in every terminal. On Mohit's PC that is `source ~/sim/env.sh`.

```bash
# terminal 1: Gazebo, the bridges and pecka
ros2 launch ~/AUV/marty-gazebo/launch/pool.launch.py

# terminal 2: the referee
cd ~/AUV/my_missions && python3 check_watchman.py

# terminal 3: the mission
python3 ~/AUV/marty-gazebo/missions/run_watchman.py
```

| Option | Choices | Meaning |
|---|---|---|
| `gui:=` | `true`, `false` | show the Gazebo window |
| `cameras:=` | `both`, `front`, `none` | which camera pictures to send to ROS |
| `nvidia:=` | `true`, `false` | `false` draws on the CPU |
| `water:=` | `clear`, `murky`, `none` | how the water looks to the front camera |
| `pecka:=` | `true`, `false` | start pecka_tvmc too |

Light mode, for a PC without NVIDIA: `gui:=false nvidia:=false cameras:=front`

See the camera with and without water, and change the water while it runs:

```bash
python3 ~/AUV/marty-gazebo/vision/show_cameras.py
ros2 param set /water_filter water murky
```

## How the data flows

```
mission -> pecka_tvmc -> /pecka_tvmc/thrust_raw -> gz_bridge -> 7 motor topics -> Gazebo
mission <- pecka_tvmc <- /imu/data, /sensors/depth <- gz_bridge <- IMU and position <- Gazebo
referee <- /diagnostics/hull_back <- gz_bridge <- exact position <- Gazebo
vision  <- /oak/rgb/image_raw <- water_filter <- colour and distance <- Gazebo front camera
vision  <- /emulation/camera/down/image_raw <- Gazebo down camera (no water effect)
```

## Files

| File | What it does |
|---|---|
| `launch/pool.launch.py` | starts everything |
| `worlds/pool.sdf` | physics, water, light |
| `models/arena/` | floor, gate, flares, tubs |
| `models/marty/model.sdf` | the robot. Written by a tool: do not edit |
| `bridge/gz_bridge.py` | translates between Gazebo and pecka |
| `config/bridge.yaml` | thruster order and direction, sensor noise |
| `config/gains.yaml` | PID gains for Gazebo only |
| `config/marty_numbers.yaml` | mass, volume, drag and added mass |
| `tools/weigh_marty.py` | works those numbers out from the 3D parts |
| `tools/make_model.py` | turns the numbers into `model.sdf` |
| `tools/check_physics.py` | pushes Marty and checks how he moves |
| `vision/water_filter.py` | adds colour fade, haze, blur and grain to the front camera |
| `config/water.yaml` | the clear and murky settings |
| `vision/show_cameras.py` | a window with both views |
| `vision/find_colour.py` | finds a colour and publishes `/vision/target` |
| `missions/run_watchman.py` | runs the watchman mission with Gazebo's gains |

**To change his drag or weight:** edit `config/marty_numbers.yaml`, run `python3 tools/make_model.py`,
and start Gazebo again. Running `weigh_marty.py` again overwrites your edits.

## Where the numbers come from

- **Calculated from the 3D parts:** mass 18.449 kg and volume 17,488 cm3 (both match Stonefish), balance and inertia.
- **Estimated:** drag, from his silhouette with a drag coefficient of 1.0. Added mass, from published
  figures for a similar robot (BlueROV2), scaled to Marty and capped.
- **Not yet checked against the real Marty.** Time him in the pool, then correct `drag` and `added_mass`.

## Tested on 26 December 2026 (GTX 1050, 8 cores)

| Test | Result |
|---|---|
| Physics check | 5 of 5 |
| Watchman mission, 6 runs | 7 of 8 checks passed every time; "came home within 1 m" passed 4 of 6 (0.88 to 1.08 m) |
| Window, both cameras and mission, no water | 26 and 22 pictures a second, normal speed |
| Front camera with water | 27 pictures a second; 24 in light mode, at 0.95x speed |
| Light mode and mission, no water | 29 pictures a second, 0.97x speed |

## Known limits

- **Coriolis is off.** Gazebo 6.18 seems to apply it with the wrong sign: Marty's nose bobbed more and more
  while swimming, and an independent calculation shows the same bobbing only when that sign is flipped.
  The real Marty may lift his nose more at speed than this one.
- **Added mass must stay below his own mass** (18.4 kg), or Fortress goes unstable.
- **The water settings are guesses.** Match `config/water.yaml` to photos of the real pool before training YOLO.
  Only the front camera has water. The Gazebo window and the down camera do not.
- **No DVL or sonar.**
- **Light mode was tested on the CPU of one PC**, not on a laptop with Intel or AMD graphics.
- Pecka and the missions use the PC's clock. If the simulation runs slower than 1.0x, their timing is off.
- The gate and tubs can be swum through, as in Stonefish. The flares are solid, but fixed in place.
  The AprilTag board is not included.
- Gazebo's own release list gives Fortress support until May 2027.

## Credits

Marty's 3D parts, the arena models and the tile picture come from
[auvsociety/marty-sim](https://github.com/auvsociety/marty-sim) (MIT licence, see `LICENSE`).
