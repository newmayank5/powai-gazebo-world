# Powai, Mumbai: Gazebo world

Simulation environment for the Chakravyuh student project: a Gazebo Harmonic world of the area around Powai Lake, generated from OpenStreetMap and elevation data.

**Scope:** the world, plus a drone with camera, depth sensor and IMU, a 3D LiDAR, a ROS 2 bridge, keyboard control and YOLO-based following of a second drone. The drone is PX4's x500 airframe with motor physics and Gazebo's own velocity controller, so it tilts to move. PX4 itself is not set up yet.

![The world in Gazebo](docs/gazebo_view.png)

![Top-down preview](src/powai_world/data/preview_top.png)

*Preview drawn by the generator script, not a Gazebo screenshot. The yellow dot is the helipad.*

## What's in the world

| Item | Value |
|---|---|
| Size | about 1.7 km x 1.6 km |
| Origin | 19.122 N, 72.908 E, 35.3 m elevation |
| Buildings | 289 |
| Road and path pieces | 426 |
| Trees | 355 |
| Terrain relief | -8.4 m to +83.7 m from the origin |
| Other | Powai Lake, a helipad, a fixed overview camera |

Frame: ENU (x east, y north, z up), in metres. Exact values are in `src/powai_world/data/world_info.json`.

## Fly the drone (Windows)

**Quick start (3 steps):**
1. On GitHub click Code > Download ZIP, then Extract All (a short folder such as `C:\powai` is best).
2. Double-click `start.cmd`. No git or admin rights needed. It runs the two-drone demo.
3. Wait. The first run downloads about 5 GB (ROS 2 and Gazebo go into `C:\gzsim`) and takes 10 to 30 minutes. Keep the window open.

**What you should see:** Gazebo's 3D window, a "Drone camera + YOLO" panel in its top-left corner, and two drones that meet after about 3 minutes, with a green box on the other drone. If not, send a screenshot of the `start.cmd` window and the Gazebo window.

```
.\start.cmd              two drones (this is what double-click runs)
.\start.cmd fly          fly one drone yourself
.\start.cmd square       take off, fly a square, land
```

To stop, press Ctrl+C in the "Powai drone" window and close the `Powai` and Gazebo windows. `build_uav.cmd`, `run_uav.cmd` and `view_uav.cmd` do the same steps one at a time; `view_uav.cmd` opens Gazebo's own 3D window again if you closed it.

| Keys | Action |
|---|---|
| W / S | forward / back |
| A / D | left / right |
| R / F | up / down |
| Q / E | turn left / right |
| Shift | faster |

Keys work while the Gazebo window, the "Powai camera" window or the "Powai drone" terminal is in front. In `track` mode the autopilot flies until you press a movement key; press X to hand the drone back to it. Press M to show or hide the metrics (YOLO boxes, LiDAR, depth, IMU, position) on the "Drone camera + YOLO" panel in Gazebo.

Two windows open. **Gazebo's own window** is the main view: it follows your drone from behind, smooth and sharp. The **"Powai camera" window** shows the drone's camera with YOLO and the data panel (press D); V there switches it to a third-person picture, which is blurrier than Gazebo's window. M switches full screen. Press R first to take off.

Other modes: `.\run_uav.cmd square` flies a square and lands. `.\run_uav.cmd track` adds a second drone, finds it with YOLO and follows it.

## The programs

| Package in `src/` | Program | Reads | Publishes |
|---|---|---|---|
| `powai_camera` | `camera.launch.py` (bridge) | Gazebo sensors | `/uav/camera/image`, `/uav/camera/camera_info`, `/uav/depth/image`, `/uav/lidar/points`, `/uav/imu` |
| `powai_detector` | `detector` | camera, depth, LiDAR, `/uav/odometry` | `/perception/detections`, `/perception/target_position`, `/perception/inference_ms` |
| `powai_detector` | `viewer` (the "Powai camera" window) | camera, detections, LiDAR, odometry | |
| `powai_detector` | `chase_camera` (third-person camera) | `/uav/odometry`, `/chase/odometry` | `/chase/cmd_vel` |
| `powai_planner` | `planner` | target position, `/uav/odometry` | `/planner/command`, `/uav/tracker_state` |
| `powai_flight` | `flight` | `/planner/command`, `/uav/odometry` | `/uav/cmd_vel` |
| `powai_uav_bringup` | launch file, models, target drone | | |

`powai_flight` also holds the keyboard and square programs, which command the drone directly.

### Where to see the data

- **On screen:** press **D** in the "Powai camera" window for a live panel: every YOLO box (class, confidence, size, position), LiDAR returns and nearest/farthest distance, depth, IMU, and the drone's position, speed and tilt.
- **In files:** every run is saved to `C:\gzsim\logs\<date and time>\` as `detections.csv` (with the true distance beside the camera's), `odometry.csv`, `imu.csv`, and a LiDAR scan twice a second in `lidar\*.npy` (open with `numpy.load`; columns x forward, y left, z up, in metres).
- **Raw topics** (in a terminal with the ROS environment): `ros2 topic echo /perception/detections` (YOLO boxes, type `vision_msgs/Detection2DArray`, the position of each is in `results[0].pose`), `/uav/lidar/points` (`PointCloud2`), `/uav/imu` (`Imu`), `/uav/depth/image`, `/uav/camera/image`, `/uav/odometry`.

### Sensors on the drone

| Sensor | Settings |
|---|---|
| Camera | 1280x720, 70 degrees wide, 20 per second, image noise |
| Depth | 480x270, 0.3 to 20 m, noise |
| LiDAR | 32 beams over 45 degrees, 360 degrees around, 20 000 points per scan, 10 per second, 0.5 to 60 m, 2 cm noise |
| IMU | 100 per second |

These are typical values for small drone sensors, not a copy of a particular product.

### Detector

`track` mode uses [greatkoko/drone-detection-yolo11n](https://huggingface.co/greatkoko/drone-detection-yolo11n) (ONNX, one class, AGPL-3.0). `start.cmd` downloads it into `C:\gzsim\models`; it is not stored in this repository. In one 100 s test at about 4.5 m it found the target in 85% of frames, with a median range error of 3 cm from the depth camera and 8 cm from the LiDAR. It has not been tested at long range or on real footage.

To use another model: `.\run_uav.cmd track -p model_path:=C:\path\model.onnx` (an Ultralytics ONNX export).

## Linux (new, not yet tested on a real Linux machine)

x86_64 Linux with a desktop (X11, or Wayland through XWayland), an OpenGL-capable GPU or driver, about 6 GB free, and internet for the first run.

```
git clone https://github.com/newmayank5/powai-gazebo-world.git     (or Download ZIP and unzip)
cd powai-gazebo-world
bash start.sh              two drones: YOLO finds the other one and follows it
bash start.sh fly          fly one drone yourself
bash start.sh square       take off, fly a square, land
```

Same steps as Windows: `start.sh` downloads pixi, ROS 2 and Gazebo into `~/gzsim` (set `GZSIM` to change it), downloads the detector, builds, and starts. Linux gets Gazebo 8.10 from conda-forge, Windows gets 8.16.

- Keys work while the Gazebo window, the "Powai camera" window or the terminal running `start.sh` is in front (read with python-xlib). On pure Wayland, over SSH or without a display, keyboard flying is switched off; the `track` and `square` demos still work.
- Ctrl+C in the terminal stops everything. Each program writes its output to `~/gzsim/uav_ws/run_logs/`, so if something fails, look there (`server.log` is in `~/gzsim/uav_ws/`).
- Window and panel behaviour is the same as on Windows, but this path has only been checked for syntax and unit tests. If it fails for you, send the `start.sh` output and the files in `run_logs`.

## Run it (Windows)

Tested on Windows 11 only (Linux: see above). Do the one-time [setup](#setup) first, then download or clone this repository.

```powershell
.\start_world.cmd
```

This starts the Gazebo server without a window. Stop it with Ctrl+C. To run a fixed number of physics steps and exit:

```powershell
.\start_world.cmd 1500
```

You can also double-click `start_world.cmd`.

A "log file" error and a "descriptor set" message can appear at startup. The world loaded despite both.

**Known issue:** Gazebo sometimes exits during startup with an error code. If that happens, run the script again. The cause is unknown. In a test of eight runs each, it failed 3 times with the overview camera and once without it, too few runs to say the camera is responsible.

To see the world in 3D, run `.\view_world.cmd`. The Gazebo window works, but this script has not been tested as a whole.

## Setup

Needed once per machine. No administrator rights required.

1. Download `pixi` from <https://github.com/prefix-dev/pixi/releases> and put `pixi.exe` in `C:\gzsim\bin`.
2. Copy this project's `pixi.toml` and `pixi.lock` to `C:\gzsim`.
3. Install:

```powershell
C:\gzsim\bin\pixi.exe install --manifest-path C:\gzsim\pixi.toml
```

To use another folder, set the `GZSIM` environment variable to it. Keep paths short, because Windows limits their length.

## Rebuild the world

The generated files are included, so this is only needed after changing the script or map data.

```powershell
python -m pip install -r requirements.txt
```

```powershell
python src\powai_world\scripts\generate_world.py
```

## How it is built

1. **Map:** buildings, roads, water, parks and trees are read from an OpenStreetMap extract (`data/powai.osm`, downloaded 17 December 2026).
2. **Terrain:** elevation tiles (Terrarium format) are sampled on a 12 m grid and smoothed. The lake is flattened.
3. **Buildings:** each footprint is extruded to a flat-roofed block. The height comes from the map tag if there is one, otherwise from Google's Open Buildings 2.5D Temporal dataset (a satellite estimate, 2023, about 4 m resolution; `data/open_buildings_2023.npz`, fetched by `scripts/fetch_open_buildings.py`), otherwise a guess. In the current map: 9 from tags, 250 from Open Buildings, 30 guessed.
   Walls get a generated window texture, roofs a gravel texture, the ground a grass texture and main roads a dashed centre line. The pictures are drawn by the script (`worlds/textures/`) and contain no imagery from anywhere. Gazebo only finds them next to the world file.
4. **Output:** the meshes are written as OBJ files and referenced from `worlds/powai.sdf`.

## Limitations


- **Building heights are estimates.** Most come from a satellite model with a typical error of a few metres, and 30 are still guessed. Windows are the same pattern on every building.
- **Trees are mostly scattered** inside parks and wooded areas, not surveyed positions.
- **Elevation data is coarse,** so small slopes and embankments are lost.
- **The magnetic field is approximate** and has not been checked against a reference model.
- **The overview camera image has not been checked.**

## Data credits

- Drone airframe: `x500_base` from [PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models), BSD-3 licence in `src/powai_uav_bringup/models/x500_base/LICENSE`.

- Map data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), available under the ODbL.
- Building heights: [Open Buildings 2.5D Temporal Dataset](https://sites.research.google/gr/open-buildings/temporal/), Google Research, under CC BY 4.0 / ODbL 1.0. It uses Copernicus Sentinel data processed by ESA.
- Elevation from [Terrain Tiles on AWS](https://registry.opendata.aws/terrain-tiles/) (Mapzen). See its attribution notes for the underlying sources.
