# Powai, Mumbai: Gazebo world

Simulation environment for the Chakravyuh student project: a Gazebo Harmonic world of the area around Powai Lake, generated from OpenStreetMap and elevation data.

**Scope:** the world, plus a drone with camera, depth sensor and IMU, a ROS 2 bridge, keyboard control and a target-following node. The drone is PX4's x500 airframe with motor physics and Gazebo's own velocity controller, so it tilts to move. PX4 itself is not set up yet.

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

**Quick start:** on GitHub choose this branch, then Code > Download ZIP. Unzip it and double-click `start.cmd`. No git or admin rights needed. The first run downloads ROS 2 and Gazebo into `C:\gzsim`.

```
.\start.cmd              fly it yourself
.\start.cmd square       take off, fly a square, land
.\start.cmd track        follow a second drone
```

To stop, press Ctrl+C in the "Powai drone" window and close the `Powai` and Gazebo windows. `build_uav.cmd`, `run_uav.cmd` and `view_uav.cmd` do the same steps one at a time.

| Keys | Action |
|---|---|
| W / S | forward / back |
| A / D | left / right |
| R / F | up / down |
| Q / E | turn left / right |
| Shift | faster |

Keys work while the Gazebo window or the "Powai drone" terminal is in front. Press R first to take off.

Other modes: `.\run_uav.cmd square` flies a square and lands. `.\run_uav.cmd track` adds a second, pink target drone and follows it.

## The programs

| Package in `src/` | Program | Reads | Publishes |
|---|---|---|---|
| `powai_camera` | `camera.launch.py` (bridge) | Gazebo sensors | `/uav/camera/image`, `/uav/camera/camera_info`, `/uav/depth/image`, `/uav/imu` |
| `powai_detector` | `detector` | camera, depth, `/uav/odometry` | `/perception/target_position` |
| `powai_planner` | `planner` | target position, `/uav/odometry` | `/planner/command`, `/uav/tracker_state` |
| `powai_flight` | `flight` | `/planner/command`, `/uav/odometry` | `/uav/cmd_vel` |
| `powai_uav_bringup` | launch file, models, target drone | | |

`powai_flight` also holds the keyboard and square programs, which command the drone directly.

### Your own detector

The default only looks for the pink colour. With YOLO or RT-DETR weights:

```
.\run_uav.cmd track -p detector:=yolo -p model_path:=C:\path\drone.pt -p target_class:=drone
```

This needs `ultralytics` (and PyTorch) added to `pixi.toml`; it is not installed, and the adapter has only been tested against a stand-in, not real YOLO. Ready-trained COCO weights have no drone class, so train on drone images. Ultralytics is AGPL-3.0 licensed. `onnx`, `torch` and `my_module:MyClass` also work; see `detectors.py` for the expected input and output.

## Run it (Windows)

Tested on Windows 11 only. Do the one-time [setup](#setup) first, then download or clone this repository.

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
3. **Buildings:** each footprint is extruded to a flat-roofed block.
4. **Output:** the meshes are written as OBJ files and referenced from `worlds/powai.sdf`.

## Limitations

- `track` mode: in one of three test runs with the x500 the drone never found the target. The cause is unknown; restart it.

- **Building heights are mostly estimates.** Of 298 tagged buildings in the extract, none has a height and only 12 give a number of floors. The rest get a repeatable pseudo-random height by building type.
- **Trees are mostly scattered** inside parks and wooded areas, not surveyed positions.
- **Elevation data is coarse,** so small slopes and embankments are lost.
- **The magnetic field is approximate** and has not been checked against a reference model.
- **The overview camera image has not been checked.**

## Data credits

- Drone airframe: `x500_base` from [PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models), BSD-3 licence in `src/powai_uav_bringup/models/x500_base/LICENSE`.

- Map data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), available under the ODbL.
- Elevation from [Terrain Tiles on AWS](https://registry.opendata.aws/terrain-tiles/) (Mapzen). See its attribution notes for the underlying sources.
