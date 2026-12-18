@echo off
rem Starts Gazebo and the bridge, then flies the drone. Run build_uav.cmd first.
rem   run_uav.cmd            fly the drone yourself (WASD)
rem   run_uav.cmd square     take off, fly a square, land
rem   run_uav.cmd track      YOLO finds a second drone on the camera and follows it;
rem                          press WASD to fly yourself, X to hand back
rem Gazebo's own 3D window is the main view (smooth, follows the drone). The "Powai camera"
rem window shows the drone camera with YOLO and the data (D). Set NOVIEW=1 to skip Gazebo's window. In track mode, extra ROS arguments go to the
rem detector, e.g. run_uav.cmd track -p model_path:=C:\my_model.onnx
setlocal
if not defined GZSIM if exist "C:\gzsim\uavenv\pixi.toml" set "GZSIM=C:\gzsim\uavenv"
if not defined GZSIM set "GZSIM=C:\gzsim"
set "FIRST="
set "REST="
for /f "tokens=1,* delims= " %%a in ("%*") do (
  set "FIRST=%%a"
  set "REST=%%b"
)
set "DEMO=fly"
set "PKG=powai_flight"
set "NODE=teleop"
set "WORLD=powai_uav"
if /i "%FIRST%"=="square" set "DEMO=square"
if /i "%FIRST%"=="square" set "NODE=square_demo"
if /i "%FIRST%"=="track" set "DEMO=track"
if /i "%FIRST%"=="track" set "PKG=powai_planner"
if /i "%FIRST%"=="track" set "NODE=planner"
if /i "%FIRST%"=="track" set "WORLD=powai_uav_target"
title Powai drone
if not exist "%GZSIM%\tmp" mkdir "%GZSIM%\tmp"
set "TEMP=%GZSIM%\tmp"
set "TMP=%GZSIM%\tmp"
set "GZ_PARTITION=powai"
set "GZ_IP=127.0.0.1"
rem Stay on this computer, with buffers big enough for pictures and LiDAR scans.
set "FASTRTPS_DEFAULT_PROFILES_FILE=%GZSIM%\uav_ws\fastdds.xml"
rem Show node messages as they happen.
set "RCUTILS_LOGGING_USE_STDOUT=1"
set "RCUTILS_LOGGING_BUFFERED_STREAM=0"
set "PYTHONUNBUFFERED=1"
set "SETUP=%GZSIM%\uav_ws\install\local_setup.bat"
start "Powai server" /min cmd /c call "%GZSIM%\uav_ws\serve_uav.cmd" %WORLD%
ping -n 11 127.0.0.1 >nul
if not defined NOVIEW start "Powai view" /min cmd /c call "%GZSIM%\uav_ws\view_uav.cmd"
start "Powai bridge" /min "%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" cmd /c "call %SETUP% && ros2 launch powai_uav_bringup sim.launch.py demo:=%DEMO%"
set "EXTRA=%REST%"
if /i not "%DEMO%"=="track" goto fly
set "MODEL=%GZSIM%\models\drone-yolo11n\best.onnx"
if not exist "%MODEL%" (
  echo The drone detector model is missing. Run start.cmd once to download it.
  exit /b 1
)
rem Tracking runs as separate programs: detector and flight here, planner below.
start "Powai detector" /min "%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" cmd /k "call %SETUP% && ros2 run powai_detector detector --ros-args -p use_sim_time:=true -p model_path:=%MODEL% %REST%"
start "Powai flight" /min "%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" cmd /k "call %SETUP% && ros2 run powai_flight flight --ros-args -p use_sim_time:=true"
set "EXTRA="
:fly
start "Powai recorder" /min "%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" cmd /k "call %SETUP% && ros2 run powai_detector recorder"
start "Powai annotate" /min "%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" cmd /k "call %SETUP% && ros2 run powai_detector annotate"
start "Powai view window" /min "%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" cmd /k "call %SETUP% && ros2 run powai_detector viewer"
echo Waiting for the drone. Press Ctrl+C to stop, then close the Powai windows.
"%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" cmd /c "call %SETUP% && ros2 run %PKG% %NODE% --ros-args -p use_sim_time:=true %EXTRA%"
exit /b %errorlevel%
