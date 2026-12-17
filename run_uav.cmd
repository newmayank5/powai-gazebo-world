@echo off
rem Starts Gazebo and the bridge, then flies the drone. Run build_uav.cmd first.
rem   run_uav.cmd            fly the drone yourself (WASD)
rem   run_uav.cmd square     take off, fly a square, land
rem   run_uav.cmd track      follow a second, moving target drone
rem view_uav.cmd opens the 3D window. Extra ROS arguments go to the node, e.g.
rem   run_uav.cmd track -p detector:=onnx -p model_path:=C:\m.onnx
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
set "NODE=teleop"
set "WORLD=powai_uav"
if /i "%FIRST%"=="square" set "DEMO=square"
if /i "%FIRST%"=="square" set "NODE=square_demo"
if /i "%FIRST%"=="track" set "DEMO=track"
if /i "%FIRST%"=="track" set "NODE=tracker"
if /i "%FIRST%"=="track" set "WORLD=powai_uav_target"
title Powai drone
if not exist "%GZSIM%\tmp" mkdir "%GZSIM%\tmp"
set "TEMP=%GZSIM%\tmp"
set "TMP=%GZSIM%\tmp"
set "GZ_PARTITION=powai"
set "GZ_IP=127.0.0.1"
set "ROS_LOCALHOST_ONLY=1"
rem Show node messages as they happen.
set "RCUTILS_LOGGING_USE_STDOUT=1"
set "RCUTILS_LOGGING_BUFFERED_STREAM=0"
set "PYTHONUNBUFFERED=1"
set "SETUP=%GZSIM%\uav_ws\install\local_setup.bat"
start "Powai server" /min cmd /c call "%GZSIM%\uav_ws\serve_uav.cmd" %WORLD%
ping -n 11 127.0.0.1 >nul
start "Powai bridge" /min "%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" cmd /c "call %SETUP% && ros2 launch powai_uav_bringup sim.launch.py demo:=%DEMO%"
echo Waiting for the drone. Press Ctrl+C to stop, then close the two Powai windows.
"%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" cmd /c "call %SETUP% && ros2 run powai_tracking %NODE% --ros-args -p use_sim_time:=true %REST%"
exit /b %errorlevel%
