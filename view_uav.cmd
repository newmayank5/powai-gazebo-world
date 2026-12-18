@echo off
rem Opens Gazebo's 3D window on the running simulation, camera following the drone.
setlocal
if not defined GZSIM if exist "C:\gzsim\uavenv\pixi.toml" set "GZSIM=C:\gzsim\uavenv"
if not defined GZSIM set "GZSIM=C:\gzsim"
set "TEMP=%GZSIM%\tmp"
set "TMP=%GZSIM%\tmp"
set "GZ_PARTITION=powai"
set "GZ_IP=127.0.0.1"
rem Gazebo splits this list at ":", also on Windows.
set "GZ_SIM_RESOURCE_PATH=%GZSIM%\uav_ws\src\powai_world\models:%GZSIM%\uav_ws\src\powai_uav_bringup\models"
cd /d "%GZSIM%"
start "" /b "%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" python "%GZSIM%\uav_ws\follow_drone.py"
"%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" gz sim -g --gui-config "%GZSIM%\uav_ws\src\powai_uav_bringup\config\gui.config"
