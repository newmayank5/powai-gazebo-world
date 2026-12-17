@echo off
rem Gazebo server for the UAV world. Gazebo sometimes quits during startup on
rem Windows, so it is started again, up to 5 times.
setlocal
if not defined GZSIM if exist "C:\gzsim\uavenv\pixi.toml" set "GZSIM=C:\gzsim\uavenv"
if not defined GZSIM set "GZSIM=C:\gzsim"
if not exist "%GZSIM%\tmp" mkdir "%GZSIM%\tmp"
set "TEMP=%GZSIM%\tmp"
set "TMP=%GZSIM%\tmp"
set "GZ_PARTITION=powai"
set "GZ_IP=127.0.0.1"
set "WORLD=%~1"
if not defined WORLD set "WORLD=powai_uav"
rem Gazebo splits this list at ":", also on Windows.
set "GZ_SIM_RESOURCE_PATH=%GZSIM%\uav_ws\src\powai_world\models:%GZSIM%\uav_ws\src\powai_uav_bringup\models"
cd /d "%GZSIM%"
for /l %%i in (1,1,5) do (
  echo Starting Gazebo, attempt %%i
  "%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" gz sim -s -r -v 3 "%GZSIM%\uav_ws\src\powai_world\worlds\%WORLD%.sdf" >> "%GZSIM%\uav_ws\server.log" 2>&1
)
exit /b 1
