@echo off
rem Builds the ROS 2 packages into %GZSIM%\uav_ws (a short path, which Windows needs).
setlocal
if not defined GZSIM if exist "C:\gzsim\uavenv\pixi.toml" set "GZSIM=C:\gzsim\uavenv"
if not defined GZSIM set "GZSIM=C:\gzsim"
set "OUT=%GZSIM%\uav_ws"
rem Copy the sources next to the build folder: colcon fails on long or distant paths.
for %%p in (powai_uav_bringup powai_camera powai_detector powai_planner powai_flight powai_world) do robocopy "%~dp0src\%%p" "%OUT%\src\%%p" /mir /xd __pycache__ >nul
"%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" python "%~dp0src\powai_uav_bringup\make_world.py" "%~dp0src\powai_world\worlds\powai.sdf" "%~dp0src\powai_uav_bringup\models" "%OUT%\src\powai_world\worlds" || exit /b 1
copy /y "%~dp0src\powai_uav_bringup\follow_drone.py" "%OUT%" >nul
copy /y "%~dp0serve_uav.cmd" "%OUT%" >nul
copy /y "%~dp0run_uav.cmd" "%OUT%" >nul
copy /y "%~dp0view_uav.cmd" "%OUT%" >nul
copy /y "%~dp0fastdds.xml" "%OUT%" >nul
cd /d "%OUT%"
"%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" colcon --log-base "%OUT%\log" build --base-paths "%OUT%\src" --build-base "%OUT%\build" --install-base "%OUT%\install"
exit /b %errorlevel%
