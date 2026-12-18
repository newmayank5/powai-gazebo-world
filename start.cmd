@echo off
rem One step on Windows: installs what is missing, builds, and starts the drone with
rem its 3D window. Double-click it, or run "start.cmd square" or "start.cmd track".
setlocal
set "ARGS=%*"
rem Double-clicking (no argument) runs the two-drone demo: YOLO finds the other drone and follows it.
if "%~1"=="" set "ARGS=track"
echo.
echo  Chakravyuh drone simulation ^(%ARGS%^)
echo  First run: downloads about 5 GB and takes 10 to 30 minutes. Keep this window open.
echo  Then you should see: Gazebo's 3D window, a "Drone camera + YOLO" panel in its top-left
echo  corner, and two drones that meet after about 3 minutes with a green box on the other one.
echo  Keys in the Gazebo window: W A S D R F Q E fly, X autopilot, M metrics. Ctrl+C here, or double-click stop.cmd, to stop.
echo.
set "HERE=%~dp0"
if not "%HERE:~60,1%"=="" echo  Tip: this folder path is long. If the build fails, move the folder to something short like C:\powai and run again.
if not defined GZSIM if exist "C:\gzsim\uavenv\pixi.toml" set "GZSIM=C:\gzsim\uavenv"
if not defined GZSIM set "GZSIM=C:\gzsim"
if not exist "%GZSIM%\bin" mkdir "%GZSIM%\bin"
if not exist "%GZSIM%\tmp" mkdir "%GZSIM%\tmp"
set "TEMP=%GZSIM%\tmp"
set "TMP=%GZSIM%\tmp"
rem First run only: the install needs about 8 GB, so say so before downloading anything.
if exist "%GZSIM%\.pixi\envs\default" goto diskok
set "FREEGB="
for /f %%f in ('powershell -NoProfile -Command "[int]((Get-PSDrive -Name $env:GZSIM.Substring(0,1)).Free/1GB)"') do set "FREEGB=%%f"
if not defined FREEGB goto diskok
if %FREEGB% GEQ 8 goto diskok
echo Not enough free disk space: %FREEGB% GB free for %GZSIM%, and the first run needs about 8 GB.
echo Free some space, or set GZSIM to a folder on another drive, then run this again.
goto failed
:diskok
if not exist "%GZSIM%\bin\pixi.exe" (
  echo Downloading pixi, the installer for ROS 2 and Gazebo...
  curl.exe -L --fail -o "%GZSIM%\bin\pixi.zip" https://github.com/prefix-dev/pixi/releases/latest/download/pixi-x86_64-pc-windows-msvc.zip || goto failed
  tar.exe -xf "%GZSIM%\bin\pixi.zip" -C "%GZSIM%\bin" || goto failed
)
echo Checking ROS 2 and Gazebo. The first time takes a while and needs internet.
copy /y "%~dp0pixi.toml" "%GZSIM%" >nul || goto failed
copy /y "%~dp0pixi.lock" "%GZSIM%" >nul || goto failed
"%GZSIM%\bin\pixi.exe" install --frozen --manifest-path "%GZSIM%\pixi.toml" || goto failed
set "MODEL=%GZSIM%\models\drone-yolo11n\best.onnx"
if not exist "%GZSIM%\models\drone-yolo11n" mkdir "%GZSIM%\models\drone-yolo11n"
if not exist "%MODEL%" (
  echo Downloading the drone detector, 11 MB, AGPL-3.0, huggingface.co/greatkoko/drone-detection-yolo11n
  curl.exe -L --fail -o "%MODEL%" https://huggingface.co/greatkoko/drone-detection-yolo11n/resolve/201c0afc41b7a900809fa462ca5b8483ac945d12/best.onnx || goto failed
)
certutil -hashfile "%MODEL%" SHA256 | findstr /i 63ec239e004cdb416a8e0f3296af387dc82702b14f0d63f1548c70d96bed72e8 >nul || (
  echo The downloaded model does not match the expected file. Delete it and try again: %MODEL%
  goto failed
)
call "%~dp0build_uav.cmd" || goto failed
rem Gazebo's 3D window opens by default; set NOVIEW=1 before this script to skip it.
call "%~dp0run_uav.cmd" %ARGS%
if errorlevel 1 goto failed
exit /b 0
:failed
echo.
echo Something went wrong. Close any Powai windows, try again, and if it repeats
echo send a screenshot of this window.
pause
exit /b 1
