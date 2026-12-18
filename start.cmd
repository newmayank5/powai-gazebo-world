@echo off
rem One step on Windows: installs what is missing, builds, and starts the drone with
rem its 3D window. Double-click it, or run "start.cmd square" or "start.cmd track".
setlocal
if not defined GZSIM if exist "C:\gzsim\uavenv\pixi.toml" set "GZSIM=C:\gzsim\uavenv"
if not defined GZSIM set "GZSIM=C:\gzsim"
if not exist "%GZSIM%\bin" mkdir "%GZSIM%\bin"
if not exist "%GZSIM%\tmp" mkdir "%GZSIM%\tmp"
set "TEMP=%GZSIM%\tmp"
set "TMP=%GZSIM%\tmp"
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
rem The "Powai camera" window has a third-person view (V). For the Gazebo 3D window as
rem well, run view_uav.cmd, or set WITHVIEW=1 before this script.
call "%~dp0run_uav.cmd" %*
if errorlevel 1 goto failed
exit /b 0
:failed
echo.
echo Something went wrong. Close any Powai windows, try again, and if it repeats
echo send a screenshot of this window.
pause
exit /b 1
