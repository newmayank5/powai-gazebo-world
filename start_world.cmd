@echo off
rem Loads the Powai world in Gazebo Harmonic (server only, no window).
rem Usage:  start_world.cmd            runs until Ctrl+C
rem         start_world.cmd 1500       runs 1500 physics steps, then exits
setlocal
if not defined GZSIM set "GZSIM=C:\gzsim"
if not exist "%GZSIM%\bin\pixi.exe" (
  echo Gazebo environment not found in %GZSIM%. See README.md, "Setup".
  exit /b 1
)
rem Gazebo's networking fails with a long temp path, so use a short one.
if not exist "%GZSIM%\tmp" mkdir "%GZSIM%\tmp"
set "TEMP=%GZSIM%\tmp"
set "TMP=%GZSIM%\tmp"
set "GZ_PARTITION=powai"
set "GZ_IP=127.0.0.1"
set "GZ_SIM_RESOURCE_PATH=%~dp0src\powai_world\models"
set "STEPS="
if not "%~1"=="" set "STEPS=--iterations %~1"
"%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" gz sim -s -r -v 3 %STEPS% "%~dp0src\powai_world\worlds\powai.sdf"
exit /b %errorlevel%
