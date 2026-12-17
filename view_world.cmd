@echo off
rem Opens the Powai world in Gazebo's 3D window.
rem The server runs in a second, minimised window. Close that too when done.
setlocal
if not defined GZSIM set "GZSIM=C:\gzsim"
start "Powai server" /min cmd /c call "%~dp0start_world.cmd"
ping -n 16 127.0.0.1 >nul
if not exist "%GZSIM%\tmp" mkdir "%GZSIM%\tmp"
set "TEMP=%GZSIM%\tmp"
set "TMP=%GZSIM%\tmp"
set "GZ_PARTITION=powai"
set "GZ_IP=127.0.0.1"
"%GZSIM%\bin\pixi.exe" run --manifest-path "%GZSIM%\pixi.toml" gz sim -g
