@echo off
rem Stops the simulation: Gazebo, the ROS programs and the Powai windows. Double-click it, or run it any time.
echo Stopping the Chakravyuh simulation...
powershell -NoProfile -Command "Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -match 'uav_ws|powai_|gz sim|ros2 |run_uav|start\.cmd' -and $_.Name -match '^(ruby|python|pixi|ros2|parameter_bridge|cmd)(\.exe)?$' -and $_.ProcessId -ne $PID } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }; Get-Process parameter_bridge -ErrorAction SilentlyContinue | Stop-Process -Force"
echo Done. You can close this window.
timeout /t 3 >nul
