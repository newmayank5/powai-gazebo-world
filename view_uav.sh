#!/usr/bin/env bash
# Opens Gazebo's 3D window on the running simulation, camera following the drone.
export GZSIM="${GZSIM:-$HOME/gzsim}"
export GZ_PARTITION=powai GZ_IP=127.0.0.1
export GZ_SIM_RESOURCE_PATH="$GZSIM/uav_ws/src/powai_world/models:$GZSIM/uav_ws/src/powai_uav_bringup/models"
cd "$GZSIM"
PIXI=("$GZSIM/bin/pixi" run --manifest-path "$GZSIM/pixi.toml")
"${PIXI[@]}" python "$GZSIM/uav_ws/follow_drone.py" &
exec "${PIXI[@]}" gz sim -g --gui-config "$GZSIM/uav_ws/src/powai_uav_bringup/config/gui.config"
