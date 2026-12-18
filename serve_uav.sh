#!/usr/bin/env bash
# Gazebo server for the UAV world. Started again if it quits right at startup.
export GZSIM="${GZSIM:-$HOME/gzsim}"
export GZ_PARTITION=powai GZ_IP=127.0.0.1
WORLD="${1:-powai_uav}"
export GZ_SIM_RESOURCE_PATH="$GZSIM/uav_ws/src/powai_world/models:$GZSIM/uav_ws/src/powai_uav_bringup/models"
cd "$GZSIM"
for i in 1 2 3 4 5; do
  echo "Starting Gazebo, attempt $i"
  start=$(date +%s)
  "$GZSIM/bin/pixi" run --manifest-path "$GZSIM/pixi.toml" gz sim -s -r -v 3 \
    "$GZSIM/uav_ws/src/powai_world/worlds/$WORLD.sdf" >> "$GZSIM/uav_ws/server.log" 2>&1 && exit 0
  [ $(( $(date +%s) - start )) -gt 30 ] && exit 0  # it ran for a while: not a startup crash
done
exit 1
