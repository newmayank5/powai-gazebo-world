#!/usr/bin/env bash
# Builds the ROS 2 packages into $GZSIM/uav_ws (same layout as the Windows build).
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GZSIM="${GZSIM:-$HOME/gzsim}"
OUT="$GZSIM/uav_ws"
PIXI=("$GZSIM/bin/pixi" run --manifest-path "$GZSIM/pixi.toml")
mkdir -p "$OUT/src"
for p in powai_uav_bringup powai_camera powai_detector powai_planner powai_flight powai_world; do
  rm -rf "$OUT/src/$p"
  cp -r "$HERE/src/$p" "$OUT/src/$p"
  find "$OUT/src/$p" -name __pycache__ -prune -exec rm -rf {} +
done
"${PIXI[@]}" python "$HERE/src/powai_uav_bringup/make_world.py" \
  "$HERE/src/powai_world/worlds/powai.sdf" "$HERE/src/powai_uav_bringup/models" "$OUT/src/powai_world/worlds"
cp "$HERE/src/powai_uav_bringup/follow_drone.py" "$HERE/serve_uav.sh" "$HERE/run_uav.sh" "$HERE/view_uav.sh" "$HERE/fastdds.xml" "$OUT/"
cd "$OUT"
"${PIXI[@]}" colcon --log-base "$OUT/log" build --base-paths "$OUT/src" --build-base "$OUT/build" --install-base "$OUT/install"
