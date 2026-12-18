#!/usr/bin/env bash
# One step on Linux (x86_64): installs what is missing, builds, and starts the drones.
#   bash start.sh            two-drone demo (YOLO finds the other drone and follows it)
#   bash start.sh fly        fly one drone yourself
#   bash start.sh square     take off, fly a square, land
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GZSIM="${GZSIM:-$HOME/gzsim}"
ARGS=("$@")
[ $# -eq 0 ] && ARGS=(track)

echo
echo " Chakravyuh drone simulation (${ARGS[*]})"
echo " First run: downloads about 5 GB and takes 10 to 30 minutes. Keep this window open."
echo " Then you should see: Gazebo's 3D window, a \"Drone camera + YOLO\" panel in its top-left"
echo " corner, and two drones that meet after about 3 minutes with a green box on the other one."
echo " Keys in the Gazebo window: W A S D R F Q E fly, X autopilot, M metrics. Ctrl+C here to stop."
echo

if [ "$(uname -m)" != "x86_64" ]; then
  echo "This setup is locked for x86_64 Linux only; this machine is $(uname -m)." >&2
  exit 1
fi
mkdir -p "$GZSIM/bin" "$GZSIM/tmp"
export TMPDIR="$GZSIM/tmp"
PIXI="$GZSIM/bin/pixi"
if [ ! -x "$PIXI" ]; then
  echo "Downloading pixi, the installer for ROS 2 and Gazebo..."
  curl -L --fail -o "$GZSIM/bin/pixi.tar.gz" \
    https://github.com/prefix-dev/pixi/releases/latest/download/pixi-x86_64-unknown-linux-musl.tar.gz
  tar -xzf "$GZSIM/bin/pixi.tar.gz" -C "$GZSIM/bin"
  chmod +x "$PIXI"
fi
echo "Checking ROS 2 and Gazebo. The first time takes a while and needs internet."
cp "$HERE/pixi.toml" "$HERE/pixi.lock" "$GZSIM/"
"$PIXI" install --frozen --manifest-path "$GZSIM/pixi.toml"

MODEL="$GZSIM/models/drone-yolo11n/best.onnx"
SHA=63ec239e004cdb416a8e0f3296af387dc82702b14f0d63f1548c70d96bed72e8
mkdir -p "$GZSIM/models/drone-yolo11n"
if [ ! -f "$MODEL" ]; then
  echo "Downloading the drone detector, 11 MB, AGPL-3.0, huggingface.co/greatkoko/drone-detection-yolo11n"
  curl -L --fail -o "$MODEL" \
    https://huggingface.co/greatkoko/drone-detection-yolo11n/resolve/201c0afc41b7a900809fa462ca5b8483ac945d12/best.onnx
fi
if ! echo "$SHA  $MODEL" | sha256sum -c --quiet -; then
  echo "The downloaded model does not match the expected file. Delete it and try again: $MODEL" >&2
  exit 1
fi
bash "$HERE/build_uav.sh"
exec bash "$HERE/run_uav.sh" "${ARGS[@]}"
