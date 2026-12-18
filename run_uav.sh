#!/usr/bin/env bash
# Starts Gazebo and the bridge, then flies the drone. Run build_uav.sh first.
#   run_uav.sh            fly the drone yourself (WASD)
#   run_uav.sh square     take off, fly a square, land
#   run_uav.sh track      YOLO finds a second drone on the camera and follows it
# Set NOVIEW=1 to skip Gazebo's own 3D window. Logs of every program: $GZSIM/uav_ws/run_logs/
export GZSIM="${GZSIM:-$HOME/gzsim}"
FIRST="${1:-}"
[ $# -gt 0 ] && shift
REST=("$@")
DEMO=fly PKG=powai_flight NODE=teleop WORLD=powai_uav
case "$FIRST" in
  square) DEMO=square NODE=square_demo ;;
  track) DEMO=track PKG=powai_planner NODE=planner WORLD=powai_uav_target ;;
esac
export DEMO GZ_PARTITION=powai GZ_IP=127.0.0.1
export FASTRTPS_DEFAULT_PROFILES_FILE="$GZSIM/uav_ws/fastdds.xml"
export RCUTILS_LOGGING_USE_STDOUT=1 RCUTILS_LOGGING_BUFFERED_STREAM=0 PYTHONUNBUFFERED=1
SETUP="$GZSIM/uav_ws/install/local_setup.bash"
PIXI=("$GZSIM/bin/pixi" run --manifest-path "$GZSIM/pixi.toml")
LOGS="$GZSIM/uav_ws/run_logs"
mkdir -p "$LOGS"
printf '\033]0;Powai drone\007'  # the keyboard reader looks for this window title

pids=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null; done
  sleep 1
  for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
}
trap cleanup EXIT INT TERM
background() {  # name command...: own process group, output in a log file
  local name="$1"; shift
  setsid "$@" > "$LOGS/$name.log" 2>&1 &
  pids+=($!)
}
ros() {  # name "ros2 command"
  background "$1" "${PIXI[@]}" bash -c "source '$SETUP' && $2"
}

background server bash "$GZSIM/uav_ws/serve_uav.sh" "$WORLD"
sleep 10
[ -z "$NOVIEW" ] && background view bash "$GZSIM/uav_ws/view_uav.sh"
ros bridge "ros2 launch powai_uav_bringup sim.launch.py demo:=$DEMO"
EXTRA="${REST[*]}"
if [ "$DEMO" = track ]; then
  MODEL="$GZSIM/models/drone-yolo11n/best.onnx"
  if [ ! -f "$MODEL" ]; then
    echo "The drone detector model is missing. Run start.sh once to download it." >&2
    exit 1
  fi
  ros detector "ros2 run powai_detector detector --ros-args -p use_sim_time:=true -p model_path:=$MODEL $EXTRA"
  ros flight "ros2 run powai_flight flight --ros-args -p use_sim_time:=true"
  EXTRA=""
fi
ros recorder "ros2 run powai_detector recorder"
ros annotate "ros2 run powai_detector annotate"
ros viewer "ros2 run powai_detector viewer"
echo "Waiting for the drone. Press Ctrl+C to stop. Logs: $LOGS"
"${PIXI[@]}" bash -c "source '$SETUP' && ros2 run $PKG $NODE --ros-args -p use_sim_time:=true $EXTRA"
