#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
# Use Ubuntu Python 3.12, not Conda's interpreter.
if [[ -n "${CONDA_PREFIX:-}" ]]; then
  echo 'Deactivate Conda first: conda deactivate'; exit 1
fi
source /opt/ros/jazzy/setup.bash
[[ -f worlds/football_arena.sdf ]] || { echo 'Missing worlds/football_arena.sdf. Install these scripts into your existing project.'; exit 1; }
/usr/bin/python3 -c 'import rclpy, cv2, cv_bridge, numpy, std_msgs' || { echo 'Missing ROS/OpenCV Python dependencies.'; exit 1; }
command -v gz >/dev/null
mkdir -p logs
pids=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  sleep 1
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
setsid gz sim -r worlds/football_arena.sdf >logs/gazebo.log 2>&1 & pids+=("$!")
ready=0
for ((i=0;i<30;i++)); do
  if gz service -l 2>/dev/null | grep -Fx '/world/football_arena/control' >/dev/null; then ready=1; break; fi
  sleep 1
done
[[ $ready == 1 ]] || { echo 'Gazebo control service unavailable; see logs/gazebo.log'; exit 1; }
setsid ros2 run ros_gz_bridge parameter_bridge \
 '/manual_car/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
 '/autonomous_car/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
 '/overhead_camera/image@sensor_msgs/msg/Image[gz.msgs.Image' >logs/bridge.log 2>&1 & pids+=("$!")
sleep 2
setsid /usr/bin/python3 scripts/autonomous_control.py >logs/controller.log 2>&1 & pids+=("$!")
/usr/bin/python3 scripts/keyboard_control.py
