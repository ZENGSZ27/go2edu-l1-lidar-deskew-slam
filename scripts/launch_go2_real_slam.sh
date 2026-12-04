#!/usr/bin/env bash
set -e
robot_model=go2_edu
case "${1:-}" in
    "") ;;
    --go2w) robot_model=go2w; shift ;;
    --help|-h) echo "Usage: bash $0 [--go2w]"; exit 0 ;;
    *) echo "Usage: bash $0 [--go2w]" >&2; exit 2 ;;
esac
if (( $# )); then
    echo "Usage: bash $0 [--go2w]" >&2
    exit 2
fi
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/../go2w_ws/scripts/competition_env.sh" real
ros_nodes="$(ros2 node list --no-daemon --spin-time 1.5)"
for node in /slam_toolbox /go2w_real_slam_bridge /go2w_competition_fsm /bt_navigator /go2w_cmd_vel_bridge; do
    if grep -Fxq "$node" <<< "$ros_nodes"; then
        echo "Stop the existing ROS launch before mapping: $node" >&2
        exit 1
    fi
done

export QT_X11_NO_MITSHM=1
if [[ "$robot_model" == go2_edu ]]; then
    model_dir="$(ros2 pkg prefix --share go2_edu_description)"
    description="$(cat "$model_dir/urdf/go2_description.urdf")"
else
    model_dir="$(ros2 pkg prefix --share go2w_description)"
    description="$(xacro "$model_dir/urdf/go2w_description.urdf.xacro")"
fi
pids=()
cleanup() {
    if (( ${#pids[@]} )); then
        kill -TERM "${pids[@]}" 2>/dev/null || true
        wait "${pids[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
"$(ros2 pkg prefix robot_state_publisher)/lib/robot_state_publisher/robot_state_publisher" --ros-args \
    -p "robot_description:=$description" &
pids+=($!)
"$(ros2 pkg prefix go2w_driver)/lib/go2w_driver/real_slam_bridge" --ros-args \
    --params-file "$script_dir/go2_real_slam_params.yaml" \
    -p robot_model:="$robot_model" &
pids+=($!)
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false \
    slam_params_file:="$script_dir/go2_real_slam_params.yaml" &
pids+=($!)
rviz2 -d "$script_dir/go2_real_slam.rviz"
