#!/usr/bin/env bash

set -e

# Project directory
cd "$(dirname "$(realpath "$0")")"

source ~/ament_ws/install/setup.bash
source install/setup.bash

# Dry-run by default; enable real motion with --live.
MOTION=false

if [[ "${1:-}" == "--live" ]]; then
    MOTION=true
    : "${OPEN_RAD:?Set OPEN_RAD to your verified open-gripper angle}"
fi

LOG_DIR="$PWD/demo_logs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"

PIDS=()

cleanup() {
    for pid in "${PIDS[@]}"; do
        kill -INT -- "-$pid" 2>/dev/null || true
    done

    sleep 2

    for pid in "${PIDS[@]}"; do
        kill -TERM -- "-$pid" 2>/dev/null || true
    done
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

start_node() {
    local name="$1"
    shift

    setsid "$@" > "$LOG_DIR/$name.log" 2>&1 &
    PIDS+=("$!")
}

exit_dashboard() {
    if wait "$DASHBOARD_PID"; then
        exit 0
    fi
    echo "Dashboard failed. See $LOG_DIR/dashboard.log" >&2
    exit 1
}

wait_until() {
    for ((i=0; i<60; i++)); do
        if ! kill -0 "$DASHBOARD_PID" 2>/dev/null; then
            exit_dashboard
        fi
        if "$@"; then
            return 0
        fi
        sleep 1
    done

    echo "Startup check failed: $*"
    return 1
}

action_ready() {
    ros2 action info \
        /stretch_controller/follow_joint_trajectory \
        2>/dev/null | grep -q "Action servers: 1"
}

camera_ready() {
    ros2 topic info "$1" 2>/dev/null |
        grep -Eq "Publisher count: [1-9][0-9]*"
}

# Prevent duplicate gesture or motion controllers.
NODES="$(ros2 node list)"

if echo "$NODES" | grep -Eq \
    '/(pickup_controller|stretch_ack|handover_gesture|hand_raise_detector|hand_raise|delivery_dialogue|delivery_dashboard)$'; then
    echo "Existing demo nodes detected."
    echo "Stop the previous demo before continuing."
    exit 1
fi

start_node dashboard \
    ros2 run study_delivery delivery_dashboard --ros-args -p enable_motion:="$MOTION"
DASHBOARD_PID=${PIDS[-1]}

# 1. Stretch driver (live mode only)
if [[ "$MOTION" == "true" ]]; then
    if ! action_ready; then
        if echo "$NODES" | grep -q '/stretch_driver$'; then
            echo "Existing driver detected; waiting for action server."
        else
            start_node driver \
                ros2 launch stretch_core stretch_driver.launch.py
        fi
    fi

    wait_until action_ready

    timeout 10s ros2 topic echo /is_homed --once |
        grep -q "data: true" || {
            echo "Robot is not confirmed homed."
            exit 1
        }

    timeout 10s ros2 topic echo /mode --once |
        grep -q "data: position" || {
            echo "Robot is not confirmed in position mode."
            exit 1
        }
fi

# 2. RealSense camera
if ! camera_ready /camera/color/image_raw; then
    if ! echo "$NODES" | grep -Eq '^/camera(/|$)'; then
        start_node camera \
            ros2 launch stretch_core d435i_low_resolution.launch.py
    fi
fi

wait_until camera_ready /camera/color/image_raw
wait_until camera_ready /camera/color/image_raw/compressed

# 3. YOLO body gestures
start_node body_gestures \
    ros2 run study_delivery hand_raise --ros-args \
    -p image_topic:=/camera/color/image_raw \
    -p require_shirt_color:=true \
    -p dashboard_preview:=true \
    -p enable_delivery_demo:=true

# 4. MediaPipe hand gestures
start_node hand_gestures \
    ros2 run --prefix "$HOME/.venvs/stretch-gesture/bin/python" \
    study_delivery handover_gesture --ros-args \
    -p image_topic:=/camera/color/image_raw/compressed \
    -p model_path:="$PWD/models/gesture_recognizer.task" \
    -p rotate_clockwise:=true \
    -p dashboard_preview:=true \
    -p thumb_up_score:=0.55 \
    -p enable_delivery_demo:=true

# 5. Pickup and delivery controller
if [[ "$MOTION" == "true" ]]; then

    start_node controller \
        ros2 run study_delivery pickup_controller --ros-args \
        -p hand_raise_mode:=true \
        -p enable_motion:=true \
        -p enable_delivery_demo:=true \
        -p duration_seconds:=3.0 \
        -p 'ready_joints:=[joint_lift,joint_wrist_yaw,joint_wrist_pitch,joint_wrist_roll,joint_gripper_finger_left]' \
        -p 'ready_position:=[0.79415,1.4854,0.13959,-0.11658,0.64228]' \
        -p close_position:=-0.01 \
        -p release_position:="$OPEN_RAD"

else

    start_node controller \
        ros2 run study_delivery pickup_controller --ros-args \
        -p hand_raise_mode:=true \
        -p enable_motion:=false \
        -p enable_delivery_demo:=true

fi

if ! kill -0 "$DASHBOARD_PID" 2>/dev/null; then
    exit_dashboard
fi
if ! wait -n "${PIDS[@]}"; then
    echo "A demo process exited with an error. See $LOG_DIR." >&2
    exit 1
fi
