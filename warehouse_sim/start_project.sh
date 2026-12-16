#!/bin/bash
set -e

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=81
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

BASE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ORIG="$BASE/../src/my_robot_description"

mkdir -p "$BASE/runtime_logs"

cd "$BASE"

PIDS=()

start() {
    NAME="$1"
    shift
    setsid "$@" > "$BASE/runtime_logs/$NAME.log" 2>&1 &
    PIDS+=("$!")
}

cleanup() {
    for PID in "${PIDS[@]}"; do
        kill -TERM -- "-$PID" 2>/dev/null || true
    done
}

trap cleanup EXIT
trap 'exit 130' INT TERM

echo "Starting Gazebo..."
start gazebo gz sim -s -r -v 3 \
    "$ORIG/worlds/warehouse_showcase.sdf"

READY=0
for i in $(seq 1 30); do
    if timeout 5s gz service -l | grep -Fx \
        '/world/warehouse_showcase/create' >/dev/null; then
        READY=1
        break
    fi
    sleep 2
done

if [ "$READY" -ne 1 ]; then
    echo "Gazebo startup failed. Check runtime_logs."
    exit 1
fi

echo "Spawning robot at loading station..."
ros2 run ros_gz_sim create \
    -world warehouse_showcase \
    -file "$BASE/models/warehouse_robot_cep.sdf" \
    -name warehouse_robot \
    -x -5.6 -y 0 -z 0.15

echo "Starting ROS bridge..."
start bridge ros2 run ros_gz_bridge parameter_bridge \
    '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
    '/model/warehouse_robot/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
    '/model/warehouse_robot/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' \
    '/model/warehouse_robot/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model' \
    '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
    '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU' \
    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
    --ros-args \
    -r /model/warehouse_robot/odometry:=/odom \
    -r /model/warehouse_robot/tf:=/tf \
    -r /model/warehouse_robot/joint_state:=/joint_states

echo "Starting robot state publisher..."
start rsp ros2 run robot_state_publisher \
    robot_state_publisher --ros-args \
    -p robot_description:="$(cat "$ORIG/urdf/warehouse_robot_gazebo.urdf")" \
    -p use_sim_time:=true

python3 - <<'PY'
import yaml

with open("config/nav2_params.yaml") as f:
    data = yaml.safe_load(f)

data["amcl"]["ros__parameters"]["initial_pose"] = {
    "x": -0.05,
    "y": -0.02,
    "z": 0.0,
    "yaw": 0.0
}

with open("config/restart_params.yaml", "w") as f:
    yaml.safe_dump(data, f, sort_keys=False)
PY

echo "Verifying sensor communication..."

timeout 60s ros2 topic echo /scan --once --field header
timeout 60s ros2 topic echo /odom --once --field header

echo "Starting AMCL and Nav2..."
start nav2 ros2 launch "$BASE/launch/bringup_launch.py" \
    slam:=False \
    map:="$BASE/maps/warehouse_navigation.yaml" \
    params_file:="$BASE/config/restart_params.yaml" \
    use_sim_time:=true \
    autostart:=true \
    use_composition:=False

if [ -f "$BASE/config/warehouse.rviz" ]; then
    start rviz rviz2 -d "$BASE/config/warehouse.rviz" \
        --ros-args -p use_sim_time:=true
fi

echo "Startup requested."
echo "Check Nav2 readiness before sending goals."
echo "Logs: $BASE/runtime_logs"
echo "Press Ctrl+C to stop the project."

wait -n
