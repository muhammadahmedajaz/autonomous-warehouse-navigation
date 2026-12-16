import sys
import json
import math
import time
import re
import subprocess
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

BASE = Path(__file__).resolve().parents[1]
OUT = BASE / "results/10_validation"
OUT.mkdir(parents=True, exist_ok=True)

TRIAL = sys.argv[1]
FILE = OUT / f"{TRIAL}.json"

if FILE.exists():
    sys.exit("Trial already exists. Use a new trial name.")

rclpy.init()
node = Node("warehouse_mission_controller")

client = ActionClient(
    node, NavigateToPose, "/navigate_to_pose"
)

state = {
    "clock": None,
    "v": None,
    "w": None,
    "odom_wall": 0
}

report = {
    "trial": TRIAL,
    "success": False,
    "navigation_legs": [],
    "cargo_events": [],
    "failure": None
}

def save():
    FILE.write_text(json.dumps(report, indent=2))

def clock_cb(msg):
    state["clock"] = (
        msg.clock.sec + msg.clock.nanosec / 1e9
    )

def odom_cb(msg):
    state["v"] = msg.twist.twist.linear.x
    state["w"] = msg.twist.twist.angular.z
    state["odom_wall"] = time.monotonic()

node.create_subscription(
    Clock, "/clock", clock_cb,
    qos_profile_sensor_data
)

node.create_subscription(
    Odometry, "/odom", odom_cb,
    qos_profile_sensor_data
)

def require(condition, message):
    if not condition:
        raise RuntimeError(message)

def wait(future, timeout=120):
    deadline = time.monotonic() + timeout

    while not future.done():
        require(time.monotonic() < deadline,
                "ROS request timed out")
        rclpy.spin_once(node, timeout_sec=0.2)

    return future.result()

def command(args):
    result = subprocess.run(
        args, capture_output=True,
        text=True, timeout=90
    )

    require(result.returncode == 0,
            result.stderr or result.stdout)

    return result.stdout

def settle(seconds=1.0):
    deadline = time.monotonic() + 90

    while state["clock"] is None:
        require(time.monotonic() < deadline,
                "Simulation clock unavailable")
        rclpy.spin_once(node, timeout_sec=0.2)

    start = state["clock"]

    while state["clock"] - start < seconds:
        require(time.monotonic() < deadline,
                "Simulation did not advance")
        rclpy.spin_once(node, timeout_sec=0.2)

def stationary():
    deadline = time.monotonic() + 90
    last_sample = state["odom_wall"]
    stable_since = None
    samples = 0

    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)

        if time.monotonic()-state["odom_wall"] > 2:
            stable_since = None
            samples = 0
            continue

        if state["odom_wall"] == last_sample:
            continue

        last_sample = state["odom_wall"]

        if (state["v"] is not None
            and state["w"] is not None
            and state["clock"] is not None
            and abs(state["v"]) < 0.01
            and abs(state["w"]) < 0.01):

            if stable_since is None:
                stable_since = state["clock"]

            samples += 1

            if samples >= 3 and state["clock"]-stable_since >= 0.5:
                print("Stationary condition verified", flush=True)
                return
        else:
            stable_since = None
            samples = 0

    raise RuntimeError("Stationary verification timed out")

def model_pose_once(name):
    text = command(["gz", "model", "-m", name, "--pose"])

    match = re.search(
        r"Pose \[ XYZ \(m\) \] \[ RPY \(rad\) \]:"
        r"\s*\[([^\]]+)\]\s*\[([^\]]+)\]",
        text
    )

    require(match is not None,
            f"Cannot read pose of {name}")

    xyz = [float(v) for v in match.group(1).split()]
    rpy = [float(v) for v in match.group(2).split()]

    return {
        "x": xyz[0],
        "y": xyz[1],
        "z": xyz[2],
        "yaw": rpy[2]
    }

def model_pose(name):
    last_error = None

    for attempt in range(1, 6):
        try:
            return model_pose_once(name)
        except (RuntimeError, subprocess.TimeoutExpired) as exc:
            last_error = exc

            print(
                f"Pose query retry {attempt}/5: {name}",
                flush=True
            )

            if attempt < 5:
                rclpy.spin_once(node, timeout_sec=0.2)
                time.sleep(1)

    raise RuntimeError(
        f"Pose retrieval failed for {name}: {last_error}"
    )

def set_pose(name, x, y, z, yaw=0.0):
    qz = math.sin(yaw/2)
    qw = math.cos(yaw/2)

    request = (
        f'name: "{name}", '
        f'position: {{x: {x}, y: {y}, z: {z}}}, '
        f'orientation: {{z: {qz}, w: {qw}}}'
    )

    text = command([
        "gz", "service",
        "-s", "/world/warehouse_showcase/set_pose",
        "--reqtype", "gz.msgs.Pose",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "10000",
        "--req", request
    ])

    require("data: true" in text,
            f"Pose update failed: {name}")

def dock_error(pose, x, y):
    return math.hypot(pose["x"]-x, pose["y"]-y)

def verify_dock(x, y):
    stationary()
    p = model_pose("warehouse_robot")
    error = dock_error(p, x, y)

    require(error <= 0.25,
            f"Physical docking error too large: {error}")

    return p

def verify_cargo(name, offset):
    p = model_pose("warehouse_robot")
    c = model_pose(name)

    ex = p["x"] - offset*math.sin(p["yaw"])
    ey = p["y"] + offset*math.cos(p["yaw"])
    ez = p["z"] + 0.18

    error = math.sqrt(
        (c["x"]-ex)**2 +
        (c["y"]-ey)**2 +
        (c["z"]-ez)**2
    )

    require(error < 0.04,
            f"{name} shifted or fell: {error:.3f} m")

    print(name, "deck offset error:", round(error, 4))

def load():
    p = verify_dock(-5.6, 0.0)

    models = command(["gz", "model", "--list"])

    for name, offset in [
        ("cargo_A", 0.10),
        ("cargo_B", -0.10)
    ]:
        x = p["x"] - offset*math.sin(p["yaw"])
        y = p["y"] + offset*math.cos(p["yaw"])
        z = p["z"] + 0.185

        if re.search(
            rf"^\s*-\s+{name}\s*$",
            models, re.MULTILINE
        ):
            set_pose(name, x, y, z, p["yaw"])
        else:
            command([
                "ros2", "run", "ros_gz_sim", "create",
                "-world", "warehouse_showcase",
                "-file", str(BASE/"models"/f"{name}.sdf"),
                "-name", name,
                "-x", str(x),
                "-y", str(y),
                "-z", str(z),
                "-Y", str(p["yaw"])
            ])

    settle(2.0)

    verify_cargo("cargo_A", 0.10)
    verify_cargo("cargo_B", -0.10)

    report["cargo_events"].append({
        "event": "loaded_both",
        "payload_kg": 2,
        "sim_time": state["clock"]
    })

    save()
    print("LOADED: 2 kg")

def unload(name, station, target, offset):
    verify_dock(*station)
    verify_cargo(name, offset)

    set_pose(name, target[0], target[1], 0.105)
    settle(2.0)

    p = model_pose(name)

    require(
        dock_error(p, *target) < 0.04
        and abs(p["z"]-0.10) < 0.03,
        f"Unloading verification failed: {name}"
    )

    report["cargo_events"].append({
        "event": f"unloaded_{name}",
        "position": p,
        "sim_time": state["clock"]
    })

    save()
    print("UNLOADED:", name)

def navigate(name, x, y, yaw, wx, wy):
    print("\nNAVIGATING:", name, flush=True)

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    goal.pose.pose.orientation.z = math.sin(yaw/2)
    goal.pose.pose.orientation.w = math.cos(yaw/2)

    fb = {"recoveries": 0}

    def feedback(msg):
        f = msg.feedback
        p = f.current_pose.pose.position

        fb["x"] = p.x
        fb["y"] = p.y
        fb["recoveries"] = max(
            fb["recoveries"], f.number_of_recoveries
        )
        fb["navigation_time_s"] = (
            f.navigation_time.sec +
            f.navigation_time.nanosec/1e9
        )

    start = time.monotonic()

    handle = wait(client.send_goal_async(
        goal, feedback_callback=feedback
    ))

    require(handle.accepted, "Navigation goal rejected")

    result_future = handle.get_result_async()

    try:
        result = wait(result_future, timeout=900)
    except RuntimeError:
        wait(handle.cancel_goal_async(), timeout=30)
        wait(result_future, timeout=60)
        raise

    leg = {
        "name": name,
        "action_status": result.status,
        "success": result.status == 4,
        "wall_time_s": time.monotonic()-start,
        "feedback": fb
    }

    report["navigation_legs"].append(leg)
    save()

    require(result.status == 4,
            f"Navigation failed: {name}")

    p = verify_dock(wx, wy)

    leg["world_pose"] = p
    leg["physical_goal_error_m"] = dock_error(p, wx, wy)

    if "x" in fb:
        leg["feedback_goal_error_m"] = math.hypot(
            fb["x"]-x, fb["y"]-y
        )

    save()

    print("ARRIVED:", name)
    print("SIM TIME:", fb.get("navigation_time_s"))
    print("PHYSICAL ERROR:", leg["physical_goal_error_m"])
    print("RECOVERIES:", fb["recoveries"])

def main():
    require(client.wait_for_server(timeout_sec=60),
            "Nav2 action server unavailable")

    stationary()

    start_sim = state["clock"]
    start_wall = time.monotonic()

    try:
        load()

        navigate("Delivery A",
                 11.15, 0.015, 0.0, 5.6, 0.0)

        verify_cargo("cargo_A", 0.10)
        verify_cargo("cargo_B", -0.10)

        unload("cargo_A",
               (5.6, 0.0), (6.15, -0.85), 0.10)

        navigate("Delivery B",
                 11.0, 2.46, math.pi/2, 5.45, 2.45)

        verify_cargo("cargo_B", -0.10)

        unload("cargo_B",
               (5.45, 2.45), (6.35, 2.95), -0.10)

        navigate("Return Home",
                 -0.05, -0.02, 0.0, -5.6, 0.0)

        for name, target in [
            ("cargo_A", (6.15, -0.85)),
            ("cargo_B", (6.35, 2.95))
        ]:
            p = model_pose(name)

            require(
                dock_error(p, *target) < 0.04
                and abs(p["z"]-0.10) < 0.03,
                f"Delivered cargo displaced: {name}"
            )

        report["success"] = True

    except Exception as exc:
        report["failure"] = str(exc)
        print("MISSION FAILED:", exc)

    finally:
        report["mission_sim_time_s"] = (
            state["clock"]-start_sim
        )

        report["mission_wall_time_s"] = (
            time.monotonic()-start_wall
        )

        report["total_recoveries"] = sum(
            leg["feedback"]["recoveries"]
            for leg in report["navigation_legs"]
        )

        save()

        print("\n===== MISSION SUMMARY =====")
        print(json.dumps(report, indent=2))

try:
    main()
except Exception as exc:
    report["failure"] = str(exc)
    save()
    print("MISSION FAILED:", exc)
finally:
    node.destroy_node()
    rclpy.shutdown()

sys.exit(0 if report["success"] else 1)
