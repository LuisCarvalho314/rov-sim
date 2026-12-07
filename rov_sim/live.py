"""Live ROS 2 operation: publish processed stereo, camera info, /clock and /tf_static; follow /cmd_vel.

Plain functions and one state record. application.py calls spin() and step() before the
scene update, and publish() and report() after the stereo pair is acquired; ROS callbacks run
only inside spin(), on the loop's own thread. rclpy and the message classes come from
rov_sim.rosbag.deps.load() (imported inside start()), so CPU tests pass fakes.
Stamps are simulation time: monotonic seconds since start(); elapsed time and command expiry
use the same monotonic clock. See rov_ws live-ros-operation.md, sections 3 and 4.1.
"""
from __future__ import annotations

import math
import os
import time
from dataclasses import dataclass, field

from rov_sim.rosbag import contract
from rov_sim.rosbag.writer import camera_info_message, image_message, static_transform_message

NODE_NAME = "rov_sim_live"
CLOCK = "/clock"
CMD_VEL = "/cmd_vel"
CLOCK_TYPE = "rosgraph_msgs/msg/Clock"
TWIST_TYPE = "geometry_msgs/msg/Twist"
COMMAND_TIMEOUT_S = 0.5  # Provisional for Stage 0b; Stage 1 sets it from measured autorepeat (D-10).
STOPPED = (0.0, 0.0, 0.0, 0.0)


@dataclass
class LiveState:
    rclpy: object
    node: object
    messages: dict           # ROS type name -> message class, from deps.load()
    publishers: dict         # topic -> publisher
    infos: dict              # side -> prebuilt CameraInfo
    size: tuple              # (width, height)
    pose: tuple              # (x, y, z, yaw_rad), world frame
    roll_pitch_deg: tuple    # held from the configured initial pose
    start_s: float
    previous_s: float
    command: tuple = STOPPED  # (vx, vy, vz, wz) body frame, latest accepted /cmd_vel
    received_s: float | None = None
    warned_roll_pitch: bool = False
    counters: dict = field(default_factory=dict)


def _qos(rclpy_qos, spec):
    return rclpy_qos.QoSProfile(
        depth=spec["depth"],
        reliability=(rclpy_qos.ReliabilityPolicy.RELIABLE if spec["reliability"] == "reliable"
                     else rclpy_qos.ReliabilityPolicy.BEST_EFFORT),
        durability=(rclpy_qos.DurabilityPolicy.TRANSIENT_LOCAL if spec["durability"] == "transient_local"
                    else rclpy_qos.DurabilityPolicy.VOLATILE))


def _stamp(header_time, stamp_s):
    header_time.sec, header_time.nanosec = divmod(round(stamp_s * 1e9), 10**9)


def start(ros, calibration, robot_cfg, now_s):
    """Initialise rclpy, the node, six publishers and the depth-1 /cmd_vel subscription."""
    if not os.environ.get("ROS_DOMAIN_ID"):
        raise RuntimeError("Live mode needs ROS_DOMAIN_ID set to the simulation domain (D-12)")
    if os.environ.get("RMW_IMPLEMENTATION") != "rmw_zenoh_cpp":
        raise RuntimeError("Live mode needs RMW_IMPLEMENTATION=rmw_zenoh_cpp (D-1); found "
                           f"{os.environ.get('RMW_IMPLEMENTATION')!r}. Leave ROS_DISTRO unset so "
                           "Isaac Sim's setup_ros_env.bat selects it.")
    import rclpy
    from rclpy import qos as rclpy_qos

    rclpy.init()
    node = None
    try:
        node = rclpy.create_node(NODE_NAME)
        messages = ros.messages
        clock_qos = {"reliability": "reliable", "durability": "volatile", "depth": 1}
        publishers = {topic: node.create_publisher(messages[ros_type], topic, _qos(rclpy_qos, contract.QOS[topic]))
                      for topic, ros_type in contract.TOPICS if topic not in (contract.POSE, contract.TF)}
        publishers[CLOCK] = node.create_publisher(messages[CLOCK_TYPE], CLOCK, _qos(rclpy_qos, clock_qos))
        x, y, z = (float(value) for value in robot_cfg["position_m"])
        roll, pitch, yaw = (float(value) for value in robot_cfg["rotation_xyz_deg"])
        width, height = (int(value) for value in calibration["resolution_wh"])
        state = LiveState(rclpy=rclpy, node=node, messages=messages, publishers=publishers,
                          infos={side: camera_info_message(messages, calibration, side) for side in contract.SIDE_FRAMES},
                          size=(width, height), pose=(x, y, z, math.radians(yaw)), roll_pitch_deg=(roll, pitch),
                          start_s=now_s, previous_s=now_s)
        _reset_counters(state, now_s)
        node.create_subscription(messages[TWIST_TYPE], CMD_VEL,
                                 lambda twist: on_command(state, twist, time.monotonic()),
                                 _qos(rclpy_qos, clock_qos))  # Depth 1: the newest command only.
        tf_static = static_transform_message(messages, calibration)
        _stamp(tf_static.transforms[0].header.stamp, 0.0)
        publishers[contract.TF_STATIC].publish(tf_static)
        print(f"[Live] node {NODE_NAME}: ROS_DOMAIN_ID={os.environ['ROS_DOMAIN_ID']}, "
              f"command timeout {COMMAND_TIMEOUT_S} s", flush=True)
        return state
    except BaseException:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        raise


def spin(state):
    """Run pending callbacks once without waiting; with depth 1 that is at most the newest /cmd_vel."""
    state.rclpy.spin_once(state.node, timeout_sec=0)


def on_command(state, twist, now_s):
    linear, angular = twist.linear, twist.angular
    values = (linear.x, linear.y, linear.z, angular.x, angular.y, angular.z)
    if not all(math.isfinite(value) for value in values):
        print(f"[Live] ignored non-finite /cmd_vel {values}", flush=True)
        return
    if (angular.x or angular.y) and not state.warned_roll_pitch:
        state.warned_roll_pitch = True
        print("[Live] /cmd_vel angular.x and angular.y are ignored: roll and pitch are held", flush=True)
    state.command = (float(linear.x), float(linear.y), float(linear.z), float(angular.z))
    state.received_s = now_s


def active_velocity(command, received_s, now_s, timeout_s):
    """The command while it is fresh; zero before the first command and after expiry."""
    if received_s is None or now_s - received_s > timeout_s:
        return STOPPED
    return command


def integrate(pose, velocity, dt_s):
    """Explicit Euler: body-frame velocity rotated by the current yaw into world X/Y."""
    x, y, z, yaw = pose
    vx, vy, vz, wz = velocity
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    return (x + (cos_yaw * vx - sin_yaw * vy) * dt_s, y + (sin_yaw * vx + cos_yaw * vy) * dt_s,
            z + vz * dt_s, yaw + wz * dt_s)


def step(state, now_s):
    """Advance the pose over the measured step; returns (position_m, rotation_xyz_deg, stamp_s)."""
    dt_s = now_s - state.previous_s
    velocity = active_velocity(state.command, state.received_s, now_s, COMMAND_TIMEOUT_S)
    state.pose = integrate(state.pose, velocity, dt_s)
    state.previous_s = now_s
    counters = state.counters
    counters["steps"] += 1
    counters["interval_sum_s"] += dt_s
    counters["interval_max_s"] = max(counters["interval_max_s"], dt_s)
    x, y, z, yaw = state.pose
    return (x, y, z), (*state.roll_pitch_deg, math.degrees(yaw)), now_s - state.start_s


def publish(state, pair, stamp_s):
    """Publish /clock, then both images and camera infos, all with the same stamp."""
    begin = time.perf_counter()
    width, height = state.size
    clock = state.messages[CLOCK_TYPE]()
    _stamp(clock.clock, stamp_s)
    state.publishers[CLOCK].publish(clock)
    for side, topic in contract.IMAGE_TOPICS.items():
        image = image_message(state.messages, side, pair[side], width, height)
        info = state.infos[side]
        _stamp(image.header.stamp, stamp_s)
        _stamp(info.header.stamp, stamp_s)
        state.publishers[topic].publish(image)
        state.publishers[contract.INFO_TOPICS[side]].publish(info)
    elapsed_ms = (time.perf_counter() - begin) * 1000.0
    state.counters["publish_ms_sum"] += elapsed_ms
    state.counters["publish_ms_max"] = max(state.counters["publish_ms_max"], elapsed_ms)


def status(state, now_s):
    if state.received_s is None:
        return "stopped (no command)"
    if now_s - state.received_s > COMMAND_TIMEOUT_S:
        return "stopped (expired)"
    return "stopped (zero command)" if state.command == STOPPED else "moving"


def report(state, now_s, retries):
    """Accumulate readiness retries; once per second return and print one status line."""
    counters = state.counters
    counters["retries"] += retries
    elapsed = now_s - counters["since_s"]
    if elapsed < 1.0 or not counters["steps"]:
        return None
    steps = counters["steps"]
    age = "-" if state.received_s is None else f"{now_s - state.received_s:.2f} s"
    line = (f"[Live] {steps / elapsed:.2f} pairs/s, step mean {counters['interval_sum_s'] / steps * 1000:.0f} ms "
            f"max {counters['interval_max_s'] * 1000:.0f} ms, retries {counters['retries']}, command age {age}, "
            f"{status(state, now_s)}, publish mean {counters['publish_ms_sum'] / steps:.1f} ms "
            f"max {counters['publish_ms_max']:.1f} ms")
    print(line, flush=True)
    _reset_counters(state, now_s)
    return line


def _reset_counters(state, now_s):
    state.counters = {"since_s": now_s, "steps": 0, "retries": 0, "interval_sum_s": 0.0, "interval_max_s": 0.0,
                      "publish_ms_sum": 0.0, "publish_ms_max": 0.0}


def stop(state):
    """Destroy the node and shut rclpy down; called from application.py's finally."""
    state.node.destroy_node()
    state.rclpy.try_shutdown()
