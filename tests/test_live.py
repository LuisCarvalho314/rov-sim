"""Live mode without Kit or ROS: the Kit-free logic, the ROS contract points (with fakes) and --live rules."""
from __future__ import annotations

import contextlib
import enum
import io
import math
import os
import sys
import types
import unittest
from unittest import mock

from rov_sim import cli, live
from rov_sim.rosbag import contract
from tests import rosbag_fakes

ROS_ENV = {"ROS_DOMAIN_ID": "42", "RMW_IMPLEMENTATION": "rmw_zenoh_cpp"}
ROBOT = {"position_m": [-3.1, 0.0, 1.35], "rotation_xyz_deg": [0.0, 0.0, 90.0]}


class FakePublisher:
    def __init__(self, log, topic, qos):
        self.log, self.topic, self.qos = log, topic, qos

    def publish(self, message):
        self.log.append((self.topic, message))


class FakeNode:
    def __init__(self, name):
        self.name, self.published, self.publishers, self.subscriptions = name, [], {}, []
        self.destroyed = False

    def create_publisher(self, cls, topic, qos):
        self.publishers[topic] = FakePublisher(self.published, topic, qos)
        return self.publishers[topic]

    def create_subscription(self, cls, topic, callback, qos):
        self.subscriptions.append((cls, topic, callback, qos))

    def destroy_node(self):
        self.destroyed = True


def fake_rclpy(fail_on_publisher=False):
    rclpy = types.ModuleType("rclpy")
    rclpy.calls, rclpy.nodes = [], []

    def create_node(name):
        node = FakeNode(name)
        if fail_on_publisher:
            node.create_publisher = mock.Mock(side_effect=RuntimeError("publisher failed"))
        rclpy.nodes.append(node)
        return node

    rclpy.init = lambda: rclpy.calls.append("init")
    rclpy.try_shutdown = lambda: rclpy.calls.append("shutdown")
    rclpy.create_node = create_node
    rclpy.spin_once = lambda node, timeout_sec: rclpy.calls.append(("spin_once", timeout_sec))
    qos = types.ModuleType("rclpy.qos")
    qos.ReliabilityPolicy = enum.Enum("ReliabilityPolicy", "RELIABLE BEST_EFFORT")
    qos.DurabilityPolicy = enum.Enum("DurabilityPolicy", "TRANSIENT_LOCAL VOLATILE")
    qos.QoSProfile = lambda depth, reliability, durability: types.SimpleNamespace(
        depth=depth, reliability=reliability, durability=durability)
    rclpy.qos = qos
    return rclpy, {"rclpy": rclpy, "rclpy.qos": qos}


def started(env=ROS_ENV, now_s=100.0, **rclpy_options):
    rclpy, modules = fake_rclpy(**rclpy_options)
    with mock.patch.dict(sys.modules, modules), mock.patch.dict(os.environ, env, clear=True), \
            contextlib.redirect_stdout(io.StringIO()):
        state = live.start(rosbag_fakes.make_deps(), rosbag_fakes.calibration(), ROBOT, now_s)
    return state, rclpy


def twist(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    message = rosbag_fakes.Twist()
    message.linear.x, message.linear.y, message.linear.z = x, y, z
    message.angular.x, message.angular.y, message.angular.z = roll, pitch, yaw
    return message


class KinematicsTest(unittest.TestCase):
    def test_active_velocity_expires_after_the_timeout(self):
        command = (1.0, 0.0, 0.0, 0.5)
        self.assertEqual(live.active_velocity(command, None, 5.0, 0.5), live.STOPPED)
        self.assertEqual(live.active_velocity(command, 5.0, 5.5, 0.5), command)
        self.assertEqual(live.active_velocity(command, 5.0, 5.5001, 0.5), live.STOPPED)

    def test_integrate_rotates_body_velocity_by_yaw_over_the_measured_step(self):
        x, y, z, yaw = live.integrate((1.0, 2.0, 3.0, math.pi / 2), (1.0, 0.0, -0.5, 0.2), 0.5)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 2.5)
        self.assertAlmostEqual(z, 2.75)
        self.assertAlmostEqual(yaw, math.pi / 2 + 0.1)
        x, y, _, _ = live.integrate((0.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0), 2.0)
        self.assertAlmostEqual((x, y), (0.0, 2.0))

    def test_on_command_keeps_the_latest_finite_command(self):
        state, _ = started()
        with contextlib.redirect_stdout(io.StringIO()) as out:
            live.on_command(state, twist(x=0.3, yaw=0.1), 101.0)
            live.on_command(state, twist(x=float("nan")), 102.0)
            live.on_command(state, twist(roll=0.2), 103.0)
            live.on_command(state, twist(pitch=0.2), 104.0)
        self.assertEqual(state.command, live.STOPPED)
        self.assertEqual(state.received_s, 104.0)
        self.assertEqual(out.getvalue().count("non-finite"), 1)
        self.assertEqual(out.getvalue().count("roll and pitch are held"), 1)

    def test_step_uses_measured_dt_and_returns_stamp_since_start(self):
        state, _ = started(now_s=100.0)
        live.on_command(state, twist(x=1.0), 100.0)
        position, rotation, stamp = live.step(state, 100.25)
        self.assertAlmostEqual(position[0], -3.1)  # Yaw 90 deg: surge moves along world +Y.
        self.assertAlmostEqual(position[1], 0.25)
        self.assertEqual(rotation[:2], (0.0, 0.0))
        self.assertAlmostEqual(rotation[2], 90.0)
        self.assertAlmostEqual(stamp, 0.25)
        position, _, _ = live.step(state, 101.0)  # Command expired at 100.5: no motion.
        self.assertAlmostEqual(position[1], 0.25)

    def test_report_prints_once_per_second_with_status(self):
        state, _ = started(now_s=100.0)
        live.step(state, 100.1)
        self.assertIsNone(live.report(state, 100.5, 0))
        with contextlib.redirect_stdout(io.StringIO()):
            line = live.report(state, 101.0, 2)
        self.assertIn("stopped (no command)", line)
        self.assertIn("retries 2", line)
        live.on_command(state, twist(x=0.2), 101.9)
        live.step(state, 101.1)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertIn("moving", live.report(state, 102.0, 0))
        live.step(state, 103.0)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertIn("stopped (expired)", live.report(state, 103.0, 0))
        live.on_command(state, twist(), 104.0)
        live.step(state, 103.1)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertIn("stopped (zero command)", live.report(state, 104.1, 0))


class RosContractTest(unittest.TestCase):
    def test_start_creates_six_publishers_depth_one_cmd_vel_and_tf_static(self):
        state, rclpy = started()
        node = rclpy.nodes[0]
        self.assertEqual(node.name, "rov_sim_live")
        self.assertEqual(set(node.publishers), {contract.LEFT_IMAGE, contract.RIGHT_IMAGE, contract.LEFT_INFO,
                                                contract.RIGHT_INFO, contract.TF_STATIC, live.CLOCK})
        self.assertEqual(node.publishers[contract.TF_STATIC].qos.durability.name, "TRANSIENT_LOCAL")
        self.assertEqual(node.publishers[contract.LEFT_IMAGE].qos.depth, 10)
        [(cls, topic, _, qos)] = node.subscriptions
        self.assertEqual((cls, topic, qos.depth), (rosbag_fakes.Twist, "/cmd_vel", 1))
        self.assertEqual([topic for topic, _ in node.published], [contract.TF_STATIC])
        self.assertEqual(state.pose[:3], (-3.1, 0.0, 1.35))

    def test_publish_stamps_five_messages_alike_with_clock_first(self):
        state, rclpy = started()
        node = rclpy.nodes[0]
        node.published.clear()
        live.publish(state, rosbag_fakes.frames(), 12.345678901)
        topics = [topic for topic, _ in node.published]
        self.assertEqual(topics[0], live.CLOCK)
        self.assertEqual(sorted(topics[1:]), sorted([contract.LEFT_IMAGE, contract.RIGHT_IMAGE,
                                                     contract.LEFT_INFO, contract.RIGHT_INFO]))
        stamps = {(m.clock.sec, m.clock.nanosec) if topic == live.CLOCK else (m.header.stamp.sec, m.header.stamp.nanosec)
                  for topic, m in node.published}
        self.assertEqual(stamps, {(12, 345678901)})

    def test_cmd_vel_callback_times_commands_with_kits_monotonic_clock(self):
        # Twist carries no stamp: expiry must not depend on the sender's (WSL) clocks.
        state, rclpy = started()
        [(_, _, callback, _)] = rclpy.nodes[0].subscriptions
        with mock.patch.object(live.time, "monotonic", return_value=1234.5):
            callback(twist(x=0.4))
        self.assertEqual((state.command[0], state.received_s), (0.4, 1234.5))

    def test_spin_runs_once_without_waiting(self):
        state, rclpy = started()
        live.spin(state)
        self.assertEqual(rclpy.calls[-1], ("spin_once", 0))

    def test_start_refuses_unset_domain_or_other_rmw(self):
        for env in ({"RMW_IMPLEMENTATION": "rmw_zenoh_cpp"}, {"ROS_DOMAIN_ID": "42"},
                    {"ROS_DOMAIN_ID": "42", "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}):
            with self.subTest(env=env), self.assertRaises(RuntimeError):
                started(env=env)

    def test_failed_start_after_init_shuts_rclpy_down(self):
        rclpy, modules = fake_rclpy(fail_on_publisher=True)
        with mock.patch.dict(sys.modules, modules), mock.patch.dict(os.environ, ROS_ENV, clear=True), \
                self.assertRaisesRegex(RuntimeError, "publisher failed"):
            live.start(rosbag_fakes.make_deps(), rosbag_fakes.calibration(), ROBOT, 0.0)
        self.assertEqual(rclpy.calls, ["init", "shutdown"])
        self.assertTrue(rclpy.nodes[0].destroyed)

    def test_stop_destroys_the_node_and_shuts_down(self):
        state, rclpy = started()
        live.stop(state)
        self.assertTrue(rclpy.nodes[0].destroyed)
        self.assertEqual(rclpy.calls[-1], "shutdown")


class LiveCliTest(unittest.TestCase):
    def parse_error(self, argv):
        with contextlib.redirect_stderr(io.StringIO()) as err, self.assertRaises(SystemExit):
            cli.parse_args(argv)
        return err.getvalue()

    def test_live_with_frames_zero_is_accepted(self):
        self.assertTrue(cli.parse_args(["--live", "--frames", "0"]).live)

    def test_live_requires_frames_zero(self):
        for argv in (["--live"], ["--live", "--frames", "5"]):
            with self.subTest(argv=argv):
                self.assertIn("--live requires --frames 0", self.parse_error(argv))

    def test_each_rejected_flag_is_named(self):
        values = {"--experiment": ["change_detection"]}
        for flag in cli.LIVE_REJECTED:
            with self.subTest(flag=flag):
                message = self.parse_error(["--live", "--frames", "0", flag, *values.get(flag, [])])
                self.assertIn(f"--live cannot be combined with {flag}", message)


if __name__ == "__main__":
    unittest.main()
