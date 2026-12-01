"""Real DDS bridge test: observed poses -> full pose forecast, equals offline."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry, Path as ROSPath
from std_msgs.msg import String
from rclpy.time import Time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from uav_dynamics import Config, DynamicsEstimator
from uav_dynamics.geometry import exp, quaternion


def main():
    environment = dict(os.environ)
    environment["PYTHONPATH"] = (
        str(Path(__file__).resolve().parents[1])
        + os.pathsep
        + environment.get("PYTHONPATH", "")
    )
    child = subprocess.Popen(
        [
            sys.executable,
            "-m",
            "uav_dynamics.ros_node",
            "--ros-args",
            "-p",
            "warmup:=0.3",
            "-p",
            "observation_topic:=/dynamics_test/observation",
            "-p",
            "prediction_topic:=/dynamics_test/prediction",
        ],
        env=environment,
    )
    node = None
    try:
        rclpy.init()
        node = rclpy.create_node("dynamics_smoke_observer")
        publisher = node.create_publisher(Odometry, "/dynamics_test/observation", 50)
        received, inputs = [], []
        subscription = node.create_subscription(
            ROSPath, "/dynamics_test/prediction", received.append, 10
        )
        input_subscription = node.create_subscription(
            String, "/dynamics/estimated_inputs", inputs.append, 10
        )

        def spin_until(condition, seconds=15):
            deadline = time.monotonic() + seconds
            while not condition() and time.monotonic() < deadline:
                if child.poll() is not None:
                    raise RuntimeError(f"Bridge exited: {child.returncode}")
                rclpy.spin_once(node, timeout_sec=0.02)
            assert condition(), "Timed out waiting for ROS bridge"

        spin_until(lambda: publisher.get_subscription_count() > 0)
        estimator = DynamicsEstimator(Config(warmup=0.3))
        expected = {}
        # Every update after warmup is .1 s apart, hence every one forecasts.
        for i in range(21):
            stamp = 100.0 + i * 0.1
            xyz = np.array(
                [0.1 * np.sin(i * 0.1), 0.2 * np.cos(i * 0.1), 2.0 + 0.01 * i]
            )
            q = quaternion(
                exp([0.02 * np.sin(i * 0.1), 0.03 * np.cos(i * 0.1), 0.01 * i])
            )
            message = Odometry()
            message.header.frame_id = "map"
            message.header.stamp = Time(nanoseconds=round(stamp * 1e9)).to_msg()
            (
                message.pose.pose.position.x,
                message.pose.pose.position.y,
                message.pose.pose.position.z,
            ) = map(float, xyz)
            (
                message.pose.pose.orientation.w,
                message.pose.pose.orientation.x,
                message.pose.pose.orientation.y,
                message.pose.pose.orientation.z,
            ) = map(float, q)
            estimator.update(stamp, xyz, q)
            publisher.publish(message)
            if estimator.ready:
                expected[round(stamp, 6)] = estimator.predict(0.1, 20)
            rclpy.spin_once(node, timeout_sec=0.01)
        spin_until(
            lambda: any(
                abs(Time.from_msg(p.header.stamp).nanoseconds / 1e9 - 102.0) < 1e-6
                for p in received
            )
        )
        assert inputs
        maximum = 0.0
        for path in received:
            origin = Time.from_msg(path.header.stamp).nanoseconds / 1e9
            if round(origin, 6) not in expected:
                continue
            forecast = expected[round(origin, 6)]
            assert len(path.poses) == 20 and path.header.frame_id == "map"
            actual = np.array(
                [
                    [p.pose.position.x, p.pose.position.y, p.pose.position.z]
                    for p in path.poses
                ]
            )
            qactual = np.array(
                [
                    [
                        p.pose.orientation.w,
                        p.pose.orientation.x,
                        p.pose.orientation.y,
                        p.pose.orientation.z,
                    ]
                    for p in path.poses
                ]
            )
            np.testing.assert_allclose(actual, forecast["position"], atol=1e-9)
            np.testing.assert_allclose(qactual, forecast["quaternion"], atol=1e-9)
            maximum = max(maximum, float(np.abs(actual - forecast["position"]).max()))
            for i, p in enumerate(path.poses):
                assert (
                    abs(
                        Time.from_msg(p.header.stamp).nanoseconds / 1e9
                        - (origin + (i + 1) * 0.1)
                    )
                    < 1e-6
                )
        print(
            f"Dynamics DDS passed: 21 poses, {len(received)} forecasts, max position replay difference {maximum:.3g} m"
        )
    finally:
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=10)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
