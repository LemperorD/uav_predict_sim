"""Optional ROS2 bridge: /measurement_pose -> predicted pose Path + input estimates."""
import csv
import json
from dataclasses import fields

from .estimator import Config, DynamicsEstimator


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry, Path
    from std_msgs.msg import String
    from rclpy.node import Node
    from rclpy.time import Time
    from rclpy.executors import ExternalShutdownException

    class DynamicsNode(Node):
        def __init__(self):
            super().__init__("specific_input_predictor")
            settings = {}
            for f in fields(Config):
                if f.name != "inertia_ratio":
                    settings[f.name] = self.declare_parameter(f.name, f.default).value
            known = self.declare_parameter("use_inertia_ratio", False).value
            inertia = self.declare_parameter("inertia_ratio", [1.0, 1.0, 1.0]).value
            settings["inertia_ratio"] = tuple(inertia) if known else None
            self.estimator = DynamicsEstimator(Config(**settings))
            self.frame = None
            self.last_forecast = None
            self.step = self.declare_parameter("prediction_step", 0.1).value
            self.count = self.declare_parameter("prediction_count", 20).value
            self.interval = self.declare_parameter("prediction_interval", 0.1).value
            self.mode = self.declare_parameter("prediction_mode", "identified").value
            if (
                self.mode not in ("identified", "constant", "zero_torque", "CV", "CA")
                or self.step <= 0
                or not 1 <= self.count <= 10000
                or self.interval <= 0
            ):
                raise ValueError("Invalid ROS forecast configuration")
            source = self.declare_parameter(
                "observation_topic", "/measurement_pose"
            ).value
            output = self.declare_parameter(
                "prediction_topic", "/dynamics/prediction"
            ).value
            self.publisher = self.create_publisher(Path, output, 10)
            self.inputs = self.create_publisher(
                String, "/dynamics/estimated_inputs", 10
            )
            self.subscription = self.create_subscription(
                Odometry, source, self.receive, 50
            )
            self.streams = []
            self.estimate_writer = (
                self.observation_writer
            ) = self.prediction_writer = None
            for parameter, header, attribute in [
                (
                    "estimates_csv",
                    [
                        "t",
                        "c",
                        "ux",
                        "uy",
                        "uz",
                        "std_c",
                        "std_ux",
                        "std_uy",
                        "std_uz",
                        "kind",
                    ],
                    "estimate_writer",
                ),
                (
                    "observations_csv",
                    [
                        "t",
                        "measurement_x",
                        "measurement_y",
                        "measurement_z",
                        "measurement_qw",
                        "measurement_qx",
                        "measurement_qy",
                        "measurement_qz",
                    ],
                    "observation_writer",
                ),
                (
                    "predictions_csv",
                    [
                        "origin_stamp",
                        "target_stamp",
                        "pred_x",
                        "pred_y",
                        "pred_z",
                        "pred_qw",
                        "pred_qx",
                        "pred_qy",
                        "pred_qz",
                    ],
                    "prediction_writer",
                ),
            ]:
                name = self.declare_parameter(parameter, "").value
                if name:
                    stream = open(name, "x", newline="")
                    self.streams.append(stream)
                    writer = csv.writer(stream)
                    writer.writerow(header)
                    setattr(self, attribute, writer)
            self.get_logger().info(
                f"Pose-only specific-input estimation: {source} -> {output}"
            )

        def receive(self, message):
            stamp = Time.from_msg(message.header.stamp).nanoseconds / 1e9
            if self.frame != message.header.frame_id:
                self.estimator.reset()
                self.last_forecast = None
                self.frame = message.header.frame_id
            p, q = message.pose.pose.position, message.pose.pose.orientation
            xyz, wxyz = [p.x, p.y, p.z], [q.w, q.x, q.y, q.z]
            if self.observation_writer:
                self.observation_writer.writerow([stamp, *xyz, *wxyz])
            try:
                if not self.estimator.update(stamp, xyz, wxyz):
                    return
                state = self.estimator.estimate()
                payload = {
                    "timestamp": stamp,
                    "frame": self.frame,
                    "specific_thrust_m_s2": state["specific_thrust"],
                    "rotational_input_rad_s2": state["rotational_input"].tolist(),
                    "rotational_input_kind": state["rotational_input_kind"],
                    "input_std": state["input_std"].tolist(),
                    "relation_A": state["relation"].tolist(),
                    "relation_samples": state["relation_samples"],
                }
                msg = String()
                msg.data = json.dumps(payload, allow_nan=False)
                self.inputs.publish(msg)
                if self.estimate_writer:
                    self.estimate_writer.writerow(
                        [
                            stamp,
                            state["specific_thrust"],
                            *state["rotational_input"],
                            *state["input_std"],
                            state["rotational_input_kind"],
                        ]
                    )
                if (
                    self.last_forecast is not None
                    and stamp - self.last_forecast < self.interval - 1e-8
                ):
                    return
                prediction = self.estimator.predict(self.step, self.count, self.mode)
            except ValueError as error:
                self.get_logger().warning(str(error))
                return
            self.last_forecast = stamp
            path = Path()
            path.header = message.header
            for i, (position, quat) in enumerate(
                zip(prediction["position"], prediction["quaternion"])
            ):
                target = stamp + (i + 1) * self.step
                pose = PoseStamped()
                pose.header.frame_id = self.frame
                pose.header.stamp = Time(nanoseconds=round(target * 1e9)).to_msg()
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(
                    float, position
                )
                (
                    pose.pose.orientation.w,
                    pose.pose.orientation.x,
                    pose.pose.orientation.y,
                    pose.pose.orientation.z,
                ) = map(float, quat)
                path.poses.append(pose)
                if self.prediction_writer:
                    self.prediction_writer.writerow([stamp, target, *position, *quat])
            self.publisher.publish(path)
            for stream in self.streams:
                stream.flush()

        def destroy_node(self):
            for stream in self.streams:
                stream.close()
            return super().destroy_node()

    rclpy.init()
    node = None
    try:
        node = DynamicsNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
