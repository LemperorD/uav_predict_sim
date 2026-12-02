"""Optional ROS2 bridge: noisy pose only -> future position Path, no control input."""
import csv
from .data import POSE_COLUMNS

from .runtime import StreamingPredictor


def main():
    import rclpy
    import torch
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry, Path
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.time import Time

    class HybridNode(Node):
        def __init__(self):
            super().__init__('hybrid_pose_predictor')
            torch.set_num_threads(self.declare_parameter('threads',1).value)
            self.predictor = StreamingPredictor.from_checkpoint(self.declare_parameter('checkpoint','').value)
            self.frame = None
            self.first_stamp = None
            output = self.declare_parameter('prediction_topic','/hybrid/prediction').value
            source = self.declare_parameter('observation_topic','/measurement_pose').value
            self.publisher = self.create_publisher(Path,output,10)
            self.subscription = self.create_subscription(Odometry,source,self.receive,50)
            self.stream = None
            self.observations = None
            observed_file = self.declare_parameter('observations_csv','').value
            if observed_file:
                self.observations = open(observed_file,'x',newline='')
                self.observer = csv.writer(self.observations)
                self.observer.writerow(['t']+POSE_COLUMNS)
            filename = self.declare_parameter('predictions_csv','').value
            if filename:
                self.stream = open(filename,'x',newline='')
                self.writer = csv.writer(self.stream)
                self.writer.writerow(['origin_stamp','target_stamp','origin_t','target_t','pred_x','pred_y','pred_z'])
            self.get_logger().info(f'Pose-only hybrid prediction: {source} -> {output}')

        def receive(self,message):
            stamp = Time.from_msg(message.header.stamp).nanoseconds/1e9
            if self.first_stamp is None: self.first_stamp = stamp
            if message.header.frame_id != self.frame:
                self.predictor.reset(); self.frame = message.header.frame_id
            p, q = message.pose.pose.position, message.pose.pose.orientation
            if self.observations:
                self.observer.writerow([stamp,p.x,p.y,p.z,q.w,q.x,q.y,q.z])
                self.observations.flush()
            try:
                sampled = self.predictor.update(stamp,[p.x,p.y,p.z],[q.w,q.x,q.y,q.z])
            except ValueError as error:
                self.get_logger().warning(str(error)); self.predictor.reset(); return
            if not sampled or not self.predictor.ready:
                return
            path = Path(); path.header = message.header
            for i,position in enumerate(self.predictor.predict()):
                target = stamp+(i+1)*self.predictor.model.config.dt
                pose = PoseStamped(); pose.header.frame_id = self.frame
                pose.header.stamp = Time(nanoseconds=round(target*1e9)).to_msg()
                pose.pose.position.x,pose.pose.position.y,pose.pose.position.z = map(float,position)
                # Prediction is XYZ; this quaternion is a placeholder, not predicted attitude.
                pose.pose.orientation.w = 1.
                path.poses.append(pose)
                if self.stream:
                    self.writer.writerow([stamp,target,stamp-self.first_stamp,target-self.first_stamp,*map(float,position)])
            self.publisher.publish(path)
            if self.stream: self.stream.flush()

        def destroy_node(self):
            if self.stream: self.stream.close()
            if self.observations: self.observations.close()
            return super().destroy_node()

    rclpy.init(); node = None
    try:
        node = HybridNode(); rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
