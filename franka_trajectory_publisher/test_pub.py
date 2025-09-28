#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import PoseArray, Pose, PoseStamped
from transforms3d.euler import euler2quat

class TestTrajNode(Node):
    def __init__(self):
        super().__init__('test_traj')
        self.get_logger().info("STARTING TEST TRAJ NODE")

        self.pub = self.create_publisher(PoseArray, 'test_vel_controller/trajectories', 10)
        self.sub = self.create_subscription(
            PoseStamped,
            'test_vel_controller/current_pose',
            self.get_pose_callback,
            1
        )
        self.robot_init_pose = None
        self.robot_init_pose_time = 0
        self.traj = PoseArray()
        self.traj.header.frame_id = "world"

    def get_pose_callback(self, pose_stamped):
        time = pose_stamped.header.stamp.sec + pose_stamped.header.stamp.nanosec * 1e-9
        if time - self.robot_init_pose_time > 0.3:
            pose = pose_stamped.pose
            self.get_logger().info(
                f"Received pose: position=({pose.position.x}, {pose.position.y}, {pose.position.z}), "
                f"orientation=({pose.orientation.x}, {pose.orientation.y}, {pose.orientation.z}, {pose.orientation.w})"
            )
            self.robot_init_pose = pose
            self.robot_init_pose_time = time

    def generate_and_publish_trajectory(self):
        if self.robot_init_pose is None:
            return

        radius = 0.1
        num_points = 20
        points = []
        center_x = self.robot_init_pose.position.x + radius
        center_y = self.robot_init_pose.position.y
        center_z = self.robot_init_pose.position.z + 0.1

        for i in range(num_points):
            angle = 2 * np.pi * i / num_points
            x = center_x - radius * np.cos(angle)
            y = center_y + radius * np.sin(angle)
            z = center_z + radius * np.sin(angle)
            points.append((x, y, z))

        self.get_logger().info(f"TRAJECTORY")
        for point in points:
            pose = Pose()
            pose.position.x = point[0]
            pose.position.y = point[1]
            pose.position.z = point[2]

            quat = euler2quat(0, 0, 0)
            pose.orientation.x = quat[0]
            pose.orientation.y = quat[1]
            pose.orientation.z = quat[2]
            pose.orientation.w = quat[3]
            self.get_logger().info(f"Point: position=({pose.position.x}, {pose.position.y}, {pose.position.z})")

            self.traj.poses.append(pose)

        self.traj.header.stamp = self.get_clock().now().to_msg()

        self.pub.publish(self.traj)
        self.get_logger().info(f"Published trajectory with {len(self.traj.poses)} points")

        # Reset for next trajectory
        self.robot_init_pose = None
        self.traj.poses = []


def main(args=None):
    rclpy.init(args=args)
    node = TestTrajNode()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=1.0)
            node.generate_and_publish_trajectory()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()