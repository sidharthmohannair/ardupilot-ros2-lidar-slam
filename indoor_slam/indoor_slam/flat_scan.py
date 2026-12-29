#!/usr/bin/env python3
"""Make the lidar scan flat: undo the drone's tilt and remove the ground."""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField


class FlatScan(Node):
    def __init__(self):
        super().__init__('flat_scan')
        self.roll = self.pitch = 0.0
        self.height = 0.0
        self.pub = self.create_publisher(PointCloud2, '/flat_scan', 10)
        self.create_subscription(Imu, '/mavros/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(
            PoseStamped, '/mavros/local_position/pose', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/lidar/scan', self.on_scan, qos_profile_sensor_data)

    def on_imu(self, msg):
        q = msg.orientation
        self.roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        self.pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))

    def on_pose(self, msg):
        self.height = msg.pose.position.z

    def on_scan(self, scan):
        distance = np.array(scan.ranges)
        angle = scan.angle_min + np.arange(len(distance)) * scan.angle_increment
        good = (distance >= scan.range_min) & (distance <= scan.range_max)
        x, y = distance[good] * np.cos(angle[good]), distance[good] * np.sin(angle[good])
        # Turn the points by roll, then by pitch. The heading stays as it is
        side, up = y * math.cos(self.roll), y * math.sin(self.roll)
        front = x * math.cos(self.pitch) + up * math.sin(self.pitch)
        up = -x * math.sin(self.pitch) + up * math.cos(self.pitch)
        if self.height > 0.5:
            wall = self.height + up > 0.4  # lower points are the ground
            front, side = front[wall], side[wall]

        out = PointCloud2()
        out.header.stamp = self.get_clock().now().to_msg()  # Gazebo counts its own time
        out.header.frame_id = 'base_link'
        points = np.column_stack((front, side, np.zeros(len(front)))).astype(np.float32)
        out.height, out.width = 1, len(points)
        out.fields = [
            PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, n in enumerate('xyz')]
        out.point_step, out.row_step = 12, 12 * len(points)
        out.is_dense = True
        out.data = points.tobytes()
        self.pub.publish(out)


def main():
    rclpy.init()
    node = FlatScan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
