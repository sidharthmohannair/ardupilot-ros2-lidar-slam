#!/usr/bin/env python3
"""Send the position from Cartographer to ArduPilot, in place of GPS.

If the two disagree, SLAM is probably lost. Then this program stops sending it, and
fly_indoor lands the drone.
"""
import math

import rclpy
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

MAX_DIFFERENCE = 0.4  # metres. Good flights stay below 0.2


class SlamToArduPilot(Node):
    def __init__(self):
        super().__init__('slam_to_ardupilot')
        self.last_stamp = 0.0
        self.lost = False
        self.ardupilot = None  # where ArduPilot thinks the drone is
        self.connected = self.armed = False
        self.pub = self.create_publisher(PoseStamped, '/mavros/vision_pose/pose', 10)
        self.origin_pub = self.create_publisher(
            GeoPointStamped, '/mavros/global_position/set_gp_origin', 10)
        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        self.create_subscription(PoseStamped, '/tracked_pose', self.on_pose, 10)
        self.create_subscription(
            PoseStamped, '/mavros/local_position/pose',
            self.on_ardupilot, qos_profile_sensor_data)
        self.create_timer(2.0, self.send_origin)

    def on_state(self, msg):
        self.connected = msg.connected
        self.armed = msg.armed

    def send_origin(self):
        """ArduPilot needs a place on Earth to start from. Any place works indoors."""
        if self.connected and not self.armed:
            msg = GeoPointStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.position.latitude = 10.0
            msg.position.longitude = 76.0
            self.origin_pub.publish(msg)

    def on_ardupilot(self, msg):
        self.ardupilot = msg.pose.position

    def on_pose(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= self.last_stamp:
            return  # Cartographer repeats a position until it has a new one
        self.last_stamp = stamp
        if self.armed and self.ardupilot is not None and not self.lost:
            # ArduPilot also feels every movement with its motion sensors
            difference = math.dist(
                (msg.pose.position.x, msg.pose.position.y),
                (self.ardupilot.x, self.ardupilot.y))
            if difference > MAX_DIFFERENCE:
                self.lost = True
                self.get_logger().error(
                    f'SLAM and ArduPilot disagree by {difference:.1f} m. SLAM is lost')
        if not self.lost:
            self.pub.publish(msg)


def main():
    rclpy.init()
    node = SlamToArduPilot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
