#!/usr/bin/env python3
"""Fly through a building to a goal, without GPS. The lidar tells the drone where it is."""
import math
import signal
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2

from indoor_slam.grid_map import GridMap

MAX_SPEED = 1.0  # m/s
USE_RANGE = 8.0  # ignore anything farther than this, in metres
MIN_VIEW = 0.03  # see view_quality. Rooms have 0.17 or more, a bare corridor 0.01


def view_quality(points):
    """Can the lidar notice movement in every direction? 0 = no, 0.5 = very well.

    Between two long bare walls every scan looks the same, so SLAM cannot tell how
    far the drone has flown. Then all wall pieces point in the same direction.
    """
    pieces = np.roll(points, -8, axis=0) - points
    length = np.hypot(pieces[:, 0], pieces[:, 1])
    good = (length > 0.12) & (length < 2.0)
    if good.sum() < 40:
        return 0.0
    direction = pieces[good] / length[good, None]
    return float(np.linalg.eigvalsh(direction.T @ direction / good.sum())[0])


class FlyIndoor(Node):
    def __init__(self):
        super().__init__('fly_indoor')
        self.goal = self.number('forward', 21.0), self.number('left', -5.0)
        self.altitude = self.number('altitude', 1.5)
        self.stuck_time = self.number('stuck_time', 30.0)  # seconds without moving

        self.state = State()
        self.pose = None
        self.stop = False
        self.may_be_armed = False
        self.pose_time = 0.0
        self.slam_time = 0.0  # when the last position from SLAM arrived
        self.scan_time = 0.0
        self.nearest = math.inf  # nearest wall in the last scan
        self.good_view_time = 0.0  # when the lidar last saw enough to measure movement
        self.map = GridMap()
        self.mapping = False
        signal.signal(signal.SIGINT, self.on_ctrl_c)

        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        self.create_subscription(
            PoseStamped, '/mavros/local_position/pose',
            self.on_pose, qos_profile_sensor_data)
        self.create_subscription(
            PoseStamped, '/mavros/vision_pose/pose', self.on_slam, 10)
        self.create_subscription(PointCloud2, '/flat_scan', self.on_scan, 10)
        self.velocity_pub = self.create_publisher(
            TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.rate_client = self.create_client(StreamRate, '/mavros/set_stream_rate')

    def number(self, name, default):
        """Read a parameter. Accepts 5 as well as 5.0."""
        any_type = ParameterDescriptor(dynamic_typing=True)
        return float(self.declare_parameter(name, default, any_type).value)

    def on_state(self, msg):
        self.state = msg

    def on_pose(self, msg):
        self.pose = msg.pose
        self.pose_time = time.time()

    def on_slam(self, msg):
        self.slam_time = time.time()

    def on_scan(self, msg):
        """Put every lidar point into the map."""
        self.scan_time = time.time()
        points = np.frombuffer(msg.data, np.float32).reshape(-1, 3)[:, :2]
        distance = np.hypot(points[:, 0], points[:, 1])
        self.nearest = float(distance.min()) if len(distance) else math.inf
        if view_quality(points) > MIN_VIEW:
            self.good_view_time = self.scan_time
        if not self.mapping:
            return
        p, q = self.pose.position, self.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        for x, y in points[distance < USE_RANGE].tolist():
            self.map.add_hit(
                p.x + x * math.cos(yaw) - y * math.sin(yaw),
                p.y + x * math.sin(yaw) + y * math.cos(yaw))

    def on_ctrl_c(self, signum, frame):
        self.stop = True

    def spin(self):
        """Receive data for a moment, then check for Ctrl+C."""
        rclpy.spin_once(self, timeout_sec=0.1)
        if self.stop:
            self.stop = False
            raise RuntimeError('Ctrl+C')

    def wait_until(self, condition, timeout, what):
        end = time.time() + timeout
        while not condition():
            if time.time() > end:
                raise RuntimeError(f'Timeout: {what}')
            self.spin()

    def hold(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.spin()
            if self.mapping:
                self.send_velocity(0.0, 0.0)  # in flight: stay here

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f'{client.srv_name} not available. Is MAVROS running?')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() is None:
            raise RuntimeError(f'No answer from {client.srv_name}')
        return future.result()

    def set_mode(self, mode):
        self.call(self.mode_client, SetMode.Request(custom_mode=mode))
        self.wait_until(lambda: self.state.mode == mode, 5, f'mode {mode}')
        self.get_logger().info(f'Mode {mode}')

    def arm(self, timeout=90):
        """Try until ArduPilot accepts. It refuses while it has no position."""
        end = time.time() + timeout
        self.get_logger().info('Waiting for ArduPilot to be ready')
        while True:
            # /mavros/state is up to a second old and an answer can get lost. So count
            # the drone as armed from the request until ArduPilot refuses.
            self.may_be_armed = True
            if self.call(self.arm_client, CommandBool.Request(value=True)).success:
                break
            self.may_be_armed = False
            if time.time() > end:
                raise RuntimeError('Arming refused. Check the ArduPilot messages')
            self.hold(2)
        self.get_logger().info('Armed')

    def takeoff(self):
        self.get_logger().info(f'Taking off to {self.altitude} m')
        request = CommandTOL.Request(altitude=float(self.altitude))
        if not self.call(self.takeoff_client, request).success:
            raise RuntimeError('Takeoff refused')
        self.wait_until(
            lambda: self.pose.position.z > self.altitude - 0.3, 30, 'takeoff')

    def distance_to_goal(self):
        p = self.pose.position
        return math.dist((p.x, p.y), self.goal)

    def send_velocity(self, forward, left):
        """Directions as seen at the start, not from the drone's nose."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.twist.linear.x = forward
        msg.twist.linear.y = left
        climb = self.altitude - self.pose.position.z  # keep the height
        msg.twist.linear.z = max(-0.3, min(0.3, climb))
        self.velocity_pub.publish(msg)

    def check_flight(self):
        """Stop the flight if something is wrong. The caller then lands."""
        now = time.time()
        if now - self.scan_time > 1.0:
            raise RuntimeError('No lidar data for 1 second')
        if now - self.slam_time > 1.0:
            raise RuntimeError('No position from SLAM for 1 second')
        if self.scan_time - self.good_view_time > 0.5:
            raise RuntimeError('The walls look the same everywhere, SLAM would get lost')
        if now - self.pose_time > 2.0:
            raise RuntimeError('No position from ArduPilot for 2 seconds')
        if self.state.mode != 'GUIDED':
            raise RuntimeError(f'Mode changed to {self.state.mode}')

    def go_to_goal(self):
        self.get_logger().info(f'Goal: {self.goal[0]} m forward, {self.goal[1]} m left')
        self.mapping = True
        self.hold(1)  # look around before the first move
        path, no_way_since = None, None
        next_plan = next_send = next_print = 0
        moved_from, moved_time = None, 0.0
        while self.distance_to_goal() > 0.3:
            self.spin()
            self.check_flight()
            now, here = time.time(), (self.pose.position.x, self.pose.position.y)
            if moved_from is None or math.dist(here, moved_from) > 0.5:
                moved_from, moved_time = here, now
            if now - moved_time > self.stuck_time:
                raise RuntimeError(f'Stuck, {self.distance_to_goal():.1f} m from the goal')
            if now > next_plan:
                next_plan = now + 0.5
                path = self.map.find_path(here, self.goal)
                if path is not None:
                    no_way_since = None
                elif no_way_since is None:
                    no_way_since = now
                elif now - no_way_since > 3:
                    raise RuntimeError(
                        f'The map shows no way, {self.distance_to_goal():.1f} m from the goal')
            if now > next_send:
                next_send = now + 0.1
                if path is None:
                    self.send_velocity(0.0, 0.0)
                    continue
                target = self.map.next_point(here, path)
                if math.dist(target, self.goal) < 0.3:
                    target = self.goal
                distance = max(math.dist(here, target), 0.01)
                speed = min(MAX_SPEED, 0.7 * self.distance_to_goal())
                speed = min(speed, max(0.3, self.nearest - 0.4))  # slower near walls
                self.send_velocity(
                    (target[0] - here[0]) / distance * speed,
                    (target[1] - here[1]) / distance * speed)
            if now > next_print:
                next_print = now + 2
                self.get_logger().info(
                    f'Goal {self.distance_to_goal():.1f} m, nearest wall {self.nearest:.1f} m')
        self.get_logger().info('Goal reached')

    def land(self):
        self.mapping = False
        self.set_mode('LAND')
        self.wait_until(lambda: not self.state.armed, 120, 'landing')
        self.may_be_armed = False
        self.get_logger().info('Landed and disarmed')

    def land_after_error(self):
        """Something went wrong: keep asking for LAND until the drone is down."""
        for _ in range(5):
            try:
                self.land()
                return
            except RuntimeError as error:
                self.get_logger().error(f'LAND failed: {error}. Trying again')
        self.get_logger().fatal('Could not land. Take over with MAVProxy: mode LAND')

    def fly(self):
        self.wait_until(lambda: self.state.connected, 30, 'MAVROS connection')
        self.call(self.rate_client, StreamRate.Request(message_rate=10, on_off=True))
        self.wait_until(lambda: self.scan_time > 0, 30, 'lidar data. Is Gazebo running?')
        self.wait_until(lambda: self.slam_time > 0, 30, 'position from Cartographer')
        self.wait_until(lambda: self.pose is not None, 60, 'position from ArduPilot')
        self.set_mode('GUIDED')
        self.arm()
        self.takeoff()
        self.go_to_goal()
        self.hold(2)
        self.land()


def main():
    # Keep ROS2 running after Ctrl+C, so the node can still send the LAND command
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FlyIndoor()
    try:
        node.fly()
    except RuntimeError as error:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl+C must not stop LAND
        node.stop = False
        node.get_logger().error(f'Stopped: {error}')
        if node.may_be_armed or node.state.armed:
            node.land_after_error()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
