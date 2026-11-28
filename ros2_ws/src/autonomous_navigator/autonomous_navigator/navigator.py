#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

# square route, metres in the odom frame
WAYPOINTS = [(2.0, 0.0), (2.0, 2.0), (0.0, 2.0), (0.0, 0.0)]

GOAL_TOL = 0.3          # m
OBSTACLE_DIST = 0.5     # m
HEADING_TOL = 0.2       # rad, ~11 deg
FRONT_BEAMS = 30        # beams each side of 0 deg -> ~60 deg cone on the burger


class AutonomousNavigator(Node):
    def __init__(self):
        super().__init__('autonomous_navigator')

        # Jazzy turtlebot3 expects TwistStamped on cmd_vel
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'waypoint_markers', 10)
        self.create_subscription(LaserScan, 'scan', self.scan_callback, 10)
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.min_front = float('inf')
        self.obstacle = False

        self.waypoints = WAYPOINTS
        self.idx = 0

        self.create_timer(0.1, self.navigate)  # 10 Hz
        self.get_logger().info(f'navigator up, {len(self.waypoints)} waypoints')

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        # yaw from quaternion
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                              1 - 2 * (q.y * q.y + q.z * q.z))

    def scan_callback(self, msg):
        front = msg.ranges[:FRONT_BEAMS] + msg.ranges[-FRONT_BEAMS:]
        # sim gives 0 / inf for no return
        valid = [r for r in front if 0.0 < r < 10.0]
        self.min_front = min(valid) if valid else float('inf')
        self.obstacle = self.min_front < OBSTACLE_DIST

    def heading_error(self, gx, gy):
        err = math.atan2(gy - self.y, gx - self.x) - self.yaw
        return math.atan2(math.sin(err), math.cos(err))  # wrap to [-pi, pi]

    def publish_markers(self):
        markers = MarkerArray()
        for i, (x, y) in enumerate(self.waypoints):
            m = Marker()
            m.header.frame_id = 'odom'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'waypoints'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = x
            m.pose.position.y = y
            m.pose.position.z = 0.2
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.3
            # red = done, yellow = current, green = todo
            if i < self.idx:
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.0, 0.0, 0.5
            elif i == self.idx:
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 1.0, 0.0, 1.0
            else:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 0.0, 0.8
            markers.markers.append(m)
        self.marker_pub.publish(markers)

    def navigate(self):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        self.publish_markers()

        if self.idx >= len(self.waypoints):
            self.get_logger().info('all waypoints done', throttle_duration_sec=2.0)
            self.cmd_pub.publish(cmd)  # zero velocity
            return

        gx, gy = self.waypoints[self.idx]
        dist = math.hypot(gx - self.x, gy - self.y)
        err = self.heading_error(gx, gy)

        if dist < GOAL_TOL:
            self.get_logger().info(f'reached waypoint {self.idx + 1}/{len(self.waypoints)}')
            self.idx += 1
            return

        if self.obstacle:
            # back off and turn right. crude, can oscillate near walls
            self.get_logger().info(f'obstacle at {self.min_front:.2f} m',
                                   throttle_duration_sec=1.0)
            cmd.twist.linear.x = -0.1
            cmd.twist.angular.z = -0.8
        else:
            if abs(err) > HEADING_TOL:
                # turn in place-ish, P on heading
                cmd.twist.linear.x = 0.1
                cmd.twist.angular.z = 2.0 * err
            else:
                cmd.twist.linear.x = 0.3
                cmd.twist.angular.z = 0.5 * err
            self.get_logger().info(
                f'wp {self.idx + 1}: dist {dist:.2f} m, err {math.degrees(err):.1f} deg',
                throttle_duration_sec=1.0)

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = AutonomousNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
