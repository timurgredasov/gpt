#!/usr/bin/env python3
"""ROS 2 node: patrol the checkpoints and keep a safe distance from the blocks."""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .navigation import LIDAR_X, Navigator


class RobotController(Node):
    def __init__(self):
        super().__init__('robot_controller')
        self.nav = Navigator()
        self.pose = None           # (x, y, yaw) in the odom frame
        self.points = None         # lidar hits in the base_link frame
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_timer(0.1, self.loop)
        self.get_logger().info('Patrol started: visiting checkpoints, keeping 0.5 m from blocks.')

    def odom_cb(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.position.x, p.position.y, yaw)

    def scan_cb(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(r.size) * msg.angle_increment
        # A return at max range means 'nothing hit', so it is dropped.
        ok = np.isfinite(r) & (r >= msg.range_min) & (r < msg.range_max - 1e-3)
        r, a = r[ok], a[ok]
        self.points = np.column_stack((LIDAR_X + r * np.cos(a), r * np.sin(a)))

    def loop(self):
        if self.pose is None or self.points is None:
            self.publish(0.0, 0.0)
            return
        v, w = self.nav.step(self.pose, self.points)
        for event in self.nav.events:
            self.get_logger().info(event)
        self.nav.events.clear()
        self.publish(v, w)

    def publish(self, v, w):
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = float(w)
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = RobotController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
