#!/usr/bin/env python3
"""Minimal headless kinematic robot for exercising mesh_controller (no Gazebo).

Integrates a unicycle model from cmd_vel and broadcasts TF map->odom (identity) and odom->base_footprint plus
/odom. The robot height z (which the controller projects onto the mesh) is taken
from the nearest pose of the last path published on /benchmark/current_path; a new
path also teleports the robot to that path's start.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, Path
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Sim(Node):
    def __init__(self):
        super().__init__('kinematic_sim')
        stamped = self.declare_parameter('stamped_cmd_vel', True).value
        self.x = self.y = self.z = self.yaw = 0.0
        self.v = self.w = 0.0
        self.pts = None
        self.tf = TransformBroadcaster(self)
        # identity map -> odom (perfect localization); odom -> base_footprint is integrated below
        self.static_tf = StaticTransformBroadcaster(self)
        st = TransformStamped()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = 'map'
        st.child_frame_id = 'odom'
        st.transform.rotation.w = 1.0
        self.static_tf.sendTransform(st)
        self.odom = self.create_publisher(Odometry, '/odom', 10)
        if stamped:
            self.create_subscription(TwistStamped, '/cmd_vel', lambda m: self.cmd(m.twist), 10)
        else:
            self.create_subscription(Twist, '/cmd_vel', self.cmd, 10)
        self.create_subscription(Path, '/benchmark/current_path', self.on_path, 1)
        self.dt = 0.02
        self.last_cmd = self.get_clock().now()
        self.create_timer(self.dt, self.step)

    def cmd(self, t):
        self.v, self.w = t.linear.x, t.angular.z
        self.last_cmd = self.get_clock().now()

    def on_path(self, p):
        self.pts = np.array([[q.pose.position.x, q.pose.position.y, q.pose.position.z] for q in p.poses])
        s = p.poses[0].pose
        self.x, self.y, self.z = s.position.x, s.position.y, s.position.z
        self.yaw = yaw_of(s.orientation)
        self.v = self.w = 0.0
        self.get_logger().info(f'teleported to path start ({self.x:.2f}, {self.y:.2f}, {self.z:.2f})')

    def step(self):
        if (self.get_clock().now() - self.last_cmd).nanoseconds > 5e8:
            self.v = self.w = 0.0
        self.yaw += self.w * self.dt
        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt
        if self.pts is not None:
            k = np.argmin(np.sum((self.pts[:, :2] - (self.x, self.y)) ** 2, axis=1))
            self.z = float(self.pts[k, 2])
        now = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = self.x, self.y, self.z
        t.transform.rotation.z = math.sin(self.yaw / 2)
        t.transform.rotation.w = math.cos(self.yaw / 2)
        self.tf.sendTransform(t)
        o = Odometry()
        o.header.stamp = now
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = self.x, self.y, self.z
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x = self.v
        o.twist.twist.angular.z = self.w
        self.odom.publish(o)


def main():
    rclpy.init()
    try:
        rclpy.spin(Sim())
    except (KeyboardInterrupt, Exception):
        pass


if __name__ == '__main__':
    main()
