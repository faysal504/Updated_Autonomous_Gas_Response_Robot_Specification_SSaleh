#!/usr/bin/env python3
"""Odometry from Hector SLAM, for a robot without wheel encoders and without an IMU.

Nav2 needs the TF chain map -> odom -> base_footprint and an odometry topic with the robot's
velocity. On the TS100 nothing measures wheel motion, so both come from Hector's scan matching:

  - reads  /slam_out_pose (geometry_msgs/PoseStamped, frame "map"), one per scan (~10 Hz)
  - sends  TF odom -> base_footprint = that pose (map -> odom is a fixed identity transform,
           published by 3_slam_hector.launch.py odom:=hector)
  - sends  /odom (nav_msgs/Odometry): the same pose and the velocity in the robot frame,
           from the difference of the last two poses, lightly smoothed

The TF is re-sent at `publish_rate` Hz with the current time, moved forward by the last
velocity (at most `max_extrapolation` s), so that Nav2's TF look-ups between two scans do not
fail. Parameters: publish_rate (30.0), max_extrapolation (0.2), velocity_smoothing (0.5,
weight of the newest velocity), odom_frame (odom), base_frame (base_footprint).
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import TransformBroadcaster


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class HectorOdometry(Node):
    def __init__(self):
        super().__init__('hector_odometry')
        self.rate = self.declare_parameter('publish_rate', 30.0).value
        self.max_extra = self.declare_parameter('max_extrapolation', 0.2).value
        self.alpha = self.declare_parameter('velocity_smoothing', 0.5).value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value

        self.tf = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(PoseStamped, 'slam_out_pose', self.on_pose, 10)
        self.create_timer(1.0 / self.rate, self.on_timer)

        self.last = None            # (t, x, y, yaw) of the newest Hector pose
        self.vx = self.vy = self.wz = 0.0   # velocity in the robot frame

    def on_pose(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        p = msg.pose.position
        yaw = yaw_of(msg.pose.orientation)
        if self.last is not None:
            dt = t - self.last[0]
            if dt <= 0.0:
                return
            dx, dy = p.x - self.last[1], p.y - self.last[2]
            c, s = math.cos(self.last[3]), math.sin(self.last[3])
            vx, vy = (c * dx + s * dy) / dt, (-s * dx + c * dy) / dt
            wz = wrap(yaw - self.last[3]) / dt
            a = self.alpha
            self.vx = a * vx + (1 - a) * self.vx
            self.vy = a * vy + (1 - a) * self.vy
            self.wz = a * wz + (1 - a) * self.wz
        self.last = (t, p.x, p.y, yaw)

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose = msg.pose
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = self.vy
        odom.twist.twist.angular.z = self.wz
        self.odom_pub.publish(odom)

    def on_timer(self):
        if self.last is None:
            return
        now = self.get_clock().now()
        t0, x, y, yaw = self.last
        dt = min(max(now.nanoseconds * 1e-9 - t0, 0.0), self.max_extra)
        # move the last pose forward with the last velocity (robot frame -> map frame)
        x += (math.cos(yaw) * self.vx - math.sin(yaw) * self.vy) * dt
        y += (math.sin(yaw) * self.vx + math.cos(yaw) * self.vy) * dt
        yaw += self.wz * dt

        tf = TransformStamped()
        tf.header.stamp = now.to_msg()
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.rotation.z = math.sin(yaw / 2)
        tf.transform.rotation.w = math.cos(yaw / 2)
        self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = HectorOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
