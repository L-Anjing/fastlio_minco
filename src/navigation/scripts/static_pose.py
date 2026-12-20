#!/usr/bin/env python3
"""Broadcast the map pose chosen in RViz, only in the offline Nav2 launch."""

import math

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class StaticPose(Node):
    def __init__(self):
        super().__init__('static_pose')
        self.broadcaster = TransformBroadcaster(self)
        self.tf = TransformStamped()
        self.tf.header.frame_id = 'map'
        self.tf.child_frame_id = 'base_link'
        self.tf.transform.translation.x = self.declare_parameter('start_x', 9.0).value
        self.tf.transform.translation.y = self.declare_parameter('start_y', -2.125).value
        self.tf.transform.rotation.z = 1.0  # Facing uphill on the field map.
        self.tf.transform.rotation.w = 0.0
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.set_pose, 10)
        self.create_timer(0.05, self.broadcast)

    def set_pose(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        norm = math.hypot(q.z, q.w)
        if (msg.header.frame_id != 'map' or norm < 1e-6 or
                not all(map(math.isfinite, (p.x, p.y, norm)))):
            self.get_logger().warning('Expected a valid 2D initial pose in map')
            return
        self.tf.transform.translation.x = p.x
        self.tf.transform.translation.y = p.y
        self.tf.transform.rotation.z = q.z / norm
        self.tf.transform.rotation.w = q.w / norm
        self.broadcast()

    def broadcast(self):
        self.tf.header.stamp = self.get_clock().now().to_msg()
        self.broadcaster.sendTransform(self.tf)


def main():
    rclpy.init()
    node = StaticPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
