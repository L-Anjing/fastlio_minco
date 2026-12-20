#!/usr/bin/env python3
"""Draw Nav2's actual footprint above the colored terrain in RViz."""

from geometry_msgs.msg import Point, PolygonStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from visualization_msgs.msg import Marker


def main():
    rclpy.init()
    node = rclpy.create_node('footprint_marker')
    publisher = node.create_publisher(Marker, 'chassis_outline', 1)

    def publish(msg):
        vertices = msg.polygon.points
        if len(vertices) < 3:
            return
        outline = Marker()
        outline.header = msg.header
        outline.type = Marker.LINE_STRIP
        outline.pose.orientation.w = 1.0
        outline.scale.x = 0.045
        outline.color.g = outline.color.b = outline.color.a = 1.0
        outline.lifetime.sec = 1
        outline.points = [Point(x=p.x, y=p.y, z=0.16) for p in vertices + vertices[:1]]
        publisher.publish(outline)

    node.create_subscription(PolygonStamped, 'global_costmap/published_footprint', publish, 1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
