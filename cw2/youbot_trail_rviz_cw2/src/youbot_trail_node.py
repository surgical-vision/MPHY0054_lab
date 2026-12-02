#!/usr/bin/env python3
"""Draw the actual end-effector trail; checkpoint cubes belong to the planner."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
from geometry_msgs.msg import Point
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker


class TrailNode(Node):
    def __init__(self):
        super().__init__('trail_node')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(Marker, '/visualization_marker', qos)
        self.trail_marker = self._make_marker()
        self.create_timer(0.05, self._publish_markers)

    def _make_marker(self):
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.ns = 'cw2_trail'
        marker.id = 1
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.005
        marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0
        return marker

    def _publish_markers(self):
        try:
            transform = self.buffer.lookup_transform('base_link', 'arm_link_ee', rclpy.time.Time())
        except TransformException:
            return
        position = transform.transform.translation
        points = self.trail_marker.points
        if not points or sum((a - b) ** 2 for a, b in zip(
                (position.x, position.y, position.z),
                (points[-1].x, points[-1].y, points[-1].z))) > 1e-10:
            points.append(Point(x=position.x, y=position.y, z=position.z))
            if len(points) > 800:
                points.pop(0)
        if len(points) >= 2:
            self.trail_marker.header.stamp = self.get_clock().now().to_msg()
            self.marker_pub.publish(self.trail_marker)


def main(args=None):
    rclpy.init(args=args)
    node = TrailNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
