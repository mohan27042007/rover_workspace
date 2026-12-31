"""Draw the arena zones in RViz: /arena/zones (MarkerArray, latched, frame "map").

    ros2 run rover_sim arena_markers
    ros2 run rover_sim arena_markers --ros-args -p layout_file:=~/.ros/rover_sim/run/layout.yaml

With layout_file set, the true rocks and craters of that sim run are drawn too
(namespace "truth") so you can check what the rover sees. They are drawing only:
nothing in the autonomy may read them (rules: no pre-programmed obstacle positions).
"""
import os

import rclpy
import yaml
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from rover_sim import arena_spec as A

COLOURS = {'start': (0.3, 0.9, 0.3), 'construction': (0.3, 0.45, 0.95),
           'obstacle': (0.8, 0.8, 0.8), 'excavation': (0.95, 0.4, 0.8),
           'berm_target': (0.9, 0.15, 0.15)}


class ArenaMarkers(Node):
    def __init__(self):
        super().__init__('arena_markers')
        self.frame = self.declare_parameter('frame', 'map').value
        layout_file = os.path.expanduser(self.declare_parameter('layout_file', '').value)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/arena/zones', qos)
        msg = MarkerArray()
        mid = 0
        for name, (x0, y0, x1, y1) in A.ZONES.items():
            r, g, b = COLOURS[name]
            fill = self._marker('zones', mid, Marker.CUBE, (r, g, b, 0.18 if name != 'obstacle' else 0.06))
            fill.pose.position.x, fill.pose.position.y, fill.pose.position.z = (x0 + x1) / 2, (y0 + y1) / 2, -0.005
            fill.scale.x, fill.scale.y, fill.scale.z = x1 - x0, y1 - y0, 0.002
            msg.markers.append(fill)
            mid += 1
            text = self._marker('labels', mid, Marker.TEXT_VIEW_FACING, (1, 1, 1, 0.9))
            text.pose.position.x, text.pose.position.y, text.pose.position.z = (x0 + x1) / 2, (y0 + y1) / 2, 0.3
            text.scale.z = 0.18
            text.text = name.replace('_', ' ')
            msg.markers.append(text)
            mid += 1
        edge = self._marker('edge', mid, Marker.LINE_STRIP, (1, 1, 1, 1))
        edge.scale.x = 0.03
        for x, y in ((0, 0), (A.LENGTH, 0), (A.LENGTH, A.WIDTH), (0, A.WIDTH), (0, 0)):
            edge.points.append(Point(x=float(x), y=float(y), z=0.0))
        msg.markers.append(edge)
        mid += 1
        if layout_file and os.path.exists(layout_file):
            with open(layout_file) as f:
                lay = yaml.safe_load(f)
            for r in lay.get('rocks', []):
                m = self._marker('truth', mid, Marker.SPHERE, (0.5, 0.5, 0.5, 0.8))
                m.pose.position.x, m.pose.position.y = float(r['x']), float(r['y'])
                m.scale.x = m.scale.y = float(r['d'])
                m.scale.z = 2 * float(r['h'])
                msg.markers.append(m)
                mid += 1
            for c in lay.get('craters', []):
                m = self._marker('truth', mid, Marker.CYLINDER, (0.45, 0.25, 0.1, 0.8))
                m.pose.position.x, m.pose.position.y, m.pose.position.z = float(c['x']), float(c['y']), -0.01
                m.scale.x = m.scale.y = float(c['d'])
                m.scale.z = 0.01
                msg.markers.append(m)
                mid += 1
            self.get_logger().info(f'drawing the true obstacles from {layout_file}')
        self.pub.publish(msg)
        self.get_logger().info(f'{len(msg.markers)} arena markers on /arena/zones (frame {self.frame})')

    def _marker(self, ns, mid, kind, rgba):
        m = Marker()
        m.header.frame_id = self.frame
        m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = (float(v) for v in rgba)
        return m


def main():
    rclpy.init()
    node = ArenaMarkers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:      # launch's second Ctrl-C while closing
            pass


if __name__ == '__main__':
    main()
