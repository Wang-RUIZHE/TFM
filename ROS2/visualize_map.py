#!/usr/bin/env python3

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

SDF_PATH = Path.home() / "Desktop/matlab_scenario5_native.sdf"


class MapViewer(Node):
    def __init__(self):
        super().__init__('matlab_scenario5_map_viewer')

        self.publisher = self.create_publisher(
            MarkerArray, '/scenario5_obstacles', 10
        )

        self.markers = self.load_sdf()
        self.timer = self.create_timer(1.0, self.publish_map)

        self.get_logger().info(
            f'Loaded {len(self.markers.markers)} map markers'
        )

    def load_sdf(self):
        tree = ET.parse(SDF_PATH)
        root = tree.getroot()

        result = MarkerArray()
        marker_id = 0

        for model in root.findall('.//world/model'):
            name = model.get('name', '')

            if name == 'floor':
                continue

            pose_text = model.findtext('pose', '0 0 0 0 0 0')
            pose = [float(v) for v in pose_text.split()]

            geometry = model.find('./link/visual/geometry')
            if geometry is None:
                continue

            marker = Marker()
            marker.header.frame_id = 'world'
            marker.ns = 'scenario5_map'
            marker.id = marker_id
            marker.action = Marker.ADD

            marker.pose.position.x = pose[0]
            marker.pose.position.y = pose[1]
            marker.pose.position.z = pose[2]

            yaw = pose[5] if len(pose) > 5 else 0.0
            marker.pose.orientation.z = math.sin(yaw / 2)
            marker.pose.orientation.w = math.cos(yaw / 2)

            box = geometry.find('box')
            cylinder = geometry.find('cylinder')

            if box is not None:
                size = [
                    float(v)
                    for v in box.findtext('size').split()
                ]

                marker.type = Marker.CUBE
                marker.scale.x = size[0]
                marker.scale.y = size[1]
                marker.scale.z = size[2]

            elif cylinder is not None:
                radius = float(cylinder.findtext('radius'))
                length = float(cylinder.findtext('length'))

                marker.type = Marker.CYLINDER
                marker.scale.x = 2 * radius
                marker.scale.y = 2 * radius
                marker.scale.z = length

            else:
                continue

            marker.color.a = 0.65

            if name == 'marker_start':
                marker.color.r = 0.0
                marker.color.g = 1.0
                marker.color.b = 0.0

            elif name == 'marker_goal':
                marker.color.r = 1.0
                marker.color.g = 0.0
                marker.color.b = 0.0

            else:
                marker.color.r = 0.55
                marker.color.g = 0.55
                marker.color.b = 0.55

            result.markers.append(marker)
            marker_id += 1

        return result

    def publish_map(self):
        now = self.get_clock().now().to_msg()

        for marker in self.markers.markers:
            marker.header.stamp = now

        self.publisher.publish(self.markers)


def main():
    rclpy.init()
    node = MapViewer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()