#!/usr/bin/env python3
"""Publish MATLAB Voronoi graph and Dijkstra path as RViz markers and nav_msgs/Path."""
import csv
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as NavPath
from visualization_msgs.msg import Marker, MarkerArray

ROOT = Path(__file__).resolve().parent

def read_rows(name, width):
    with (ROOT / 'data' / name).open(newline='') as stream:
        rows = [[float(v) for v in row] for row in csv.reader(stream) if row]
    if any(len(row) != width for row in rows):
        raise ValueError(f'{name}: expected {width} columns')
    return rows

def point(x, y):
    p = Point()
    p.x, p.y, p.z = float(x), float(y), 0.06
    return p

class Viewer(Node):
    def __init__(self):
        super().__init__('matlab_voronoi_viewer')
        self.declare_parameter('frame_id', 'world')
        self.frame = self.get_parameter('frame_id').value
        self.edges = read_rows('voronoi_edges.csv', 4)
        self.route = read_rows('dijkstra_path.csv', 2)
        self.markers_pub = self.create_publisher(MarkerArray, '/voronoi_skeleton', 10)
        self.path_pub = self.create_publisher(NavPath, '/planned_path', 10)
        self.timer = self.create_timer(1.0, self.publish_data)
        self.get_logger().info(f'Loaded {len(self.edges)} edges, {len(self.route)} path points; fixed frame: {self.frame}')

    def publish_data(self):
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        skeleton = Marker()
        skeleton.header.frame_id = self.frame
        skeleton.header.stamp = stamp
        skeleton.ns = 'matlab_voronoi'
        skeleton.id = 0
        skeleton.type = Marker.LINE_LIST
        skeleton.action = Marker.ADD
        skeleton.pose.orientation.w = 1.0
        skeleton.scale.x = 0.025
        skeleton.color.r, skeleton.color.g, skeleton.color.b, skeleton.color.a = 0.05, 0.45, 1.0, 1.0
        for x1, y1, x2, y2 in self.edges:
            skeleton.points.extend((point(x1, y1), point(x2, y2)))
        markers.markers.append(skeleton)
        route_marker = Marker()
        route_marker.header.frame_id = self.frame
        route_marker.header.stamp = stamp
        route_marker.ns = 'dijkstra'
        route_marker.id = 1
        route_marker.type = Marker.LINE_STRIP
        route_marker.action = Marker.ADD
        route_marker.pose.orientation.w = 1.0
        route_marker.scale.x = 0.07
        route_marker.color.r, route_marker.color.g, route_marker.color.b, route_marker.color.a = 1.0, 0.1, 0.1, 1.0
        route_marker.points = [point(x, y) for x, y in self.route]
        markers.markers.append(route_marker)
        self.markers_pub.publish(markers)
        path = NavPath()
        path.header.frame_id = self.frame
        path.header.stamp = stamp
        for x, y in self.route:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)

def main():
    rclpy.init()
    node = Viewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
