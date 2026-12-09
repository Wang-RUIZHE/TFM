#!/usr/bin/env python3

import csv
import math
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TwistStamped
from tf2_ros import Buffer, TransformListener, TransformException


PATH_FILE = (
    Path.home()
    / "Desktop/voronoi_ros2_ready/data/dijkstra_path.csv"
)

MAX_LINEAR = 0.08
MAX_ANGULAR = 0.4
LOOKAHEAD = 0.30
GOAL_TOLERANCE = 0.10
MAX_DEVIATION = 0.15


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def point_segment_distance(p, a, b):
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    length2 = dx * dx + dy * dy

    if length2 < 1e-12:
        return distance(p, a)

    t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2
    t = max(0.0, min(1.0, t))

    nearest = (a[0] + t * dx, a[1] + t * dy)
    return distance(p, nearest)


class DijkstraFollower(Node):

    def __init__(self):
        super().__init__("dijkstra_path_follower")

        with PATH_FILE.open() as f:
            self.path = [
                tuple(map(float, row))
                for row in csv.reader(f)
                if row
            ]

        if len(self.path) < 2:
            raise RuntimeError("Path must contain at least two points")

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.publisher = self.create_publisher(
            TwistStamped,
            "/diff_drive_controller/cmd_vel",
            qos
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.finished = False
        self.started = False
        self.last_index = 0

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info(
            f"Loaded {len(self.path)} MATLAB Dijkstra points"
        )
        self.get_logger().info(
            "Controller initialized. Waiting for TF..."
        )

    def publish_velocity(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.publisher.publish(msg)

    def stop(self):
        self.publish_velocity(0.0, 0.0)

    def get_robot_pose(self):
        transform = self.tf_buffer.lookup_transform(
            "world",
            "base_footprint",
            rclpy.time.Time()
        )

        t = transform.transform.translation
        q = transform.transform.rotation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        return t.x, t.y, yaw

    def control_loop(self):
        if self.finished:
            return

        try:
            x, y, yaw = self.get_robot_pose()
        except TransformException:
            self.stop()
            return

        robot = (x, y)
        goal = self.path[-1]

        if not self.started:
            if distance(robot, self.path[0]) > 0.10:
                self.get_logger().error(
                    "Robot is not at MATLAB start point. Stopping."
                )
                self.stop()
                self.finished = True
                return

            self.started = True
            self.get_logger().info(
                "Robot start verified. Beginning path tracking."
            )

        if distance(robot, goal) < GOAL_TOLERANCE:
            self.stop()
            self.finished = True
            self.get_logger().info("GOAL REACHED!")
            return

        # 找到机器人附近的路径线段。
        search_start = max(0, self.last_index - 5)
        search_end = min(
            len(self.path) - 1,
            self.last_index + 35
        )

        candidates = [
            (
                point_segment_distance(
                    robot,
                    self.path[i],
                    self.path[i + 1]
                ),
                i
            )
            for i in range(search_start, search_end)
        ]

        deviation, nearest_index = min(candidates)
        self.last_index = max(self.last_index, nearest_index)

        if deviation > MAX_DEVIATION:
            self.stop()
            self.finished = True
            self.get_logger().error(
                f"PATH DEVIATION TOO LARGE: {deviation:.3f} m"
            )
            return

        # 选择前视目标点。
        target = goal

        for i in range(self.last_index + 1, len(self.path)):
            if distance(robot, self.path[i]) >= LOOKAHEAD:
                target = self.path[i]
                break

        dx = target[0] - x
        dy = target[1] - y

        target_angle = math.atan2(dy, dx)
        heading_error = normalize_angle(target_angle - yaw)

        # 朝向误差过大时先原地转向。
        if abs(heading_error) > 0.6:
            linear = 0.0
            angular = max(
                -MAX_ANGULAR,
                min(MAX_ANGULAR, 1.5 * heading_error)
            )
        else:
            linear = MAX_LINEAR
            angular = max(
                -MAX_ANGULAR,
                min(MAX_ANGULAR, 1.5 * heading_error)
            )

        # 接近终点时降低线速度。
        if distance(robot, goal) < 0.30:
            linear = min(linear, 0.04)

        self.publish_velocity(linear, angular)

        self.get_logger().info(
            f"Position=({x:.2f},{y:.2f}) "
            f"Target=({target[0]:.2f},{target[1]:.2f}) "
            f"Deviation={deviation:.3f} "
            f"v={linear:.2f} w={angular:.2f}",
            throttle_duration_sec=2.0
        )


def main():
    rclpy.init()
    node = DijkstraFollower()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()