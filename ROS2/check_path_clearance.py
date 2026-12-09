import csv
import math
import xml.etree.ElementTree as ET
from pathlib import Path

BASE = Path.home() / "Desktop"
PATH_FILE = BASE / "voronoi_ros2_ready/data/dijkstra_path.csv"
WORLD_FILE = BASE / "matlab_scenario5_native.sdf"

ROBOT_RADIUS = 0.17
SAFETY_MARGIN = 0.05
REQUIRED_CLEARANCE = ROBOT_RADIUS + SAFETY_MARGIN


def read_pose(element):
    if element is None or not element.text:
        return (0.0, 0.0, 0.0)

    values = list(map(float, element.text.split()))
    x, y = values[:2]
    yaw = values[5] if len(values) >= 6 else 0.0
    return x, y, yaw


def transform_point(x, y, pose):
    px, py, yaw = pose
    c = math.cos(yaw)
    s = math.sin(yaw)
    return px + c*x - s*y, py + s*x + c*y


def distance_to_box(point, center, size, yaw):
    px, py = point
    cx, cy = center

    dx = px - cx
    dy = py - cy

    c = math.cos(yaw)
    s = math.sin(yaw)

    local_x = c*dx + s*dy
    local_y = -s*dx + c*dy

    hx = size[0] / 2
    hy = size[1] / 2

    outside_x = max(abs(local_x) - hx, 0.0)
    outside_y = max(abs(local_y) - hy, 0.0)

    return math.hypot(outside_x, outside_y)


def distance_to_circle(point, center, radius):
    return max(
        0.0,
        math.hypot(point[0]-center[0], point[1]-center[1]) - radius
    )


def distance_to_segment(point, a, b):
    px, py = point
    ax, ay = a
    bx, by = b

    dx = bx - ax
    dy = by - ay
    length2 = dx*dx + dy*dy

    if length2 == 0:
        return math.hypot(px-ax, py-ay)

    t = max(0.0, min(1.0,
        ((px-ax)*dx + (py-ay)*dy) / length2
    ))

    qx = ax + t*dx
    qy = ay + t*dy

    return math.hypot(px-qx, py-qy)


def box_corners(center, size, yaw):
    hx = size[0] / 2
    hy = size[1] / 2

    corners = [
        (-hx, -hy),
        ( hx, -hy),
        ( hx,  hy),
        (-hx,  hy),
    ]

    return [
        transform_point(x, y, (center[0], center[1], yaw))
        for x, y in corners
    ]


def orientation(a, b, c):
    return ((b[0]-a[0])*(c[1]-a[1])
            - (b[1]-a[1])*(c[0]-a[0]))


def on_segment(a, b, p):
    eps = 1e-10
    return (
        min(a[0], b[0])-eps <= p[0] <= max(a[0], b[0])+eps
        and min(a[1], b[1])-eps <= p[1] <= max(a[1], b[1])+eps
    )


def segments_intersect(a, b, c, d):
    eps = 1e-10
    o1 = orientation(a, b, c)
    o2 = orientation(a, b, d)
    o3 = orientation(c, d, a)
    o4 = orientation(c, d, b)

    if ((o1 > eps and o2 < -eps) or
        (o1 < -eps and o2 > eps)) and (
        (o3 > eps and o4 < -eps) or
        (o3 < -eps and o4 > eps)
    ):
        return True

    return (
        (abs(o1) <= eps and on_segment(a, b, c))
        or (abs(o2) <= eps and on_segment(a, b, d))
        or (abs(o3) <= eps and on_segment(c, d, a))
        or (abs(o4) <= eps and on_segment(c, d, b))
    )


def segment_distance(a, b, c, d):
    if segments_intersect(a, b, c, d):
        return 0.0

    return min(
        distance_to_segment(a, c, d),
        distance_to_segment(b, c, d),
        distance_to_segment(c, a, b),
        distance_to_segment(d, a, b),
    )


def segment_box_distance(a, b, center, size, yaw):
    if distance_to_box(a, center, size, yaw) == 0:
        return 0.0
    if distance_to_box(b, center, size, yaw) == 0:
        return 0.0

    corners = box_corners(center, size, yaw)

    return min(
        segment_distance(a, b, corners[i], corners[(i+1) % 4])
        for i in range(4)
    )


def segment_circle_distance(a, b, center, radius):
    return max(0.0, distance_to_segment(center, a, b) - radius)


with PATH_FILE.open() as f:
    points = [
        tuple(map(float, row))
        for row in csv.reader(f)
        if row
    ]

root = ET.parse(WORLD_FILE).getroot()
obstacles = []

for model in root.findall(".//world/model"):
    name = model.get("name")

    if name == "floor":
        continue

    model_pose = read_pose(model.find("pose"))

    for link in model.findall("link"):
        link_pose = read_pose(link.find("pose"))

        for collision in link.findall("collision"):
            collision_pose = read_pose(collision.find("pose"))

            # 当前场景使用平面放置的静态障碍物。
            # 合成 model、link、collision 的二维位姿。
            lx, ly = transform_point(
                link_pose[0], link_pose[1], model_pose
            )
            link_world = (
                lx, ly, model_pose[2] + link_pose[2]
            )

            cx, cy = transform_point(
                collision_pose[0],
                collision_pose[1],
                link_world
            )
            yaw = link_world[2] + collision_pose[2]

            geometry = collision.find("geometry")
            if geometry is None:
                continue

            box = geometry.find("box")
            cylinder = geometry.find("cylinder")

            if box is not None:
                size = list(map(float, box.findtext("size").split()))
                obstacles.append(
                    (name, "box", (cx, cy), size, yaw)
                )

            elif cylinder is not None:
                radius = float(cylinder.findtext("radius"))
                obstacles.append(
                    (name, "circle", (cx, cy), radius, yaw)
                )

print("========== PATH CLEARANCE CHECK ==========")
print("Path points:", len(points))
print("Path segments:", len(points)-1)
print("Obstacles:", len(obstacles))
print("Required clearance:", REQUIRED_CLEARANCE, "m")
print()

global_min = float("inf")
global_name = None
global_segment = None
unsafe_segments = []

for i in range(len(points)-1):
    a = points[i]
    b = points[i+1]

    segment_min = float("inf")
    nearest_name = None

    for name, kind, center, size, yaw in obstacles:
        if kind == "box":
            distance = segment_box_distance(
                a, b, center, size[:2], yaw
            )
        else:
            distance = segment_circle_distance(
                a, b, center, size
            )

        if distance < segment_min:
            segment_min = distance
            nearest_name = name

    if segment_min < global_min:
        global_min = segment_min
        global_name = nearest_name
        global_segment = i

    if segment_min < REQUIRED_CLEARANCE:
        unsafe_segments.append(
            (i, nearest_name, segment_min)
        )

print("Minimum clearance:", round(global_min, 6), "m")
print("Nearest obstacle:", global_name)
print("Critical segment:", global_segment)
print("Unsafe segments:", len(unsafe_segments))
print()

if unsafe_segments:
    print("RESULT: PATH DOES NOT MEET SAFETY THRESHOLD")
    print()
    print("First 15 unsafe segments:")

    for i, name, distance in unsafe_segments[:15]:
        print(
            f"Segment {i}: "
            f"obstacle={name}, "
            f"clearance={distance:.4f} m"
        )
else:
    print("RESULT: PATH PASSES 2D CLEARANCE CHECK")

print("==========================================")