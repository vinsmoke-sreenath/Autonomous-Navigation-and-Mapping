#!/usr/bin/env python3
"""Detect frontiers on /map with Wavefront Frontier Detector and show them in RViz."""
from collections import deque
from statistics import median

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


# ---------------------------------------------------------------------------
# Part 1: the algorithm (plain Python, no ROS)
# ---------------------------------------------------------------------------

FOUR = [(1, 0), (-1, 0), (0, 1), (0, -1)]
EIGHT = FOUR + [(1, 1), (1, -1), (-1, 1), (-1, -1)]


def is_free(data, w, h, x, y):
    return 0 <= x < w and 0 <= y < h and 0 <= data[y * w + x] < 50


def is_unknown(data, w, h, x, y):
    return 0 <= x < w and 0 <= y < h and data[y * w + x] == -1


def is_frontier(data, w, h, x, y):
    """A frontier cell is a free cell that touches at least one unknown cell."""
    return is_free(data, w, h, x, y) and any(
        is_unknown(data, w, h, x + dx, y + dy) for dx, dy in FOUR)


def nearest_free(data, w, h, start):
    """If the robot's own cell isn't free yet, find the closest one that is."""
    queue = deque([start])
    seen = {start}
    while queue:
        x, y = queue.popleft()
        if is_free(data, w, h, x, y):
            return (x, y)
        for dx, dy in FOUR:
            n = (x + dx, y + dy)
            if 0 <= n[0] < w and 0 <= n[1] < h and n not in seen:
                seen.add(n)
                queue.append(n)
    return None


def grow_frontier(data, w, h, seed, claimed):
    """Inner BFS: collect every frontier cell connected to the seed."""
    frontier = []
    queue = deque([seed])
    claimed.add(seed)
    while queue:
        x, y = queue.popleft()
        frontier.append((x, y))
        for dx, dy in EIGHT:
            n = (x + dx, y + dy)
            if n not in claimed and is_frontier(data, w, h, *n):
                claimed.add(n)
                queue.append(n)
    return frontier


def find_frontiers(data, w, h, robot_cell, min_size):
    """Outer BFS: spread from the robot through free space only."""
    start = nearest_free(data, w, h, robot_cell)
    if start is None:
        return []

    frontiers = []
    claimed = set()      # cells already given to a frontier
    visited = {start}    # cells already queued by the outer BFS
    queue = deque([start])

    while queue:
        x, y = queue.popleft()

        if (x, y) not in claimed and is_frontier(data, w, h, x, y):
            frontier = grow_frontier(data, w, h, (x, y), claimed)
            if len(frontier) >= min_size:
                frontiers.append(frontier)

        for dx, dy in FOUR:
            n = (x + dx, y + dy)
            if n not in visited and is_free(data, w, h, *n):
                visited.add(n)
                queue.append(n)

    return frontiers


def make_wall_offsets(radius_cells):
    """All (dx, dy) steps that stay within the given radius."""
    r = radius_cells
    return [(dx, dy) for dy in range(-r, r + 1) for dx in range(-r, r + 1)
            if dx * dx + dy * dy <= r * r]


def near_wall(data, w, h, x, y, offsets):
    """True if any occupied cell is within the radius of (x, y)."""
    for dx, dy in offsets:
        nx, ny = x + dx, y + dy
        if 0 <= nx < w and 0 <= ny < h and data[ny * w + nx] >= 50:
            return True
    return False

def median_cell(frontier):
    """The frontier cell closest to the median x and median y."""
    mx = median(c[0] for c in frontier)
    my = median(c[1] for c in frontier)
    return min(frontier, key=lambda c: (c[0] - mx) ** 2 + (c[1] - my) ** 2)


# ---------------------------------------------------------------------------
# Part 2: the ROS 2 node
# ---------------------------------------------------------------------------

COLORS = [(0.1, 0.8, 0.1), (0.1, 0.5, 1.0), (1.0, 0.6, 0.0),
          (0.8, 0.2, 1.0), (0.0, 0.9, 0.9), (1.0, 1.0, 0.0)]


class FrontierDetector(Node):

    def __init__(self):
        super().__init__('frontier_detector')
        self.min_size = self.declare_parameter('min_frontier_size', 10).value
        self.wall_clearance = self.declare_parameter('wall_clearance', 0.30).value  # metres
        self.wall_offsets = None
        self.map = None

        map_qos = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.marker_pub = self.create_publisher(MarkerArray, '/frontiers', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_timer(1.0, self.detect)
        self.get_logger().info('Frontier detector started, waiting for /map')

    def map_callback(self, msg):
        self.map = msg

    def detect(self):
        if self.map is None:
            return

        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException as e:
            self.get_logger().warn(f'Waiting for robot pose: {e}',
                                   throttle_duration_sec=5.0)
            return

        info = self.map.info
        res = info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y

        # metres -> grid cell
        robot_cell = (int((tf.transform.translation.x - ox) / res),
                      int((tf.transform.translation.y - oy) / res))
        robot_cell = (min(max(robot_cell[0], 0), info.width - 1),
                      min(max(robot_cell[1], 0), info.height - 1))

        frontiers = find_frontiers(self.map.data, info.width, info.height,
                                   robot_cell, self.min_size)

                # Drop frontier cells hugging a wall: the robot cannot stand there
        if self.wall_offsets is None:
            self.wall_offsets = make_wall_offsets(round(self.wall_clearance / res))
        frontiers = [[c for c in f if not near_wall(self.map.data, info.width, info.height, c[0], c[1], self.wall_offsets)]
                    for f in frontiers]
        frontiers = [f for f in frontiers if len(f) >= self.min_size]

        self.get_logger().info(f'{len(frontiers)} frontiers found', throttle_duration_sec=2.0)
        self.publish_markers(frontiers, res, ox, oy)

    def publish_markers(self, frontiers, res, ox, oy):
        def to_point(cell, z):
            # grid cell -> metres (centre of the cell)
            return Point(x=ox + (cell[0] + 0.5) * res,
                         y=oy + (cell[1] + 0.5) * res, z=z)

        array = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        array.markers.append(clear)

        for i, frontier in enumerate(frontiers):
            r, g, b = COLORS[i % len(COLORS)]

            cells = Marker()
            cells.header.frame_id = 'map'
            cells.ns = 'frontier_cells'
            cells.id = i
            cells.type = Marker.CUBE_LIST
            cells.pose.orientation.w = 1.0
            cells.scale.x = cells.scale.y = res
            cells.scale.z = 0.02
            cells.color.r, cells.color.g, cells.color.b, cells.color.a = r, g, b, 1.0
            cells.points = [to_point(c, 0.02) for c in frontier]
            array.markers.append(cells)

            mid = Marker()
            mid.header.frame_id = 'map'
            mid.ns = 'frontier_medians'
            mid.id = i
            mid.type = Marker.SPHERE
            mid.pose.position = to_point(median_cell(frontier), 0.1)
            mid.pose.orientation.w = 1.0
            mid.scale.x = mid.scale.y = mid.scale.z = 0.2
            mid.color.r, mid.color.g, mid.color.b, mid.color.a = 1.0, 0.0, 0.0, 1.0
            array.markers.append(mid)

        self.marker_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = FrontierDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()