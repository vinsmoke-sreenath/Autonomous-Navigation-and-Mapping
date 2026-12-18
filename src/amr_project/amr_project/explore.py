#!/usr/bin/env python3
"""Send the robot to the nearest frontier, again and again, until none are left."""
import math

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray


class Explorer(Node):

    def __init__(self):
        super().__init__('explorer')
        param = lambda name, value: self.declare_parameter(name, value).value
        self.blacklist_radius = param('blacklist_radius', 0.4)  # metres
        self.goal_timeout = param('goal_timeout', 90.0)         # seconds
        self.settle_time = param('settle_time', 6.0)            # seconds
        self.done_after = param('done_after', 15.0)             # seconds
        self.min_goal_distance = param('min_goal_distance', 1.0)  # metres
        self.min_travel = param('min_travel', 0.6)              # metres
        self.stuck_time = param('stuck_time', 15.0)             # seconds
        self.stuck_distance = param('stuck_distance', 0.3)      # metres

        self.frontiers = None      # list of (red ball, [cells]), None until first message
        self.near_misses = []      # reached goals whose frontier stayed after a tiny move
        self.goal_key = None       # red ball of the frontier we are driving to
        self.goal_from = None      # robot position when the goal was sent
        self.progress_pos = None   # where the robot was when it last made progress
        self.progress_time = 0.0
        self.blacklist = []        # (x, y) points we won't try again
        self.goal = None           # (x, y) we are currently driving to
        self.goal_handle = None
        self.goal_start = None
        self.cancelling = False
        self.reached = None        # goal we just reached, waiting to be checked
        self.wait_until = None
        self.empty_since = None
        self.done = False

        self.create_subscription(MarkerArray, '/frontiers', self.frontiers_callback, 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(1.0, self.think)
        self.get_logger().info('Explorer started')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # 1. Listen: keep the positions of the red balls
    def frontiers_callback(self, msg):
        balls, cells = {}, {}
        for m in msg.markers:
            if m.ns == 'frontier_medians':
                balls[m.id] = (m.pose.position.x, m.pose.position.y)
            elif m.ns == 'frontier_cells':
                cells[m.id] = [(p.x, p.y) for p in m.points]
        self.frontiers = [(balls[i], cells.get(i, [])) for i in balls]

    def pick_goal(self, ball, cells, robot):
        """Use the red ball, unless it is too close to teach the map anything."""
        if math.dist(ball, robot) >= self.min_goal_distance or not cells:
            return ball
        far = [c for c in cells if math.dist(c, robot) >= self.min_goal_distance]
        if far:
            return min(far, key=lambda c: math.dist(c, robot))
        return max(cells, key=lambda c: math.dist(c, robot))

    def is_near(self, a, b):
        return math.dist(a, b) < self.blacklist_radius

    # 2. Think: runs every second and decides what to do
    def think(self):
        if self.done or self.frontiers is None:
            return

        # Already driving: only check that it isn't taking too long
        if self.goal is not None:
            too_long = self.now() - self.goal_start > self.goal_timeout
            stuck = self.is_stuck()
            if (too_long or stuck) and self.goal_handle is not None and not self.cancelling:
                reason = 'Not making progress' if stuck else 'Taking too long'
                self.get_logger().warn(f'{reason}, cancelling this goal')
                self.cancelling = True
                self.goal_handle.cancel_goal_async()
            return

        # Just finished a goal: give SLAM a moment to update the map
        if self.wait_until is not None:
            if self.now() < self.wait_until:
                return
            self.wait_until = None

        # We got there, but the frontier is still there: going again won't help
        if self.reached is not None:
            key, travelled = self.reached
            self.reached = None
            if any(self.is_near(b, key) for b, _ in self.frontiers):
                misses = sum(self.is_near(k, key) for k in self.near_misses)
                if travelled >= self.min_travel or misses >= 2:
                    self.get_logger().info('Reached it but nothing new appeared, blacklisting')
                    self.blacklist.append(key)
                else:
                    self.get_logger().info('Barely moved, so the map did not change. Will retry')
                    self.near_misses.append(key)

        candidates = [(b, c) for b, c in self.frontiers
                      if not any(self.is_near(b, x) for x in self.blacklist)]

        if not candidates:
            if self.empty_since is None:
                self.empty_since = self.now()
            elif self.now() - self.empty_since > self.done_after:
                self.done = True
                self.get_logger().info('EXPLORATION COMPLETE. You can save the map now.')
            return
        self.empty_since = None

        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            self.get_logger().warn('Waiting for robot pose', throttle_duration_sec=5.0)
            return
        robot = (tf.transform.translation.x, tf.transform.translation.y)

        if not self.nav.server_is_ready():
            self.get_logger().warn('Waiting for Nav2', throttle_duration_sec=5.0)
            return

        ball, cells = min(candidates, key=lambda f: math.dist(f[0], robot))
        self.send_goal(self.pick_goal(ball, cells, robot), ball, robot)

    def is_stuck(self):
        """True if the robot has stayed within stuck_distance for stuck_time seconds."""
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return False
        pos = (tf.transform.translation.x, tf.transform.translation.y)
        if self.progress_pos is None or math.dist(pos, self.progress_pos) >= self.stuck_distance:
            self.progress_pos, self.progress_time = pos, self.now()
            return False
        return self.now() - self.progress_time > self.stuck_time

    # 3. Act: the code version of clicking "2D Goal Pose"
    def send_goal(self, target, key, robot):
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = 'map'
        msg.pose.pose.position.x = target[0]
        msg.pose.pose.position.y = target[1]
        yaw = math.atan2(target[1] - robot[1], target[0] - robot[0])
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)

        self.goal = target
        self.goal_key = key
        self.goal_from = robot
        self.progress_pos = None
        self.goal_handle = None
        self.goal_start = self.now()
        self.cancelling = False
        self.get_logger().info(f'Going to frontier at ({target[0]:.2f}, {target[1]:.2f})')
        self.nav.send_goal_async(msg).add_done_callback(self.goal_response)

    def goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('Nav2 is not accepting goals yet, will retry')
            self.goal = None
            self.wait_until = self.now() + 3.0
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.goal_result)

    # 4. Learn: did it work?
    def goal_result(self, future):
        if future.result().status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Reached the frontier')
            self.reached = (self.goal_key, math.dist(self.goal_from, self.goal))
        else:
            self.get_logger().warn('Could not reach it, blacklisting')
            self.blacklist.append(self.goal_key)
        self.goal = None
        self.goal_handle = None
        self.wait_until = self.now() + self.settle_time


def main(args=None):
    rclpy.init(args=args)
    node = Explorer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()