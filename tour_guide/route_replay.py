#!/usr/bin/env python3

import json
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from irobot_create_msgs.msg import HazardDetection
from irobot_create_msgs.msg import HazardDetectionVector
from nav2_msgs.action import NavigateThroughPoses
from nav2_msgs.msg import Costmap
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener


class RouteReplay(Node):
    def __init__(self):
        super().__init__('route_replay')

        self.route_file = Path(self.declare_parameter(
            'route_file', str(Path.home() / 'tour_data' / 'route.json')
        ).value).expanduser()
        # recorded poses closer together than this get thinned out
        self.min_spacing = self.declare_parameter(
            'min_waypoint_spacing', 0.35
        ).value

        self.final_spacing = 0.10 # dont add a last stop closer than this
        self.blocked_cost = 253 # 253 inscribed, 254 lethal, 255 unknown
        self.off_map_cost = 255
        self.ready_timeout = 5.0 # nav_startup says it's ready every 1 s
        self.costmap_timeout = 3.0
        self.max_tf_age = 1.5
        self.startup_wait = 10.0
        self.goal_response_timeout = 10.0
        self.accept_timeout = 3.0
        self.goal_end_timeout = 6.0

        self.hazard_received = False
        self.bump_latched = False
        self.goal_handle = None
        self.pending_goal = None
        self.navigation_ready = False
        self.ready_time = None
        self.costmap = None
        self.costmap_time = None
        self.costmap_version = 0
        self.remaining_count = 0
        self.goal_number = 0

        self.navigator = ActionClient(
            self, NavigateThroughPoses, '/navigate_through_poses'
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # subscribe to costmap and hazard detection and nav ready stuff
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Bool, '/tour_guide/navigation_ready', self.ready_callback, 1
        )
        self.create_subscription(
            Costmap,
            '/global_costmap/costmap_raw',
            self.costmap_callback,
            latched_qos,
        )
        self.create_subscription(
            HazardDetectionVector,
            '/hazard_detection',
            self.hazard_callback,
            latched_qos,
        )

    def ros_time(self):
        return self.get_clock().now().nanoseconds / 1e9

    # bump latch
    def hazard_callback(self, msg):
        self.hazard_received = True
        if any(d.type == HazardDetection.BUMP for d in msg.detections):
            self.bump_latched = True

    def ready_callback(self, msg):
        self.navigation_ready = msg.data
        self.ready_time = time.monotonic()

    # if nav_startup said ready recently
    def startup_healthy(self):
        return (
            self.navigation_ready
            and self.ready_time is not None
            and time.monotonic() - self.ready_time <= self.ready_timeout
        )

    def costmap_callback(self, msg):
        self.costmap = msg
        self.costmap_time = time.monotonic()
        self.costmap_version += 1

    # is map recent
    def costmap_fresh(self):
        if self.costmap is None or self.costmap_time is None:
            return False
        stamp = Time.from_msg(self.costmap.header.stamp).nanoseconds / 1e9
        return (
            time.monotonic() - self.costmap_time <= self.costmap_timeout
            and 0.0 <= self.ros_time() - stamp <= self.costmap_timeout
        )

    def waypoint_cost(self, pose):
        metadata = self.costmap.metadata
        origin = metadata.origin.position
        col = math.floor((pose[0] - origin.x) / metadata.resolution)
        row = math.floor((pose[1] - origin.y) / metadata.resolution)
        if not (0 <= col < metadata.size_x and 0 <= row < metadata.size_y):
            return self.off_map_cost
        return self.costmap.data[row * metadata.size_x + col]

    # keep poses that are spread out (in order), turning in place
    # never makes a new waypoint
    def thin_route(self, poses):
        kept = [poses[0]]
        for pose in poses[1:-1]:
            if self.spacing(pose, kept[-1]) >= self.min_spacing:
                kept.append(pose)

        # end where the robot ended and dont let it be too close to the previous one
        last = poses[-1]
        if self.spacing(last, kept[-1]) >= self.final_spacing:
            kept.append(last)
        elif len(kept) > 1:
            kept[-1] = last
        return kept

    def spacing(self, a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    # drop waypoints sitting in an obstacle, either by checking the
    # costmap or by using a set of ones we already know are blocked
    def remove_blocked(self, poses, blocked=None):
        kept = []
        for pose in poses:
            if blocked is None:
                is_blocked = self.waypoint_cost(pose) >= self.blocked_cost
            else:
                is_blocked = pose in blocked

            if is_blocked:
                self.get_logger().warning(
                    f'Skipping blocked waypoint ({pose[0]:.2f}, {pose[1]:.2f})'
                )
            else:
                kept.append(pose)
        return kept

    def feedback_callback(self, msg, goal_number):
        # ignore feedback from an old goal, and only ever count down
        if goal_number == self.goal_number:
            count = msg.feedback.number_of_poses_remaining
            if 0 < count <= self.remaining_count:
                self.remaining_count = count

    # read the route json into a list of (x, y, yaw)
    def load_route(self):
        with self.route_file.open() as file:
            route = json.load(file)

        return [
            (float(pose['x']), float(pose['y']), float(pose['yaw']))
            for pose in route['poses']
        ]

    # wait for nav_startup, bumper, nav2, costmap, and localization
    def ready(self):
        deadline = time.monotonic() + self.startup_wait
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.bump_latched:
                self.get_logger().error(
                    'Bumper is pressed; replay will not start'
                )
                return False
            if (
                not self.startup_healthy()
                or not self.hazard_received
                or not self.navigator.server_is_ready()
                or not self.costmap_fresh()
            ):
                continue
            try:
                transform = self.tf_buffer.lookup_transform(
                    'map', 'base_link', Time()
                )
            except TransformException:
                continue
            stamp = Time.from_msg(transform.header.stamp).nanoseconds / 1e9
            if abs(self.ros_time() - stamp) <= self.max_tf_age:
                return True

        self.get_logger().error(
            'Waiting for Nav2, localization, costmap, or bumper data timed out'
        )
        return False

    # convert coords/yaw to an actual pose
    def make_pose(self, pose):
        x, y, yaw = pose
        target = PoseStamped()
        target.header.frame_id = 'map'
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose.position.x = x
        target.pose.position.y = y
        # yaw back to a quaternion
        target.pose.orientation.z = math.sin(yaw / 2.0)
        target.pose.orientation.w = math.cos(yaw / 2.0)
        return target

    # Cancel the nav2 goal and wait for it to actually end
    # returns false if we couldnt confirm it ended
    def cancel_goal(self, result_future=None):
        # let it answer a request before attempting to cancel it
        # (or else there's nothing to cancel ofc)
        if self.pending_goal is not None:
            rclpy.spin_until_future_complete(
                self, self.pending_goal, timeout_sec=self.accept_timeout
            )
            if not self.pending_goal.done():
                self.get_logger().warning(
                    'Could not confirm whether Nav2 accepted the goal'
                )
                return False
            self.goal_handle = self.pending_goal.result()
            self.pending_goal = None

        goal = self.goal_handle
        if goal is None or not goal.accepted:
            self.goal_handle = None
            return True

        # result means it's already done/dont need to cancel
        if result_future is None:
            result_future = goal.get_result_async()
        if not result_future.done():
            goal.cancel_goal_async()
            rclpy.spin_until_future_complete(
                self, result_future, timeout_sec=self.goal_end_timeout
            )

        if not result_future.done():
            self.get_logger().warning(
                'Could not confirm that the Nav2 goal ended'
            )
            return False

        self.goal_handle = None
        return True

    def replay(self):
        recorded = self.load_route()
        poses = self.thin_route(recorded)
        if len(poses) < 2:
            raise ValueError('Route has fewer than two distinct positions')
        if not self.ready():
            return

        poses = self.remove_blocked(poses)
        self.get_logger().info(
            f'Replaying {len(poses)} usable waypoints '
            f'from {len(recorded)} poses'
        )

        # send waypoints as a combined goal and replan if something is blocked
        while poses and rclpy.ok():
            if (
                self.bump_latched
                or not self.startup_healthy()
                or not self.costmap_fresh()
            ):
                self.get_logger().error(
                    'Replay stopped: required navigation data is unavailable'
                )
                return

            self.goal_number += 1
            goal_number = self.goal_number
            self.remaining_count = len(poses)
            goal = NavigateThroughPoses.Goal()
            goal.poses = [self.make_pose(pose) for pose in poses]
            self.get_logger().info(
                f'Navigating through {len(poses)} waypoints'
            )
            self.pending_goal = self.navigator.send_goal_async(
                goal,
                feedback_callback=lambda msg, number=goal_number: (
                    self.feedback_callback(msg, number)
                ),
            )
            rclpy.spin_until_future_complete(
                self, self.pending_goal, timeout_sec=self.goal_response_timeout
            )
            if not self.pending_goal.done():
                self.get_logger().error(
                    'Nav2 goal response timed out; stopping replay'
                )
                return
            self.goal_handle = self.pending_goal.result()
            self.pending_goal = None
            if not self.goal_handle.accepted:
                self.get_logger().error(
                    'Nav2 rejected the route; replay stopped'
                )
                return

            result = self.goal_handle.get_result_async()
            # a waypoint only counts as blocked if it's blocked in two
            # costmap updates in a row
            previous_blocked = set()
            last_version = self.costmap_version
            blocked = set()
            while rclpy.ok() and not result.done():
                rclpy.spin_once(self, timeout_sec=0.1)
                if (
                    self.bump_latched
                    or not self.startup_healthy()
                    or not self.costmap_fresh()
                ):
                    self.get_logger().error('Bumper hit or required navigation data lost; canceling')
                    self.cancel_goal(result)
                    return
                if self.costmap_version != last_version:
                    last_version = self.costmap_version
                    remaining = poses[-self.remaining_count:]
                    now_blocked = {
                        pose for pose in remaining
                        if self.waypoint_cost(pose) >= self.blocked_cost
                    }
                    blocked = now_blocked & previous_blocked
                    previous_blocked = now_blocked
                    if blocked and not result.done():
                        break

            if blocked and not result.done():
                self.get_logger().info(
                    'A waypoint is now blocked; replanning remaining tour'
                )
                if not self.cancel_goal(result):
                    return
                poses = self.remove_blocked(
                    poses[-self.remaining_count:], blocked
                )
                continue

            if not result.done():
                return
            status = result.result().status
            self.goal_handle = None
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(
                    'Tour complete (any skipped waypoints were logged)'
                )
                return

            # if nav2 gave up, see if it was because of a blocked waypoint
            # and try again without it
            if status == GoalStatus.STATUS_ABORTED and self.costmap_fresh():
                remaining = poses[-self.remaining_count:]
                updated = self.remove_blocked(remaining)
                if len(updated) < len(remaining):
                    poses = updated
                    continue
            self.get_logger().error(
                'Nav2 could not find or follow a safe route; replay stopped'
            )
            return

        self.get_logger().warning('No unblocked waypoints remain')


def main():
    # let python handle ctrl-c so we can cancel the nav2 goal first
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = RouteReplay()

    try:
        node.replay()
    except (OSError, ValueError, KeyError, TypeError) as error:
        node.get_logger().error(f'Unable to replay route: {error}')
    except KeyboardInterrupt:
        node.get_logger().info('Replay interrupted')
    finally:
        if rclpy.ok():
            node.cancel_goal()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
