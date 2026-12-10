#!/usr/bin/env python3

import math

from geometry_msgs.msg import PointStamped
from geometry_msgs.msg import TwistStamped
from irobot_create_msgs.msg import HazardDetection
from irobot_create_msgs.msg import HazardDetectionVector
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener


class FollowNode(Node):
    def __init__(self):
        super().__init__('follow_node')

        # following
        self.follow_distance = 1.0 # try to stay 1 m behind the guide
        self.follow_slack = 0.1 # lil bit o' slack with the dist so it's not jittery
        self.speed_gain = 0.3 # rate it gains speed as dist to marker increases
        self.max_speed = 1.0
        self.max_turn = 1.0
        self.heading_deadband = math.radians(3) # close enough to straight
        self.max_drive_heading = math.radians(20) # only drive if facing guide

        # obstacles
        self.stop_distance = 0.6
        self.front_half_angle = math.radians(30)
        # forward is -90 degrees in the scanner frame
        self.scan_forward_angle = -math.pi / 2

        # timing
        self.fresh_window = 0.5
        self.keyboard_timeout = 0.75

        # searching after we lose the marker
        self.search_duration = 30.0
        self.search_period = 1.6 # turn for 1 s, then pause for 0.6 s
        self.search_turn_time = 1.0
        self.search_turn_scale = 0.4 # search at 40 percent of max_turn

        self.latest_marker = None
        self.marker_time = None
        self.latest_scan = None
        self.scan_time = None
        self.hazard_received = False
        self.bump_latched = False
        self.latest_keyboard = None
        self.keyboard_time = None
        self.search_direction = 0.0
        self.last_marker_time = None
        self.mode = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(
            PointStamped,
            '/tour_guide/marker_position',
            self.marker_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )

        # get the saved hazard state when first connected, then updates
        hazard_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            HazardDetectionVector,
            '/hazard_detection',
            self.hazard_callback,
            hazard_qos,
        )
        self.create_subscription(
            TwistStamped, '/keyboard_input', self.keyboard_callback, 10
        )
        self.create_timer(0.1, self.tick)

    def ros_time(self):
        return self.get_clock().now().nanoseconds / 1e9

    def marker_callback(self, msg):
        self.latest_marker = msg
        self.marker_time = self.ros_time()

    def scan_callback(self, msg):
        self.latest_scan = msg
        self.scan_time = self.ros_time()

    # bumper detection
    def hazard_callback(self, msg):
        self.hazard_received = True
        if any(d.type == HazardDetection.BUMP for d in msg.detections):
            self.bump_latched = True

    def keyboard_callback(self, msg):
        self.latest_keyboard = msg
        self.keyboard_time = self.ros_time()

    # fresh means both received and taken recently (had to check both in case the robot lags in sending measurements)
    def fresh(self, msg, arrival_time, now):
        if msg is None or arrival_time is None:
            return False
        stamp = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        return (
            0.0 <= now - arrival_time <= self.fresh_window
            and 0.0 <= now - stamp <= self.fresh_window
        )

    # closest reading within 30 degrees of forward
    def front_distance(self):
        scan = self.latest_scan
        distances = []

        for index, distance in enumerate(scan.ranges):
            angle = scan.angle_min + index * scan.angle_increment
            difference = angle - self.scan_forward_angle
            difference = math.atan2(math.sin(difference), math.cos(difference))

            if abs(difference) > self.front_half_angle:
                continue

            if distance == math.inf:
                distance = scan.range_max
            if (
                math.isfinite(distance)
                and scan.range_min <= distance <= scan.range_max
            ):
                distances.append(distance)

        return min(distances) if distances else None

    # returns (mode, speed, turn), checked in order of priority
    def select_command(self, now):
        # do nothing if bumped
        if self.bump_latched:
            return 'STOP_BUMPER', 0.0, 0.0
        if not self.hazard_received:
            return 'WAIT_BUMPER', 0.0, 0.0

        # follow keyboard input (we usually dont)
        if (
            self.latest_keyboard is not None
            and 0.0 <= now - self.keyboard_time <= self.keyboard_timeout
        ):
            # Forget the old search, the guide has probably moved since
            self.search_direction = 0.0
            self.last_marker_time = None
            twist = self.latest_keyboard.twist
            return 'KEYBOARD', twist.linear.x, twist.angular.z

        if not self.fresh(self.latest_scan, self.scan_time, now):
            return 'WAIT_SCAN', 0.0, 0.0

        clearance = self.front_distance()
        if clearance is None or clearance <= self.stop_distance:
            return 'STOP_OBSTACLE', 0.0, 0.0

        if not self.fresh(self.latest_marker, self.marker_time, now):
            # When marker lost , spin to find (in bursts for camera focus issues)
            if (
                self.last_marker_time is not None
                and self.search_direction != 0.0
                and self.fresh_window < now - self.last_marker_time
                <= self.fresh_window + self.search_duration
            ):
                search_elapsed = (
                    now - self.last_marker_time - self.fresh_window
                )
                phase = search_elapsed % self.search_period

                if phase >= self.search_turn_time:
                    return 'SEARCH_PAUSE', 0.0, 0.0

                if self.search_direction > 0.0:
                    mode = 'SEARCH_LEFT'
                else:
                    mode = 'SEARCH_RIGHT'
                turn = self.search_direction * self.max_turn
                return mode, 0.0, turn * self.search_turn_scale
            return 'WAIT_MARKER', 0.0, 0.0

        # camera frame is x right, y down, z forward, so move it into
        # base_link where x is forward and y is left
        try:
            transform = self.tf_buffer.lookup_transform(
                'base_link',
                self.latest_marker.header.frame_id,
                Time.from_msg(self.latest_marker.header.stamp),
            )
            marker = do_transform_point(self.latest_marker, transform).point
        except TransformException:
            return 'WAIT_TRANSFORM', 0.0, 0.0

        if marker.x <= 0.0:
            return 'MARKER_BEHIND', 0.0, 0.0

        distance = math.hypot(marker.x, marker.y)
        heading = math.atan2(marker.y, marker.x)

        # remember which side we last saw the marker on for searching
        stamp = Time.from_msg(self.latest_marker.header.stamp).nanoseconds
        self.last_marker_time = min(self.marker_time, stamp / 1e9)

        # turn faster the further off it is
        if abs(heading) < self.heading_deadband:
            self.search_direction = 0.0
            turn = 0.0
        else:
            self.search_direction = 1.0 if heading > 0.0 else -1.0
            turn = max(-self.max_turn, min(self.max_turn, heading))

        # Drive faster the further away the guide is
        speed = 0.0
        if (
            distance > self.follow_distance + self.follow_slack
            and abs(heading) <= self.max_drive_heading
        ):
            speed = min(
                self.max_speed,
                self.speed_gain * (distance - self.follow_distance),
            )

        if speed > 0.0:
            mode = 'FOLLOW'
        elif turn != 0.0:
            mode = 'TURN'
        else:
            mode = 'HOLD_DISTANCE'
        return mode, speed, turn

    def publish_command(self, speed, turn):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'base_link'
        command.twist.linear.x = speed
        command.twist.angular.z = turn
        self.publisher.publish(command)

    def tick(self):
        mode, speed, turn = self.select_command(self.ros_time())

        if mode != self.mode:
            self.get_logger().info(f'Following mode: {mode}')
            self.mode = mode

        self.publish_command(speed, turn)


def main():
    rclpy.init()
    node = FollowNode()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_command(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
