#!/usr/bin/env python3

import json
import math
from pathlib import Path

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener


class RouteRecorder(Node):
    def __init__(self):
        super().__init__('route_recorder')

        # save a pose every sample_period seconds if we moved min_distance m
        self.sample_period = self.declare_parameter(
            'sample_period', 2.0
        ).value
        self.min_distance = self.declare_parameter(
            'min_distance', 0.10
        ).value
        self.route_file = Path(self.declare_parameter(
            'route_file', str(Path.home() / 'tour_data' / 'route.json')
        ).value).expanduser()

        self.marker_fresh_window = 0.5
        self.max_tf_age = 1.0

        self.poses = []
        self.recording = False
        self.finished = False
        self.last_sample_time = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            PointStamped,
            '/tour_guide/marker_position',
            self.marker_callback,
            qos_profile_sensor_data,
        )
        self.create_service(Trigger, '/tour_guide/save_route', self.save_route)
        self.create_timer(0.1, self.tick)
        self.get_logger().info('Waiting for the first marker detection')

    def ros_time(self):
        return self.get_clock().now().nanoseconds / 1e9

    # where the robot is on the map rn
    def robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_link', Time()
            )
        except TransformException:
            self.get_logger().warning(
                'Waiting for map transform', throttle_duration_sec=2.0
            )
            return None

        stamp = Time.from_msg(transform.header.stamp).nanoseconds / 1e9
        if abs(self.ros_time() - stamp) > self.max_tf_age:
            self.get_logger().warning(
                'Map transform is old', throttle_duration_sec=2.0
            )
            return None

        position = transform.transform.translation
        q = transform.transform.rotation  # quaternion
        # convert to yaw
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        return {'x': position.x, 'y': position.y, 'yaw': yaw}

    # start recording the first time we see the marker and know where we are
    def marker_callback(self, msg):
        if self.recording or self.finished:
            return

        now = self.ros_time()
        stamp = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        if not 0.0 <= now - stamp <= self.marker_fresh_window:
            return

        pose = self.robot_pose()
        if pose is None:
            return

        self.poses.append(pose)
        self.recording = True
        self.last_sample_time = now
        self.get_logger().info('Marker found, recording started (pose 1)')

    def add_pose(self):
        pose = self.robot_pose()
        if pose is None:
            return

        last = self.poses[-1]
        distance = math.hypot(pose['x'] - last['x'], pose['y'] - last['y'])

        # skip it if it didnt really move (e.g. turning in place for whatev reason)
        if distance >= self.min_distance:
            self.poses.append(pose)
            self.get_logger().info(
                f'Recorded pose {len(self.poses)}: '
                f'x={pose["x"]:.2f}, y={pose["y"]:.2f}'
            )

    def tick(self):
        # once weve started, losing the marker doesnt stop the recording
        if not self.recording:
            return

        now = self.ros_time()
        if now - self.last_sample_time >= self.sample_period:
            self.last_sample_time = now
            self.add_pose()

    # service callback, ros2 service call /tour_guide/save_route
    def save_route(self, request, response):
        if not self.poses:
            response.success = False
            response.message = 'No poses recorded yet'
            return response

        # grab where we ended up too
        if self.recording:
            self.add_pose()

        data = {'frame_id': 'map', 'map_file': 'map.yaml', 'poses': self.poses}

        # write to a temp file first so a failed save doesnt mess up old one
        try:
            self.route_file.parent.mkdir(parents=True, exist_ok=True)
            temporary_file = self.route_file.with_suffix('.json.tmp')
            with temporary_file.open('w') as file:
                json.dump(data, file, indent=2)
            temporary_file.replace(self.route_file)
        except OSError as error:
            response.success = False
            response.message = str(error)
            return response

        self.recording = False
        self.finished = True
        response.success = True
        response.message = (
            f'Saved {len(self.poses)} poses to {self.route_file}'
        )
        self.get_logger().info(response.message)
        return response


def main():
    rclpy.init()
    node = RouteRecorder()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
