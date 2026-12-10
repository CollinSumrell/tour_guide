#!/usr/bin/env python3

import cv2
from cv_bridge import CvBridge
from cv_bridge import CvBridgeError
from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import Image


# finds the guide's aruco marker and estimates where it is (camera frame)
class MarkerTracker(Node):
    def __init__(self):
        super().__init__('marker_tracker')

        self.target_id = 0
        self.marker_size = self.declare_parameter(
            'marker_size', 0.161925  # printed marker side length in m
        ).value
        # Fixes the intrinsics for the OAK-D preview crop
        # (scales them by 1280/720 about the image center)
        self.correct_preview_crop = self.declare_parameter(
            'correct_preview_crop', False
        ).value
        self.preview_scale = 1280.0 / 720.0

        self.was_visible = None
        self.bridge = CvBridge()
        self.camera_info = None

        # Setup for getting the correct marker
        self.dictionary = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )
        self.detector_parameters = cv2.aruco.DetectorParameters_create()

        self.image_publisher = self.create_publisher(
            Image, '/tour_guide/marker_image', 10
        )
        self.position_publisher = self.create_publisher(
            PointStamped, '/tour_guide/marker_position', 10
        )
        self.create_subscription(
            CameraInfo,
            '/oakd/rgb/preview/camera_info',
            self.camera_info_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            '/oakd/rgb/preview/image_raw',
            self.image_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            'Waiting for camera images; looking for marker 0.'
        )

    def camera_info_callback(self, msg):
        self.camera_info = msg

    # use the marker size and calibration to get its center in meters
    def estimate_position(self, corner, image_msg):
        info = self.camera_info
        if info is None or info.k[0] <= 0.0 or info.k[4] <= 0.0:
            return None

        # calibration has to match the image we're actually looking at
        if (
            (info.width, info.height) != (image_msg.width, image_msg.height)
            or info.header.frame_id != image_msg.header.frame_id
        ):
            self.get_logger().warning(
                'Camera calibration and image size/frame do not match.',
                throttle_duration_sec=5.0,
            )
            return None

        if info.distortion_model not in ('plumb_bob', 'rational_polynomial'):
            self.get_logger().error(
                'This distortion model is not supported by this node.',
                throttle_duration_sec=5.0,
            )
            return None

        camera_matrix = np.array(info.k, dtype=np.float64).reshape(3, 3)
        distortion = np.asarray(info.d, dtype=np.float64)

        if self.correct_preview_crop:
            # Scale focal lengths and the optical center about the middle
            scale = self.preview_scale
            center_x = info.width / 2.0
            center_y = info.height / 2.0

            camera_matrix[0, 0] *= scale
            camera_matrix[1, 1] *= scale

            camera_matrix[0, 2] = (
                center_x + (camera_matrix[0, 2] - center_x) * scale
            )
            camera_matrix[1, 2] = (
                center_y + (camera_matrix[1, 2] - center_y) * scale
            )

        try:
            # Keeps all the distortion coefficients, including 8 value ones
            _, translations, _ = cv2.aruco.estimatePoseSingleMarkers(
                [corner], self.marker_size, camera_matrix, distortion
            )
        except cv2.error as error:
            self.get_logger().warning(
                f'Could not estimate marker position: {error}',
                throttle_duration_sec=5.0,
            )
            return None

        position = translations[0, 0]
        if not np.all(np.isfinite(position)) or position[2] <= 0.0:
            return None

        return position

    # look for teh marker in every camera image
    def image_callback(self, msg):
        try:
            # copy so we can draw on it
            image = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            ).copy()
        except CvBridgeError as error:
            self.get_logger().error(f'Could not read camera image: {error}')
            return

        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(
            gray,
            self.dictionary,
            parameters=self.detector_parameters,
        )

        visible = False
        position = None
        if ids is not None:
            for index, marker_id in enumerate(ids.flatten()):
                if int(marker_id) == self.target_id:
                    visible = True
                    cv2.aruco.drawDetectedMarkers(
                        image, [corners[index]], ids[index:index + 1]
                    )
                    position = self.estimate_position(corners[index], msg)
                    break

        if position is not None:
            # Optical frame: x right, y down, z forward
            point = PointStamped()
            point.header = msg.header
            point.point.x = float(position[0])
            point.point.y = float(position[1])
            point.point.z = float(position[2])
            self.position_publisher.publish(point)

        # Put status on frame
        status = 'FOUND' if visible else 'NOT FOUND'
        color = (0, 255, 0) if visible else (0, 0, 255)
        labels = [f'Marker {self.target_id}: {status}']
        if position is not None:
            labels.append(f'Forward: {position[2]:.2f} m')
            labels.append(f'Right: {position[0]:+.2f} m')
        elif visible:
            labels.append('Position unavailable')

        for row, label in enumerate(labels):
            cv2.putText(
                image,
                label,
                (10, 20 + 20 * row),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                color,
                1,
            )

        try:
            output = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        except CvBridgeError as error:
            self.get_logger().error(f'Could not publish camera image: {error}')
            return

        # Keep the camera's timestamp and frame
        output.header = msg.header
        self.image_publisher.publish(output)

        if visible != self.was_visible:
            self.get_logger().info(f'Guide marker: {status}')
            self.was_visible = visible


def main():
    rclpy.init()
    node = MarkerTracker()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
