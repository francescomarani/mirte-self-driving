#!/usr/bin/env python3
"""Finds people in the camera image with OpenCV's built-in HOG detector."""

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray

UPSCALE = 2  # The detector needs people of at least 100 pixels, the camera has only 240 rows.
MIN_SCORE = 0.6


class PersonDetector(Node):
    def __init__(self):
        super().__init__("person_detector")
        self.bridge = CvBridge()
        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self.publisher = self.create_publisher(Detection2DArray, "/pedestrians", 10)
        self.create_subscription(
            Image, "/mirte/camera_rgb/image_raw", self.on_image, qos_profile_sensor_data
        )

    def on_image(self, msg: Image) -> None:
        gray = self.bridge.imgmsg_to_cv2(msg, "mono8")
        large = cv2.resize(gray, None, fx=UPSCALE, fy=UPSCALE)
        boxes, scores = self.hog.detectMultiScale(large, winStride=(8, 8), scale=1.05)

        detections = Detection2DArray(header=msg.header)
        for (x, y, width, height), score in zip(boxes, scores):
            if score < MIN_SCORE:
                continue
            detection = Detection2D(header=msg.header)
            detection.bbox.center.position.x = (x + width / 2) / UPSCALE
            detection.bbox.center.position.y = (y + height / 2) / UPSCALE
            detection.bbox.size_x = width / UPSCALE
            detection.bbox.size_y = height / UPSCALE
            detections.detections.append(detection)
        self.publisher.publish(detections)


def main() -> None:
    rclpy.init()
    rclpy.spin(PersonDetector())


if __name__ == "__main__":
    main()
