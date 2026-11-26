"""Publish the camera preview and its active state without subscribing to raw images."""

import cv2
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image

from cartridge_cycle.geometry import stamp_ns


class VisionOverlay:
    def __init__(self, node, bridge, topic, title):
        self.node = node
        self.bridge = bridge
        self.title = title
        self.publisher = node.create_publisher(
            Image, topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.last = None
        self.set_active(False)

    def set_active(self, active):
        self.active = active
        if active:
            self.last = None
        self.publish()

    def wants_frame(self, header):
        return self.publisher.get_subscription_count() and (
            self.last is None or stamp_ns(header.stamp) - stamp_ns(self.last[1].stamp) >= 200_000_000)

    def show(self, pixels, header, status, accepted=False):
        if max(pixels.shape[:2]) > 640:
            scale = 640 / max(pixels.shape[:2])
            pixels = cv2.resize(pixels, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        self.last = (pixels, header, status, accepted)
        self.publish()

    def publish(self):
        title = f'{self.title} | VISION {"ON" if self.active else "OFF"}'
        if self.last is None:
            pixels = np.full((420, 640, 3), 24, dtype=np.uint8)
            header = None
            status = 'Waiting for an image' if self.active else 'Waiting for the next phase'
            accepted = False
        else:
            pixels, header, status, accepted = self.last
            if not self.active:
                title += ' (last frame)'
        image = cv2.copyMakeBorder(pixels, 65, 0, 0, 0, cv2.BORDER_CONSTANT, value=(22, 22, 22))
        cv2.putText(image, title, (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                    0.79, (245, 245, 245), 2, cv2.LINE_AA)
        while (len(status) > 3
               and cv2.getTextSize(status, cv2.FONT_HERSHEY_SIMPLEX, 0.63, 1)[0][0] > image.shape[1] - 20):
            status = status[:-4] + '...'
        cv2.putText(image, status, (10, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.63,
                    (100, 235, 160) if accepted else (100, 195, 255), 1, cv2.LINE_AA)
        msg = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        if header is not None:
            msg.header = header
        else:
            msg.header.stamp = self.node.get_clock().now().to_msg()
        self.publisher.publish(msg)
