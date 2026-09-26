"""Decode a best-effort compressed camera stream without changing its stamp."""

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


class CompressedImageRelay(Node):
    def __init__(self):
        super().__init__('compressed_image_relay')
        self.declare_parameter(
            'input_topic', '/remote/front_camera/image_compressed'
        )
        self.declare_parameter('output_topic', '/front_camera/image')

        self.bridge = CvBridge()
        self.publisher = self.create_publisher(
            Image,
            str(self.get_parameter('output_topic').value),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CompressedImage,
            str(self.get_parameter('input_topic').value),
            self._image_callback,
            qos_profile_sensor_data,
        )
        self.decode_failures = 0

    def _image_callback(self, message):
        try:
            encoded = np.frombuffer(message.data, dtype=np.uint8)
            frame = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
            if frame is None or frame.size == 0:
                raise ValueError('OpenCV returned an empty image')
            output = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            output.header = message.header
            self.publisher.publish(output)
            self.decode_failures = 0
        except (CvBridgeError, ValueError, TypeError) as error:
            self.decode_failures += 1
            if self.decode_failures == 1 or self.decode_failures % 20 == 0:
                self.get_logger().warning(
                    f'Compressed camera decode failed: {error}'
                )


def main(args=None):
    rclpy.init(args=args)
    node = CompressedImageRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
