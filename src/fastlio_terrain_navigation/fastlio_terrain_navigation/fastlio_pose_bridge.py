"""Bridge FAST-LIO's 6DoF odometry into a Nav2-compatible TF tree."""

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class FastlioPoseBridge(Node):
    def __init__(self):
        super().__init__('fastlio_pose_bridge')
        self.declare_parameter('input_topic', '/Odometry')
        self.declare_parameter('output_3d_topic', '/terrain/odometry_3d')
        self.declare_parameter('nav2_odom_topic', '/odom')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('pose_offset_z', 0.0)

        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.pose_offset_z = float(
            self.get_parameter('pose_offset_z').value
        )
        self.full_pose_pub = self.create_publisher(
            Odometry, self.get_parameter('output_3d_topic').value, 20
        )
        self.nav_odom_pub = self.create_publisher(
            Odometry, self.get_parameter('nav2_odom_topic').value, 20
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_map_to_odom()
        self.create_subscription(
            Odometry,
            self.get_parameter('input_topic').value,
            self._odometry_callback,
            20,
        )

    def _publish_map_to_odom(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.map_frame
        transform.child_frame_id = self.odom_frame
        transform.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(transform)

    def _odometry_callback(self, source):
        message = Odometry()
        message.header.stamp = source.header.stamp
        message.header.frame_id = self.odom_frame
        message.child_frame_id = self.base_frame
        message.pose = source.pose
        message.pose.pose.position.z += self.pose_offset_z
        message.twist = source.twist
        self.nav_odom_pub.publish(message)

        full_pose = Odometry()
        full_pose.header.stamp = source.header.stamp
        full_pose.header.frame_id = self.map_frame
        full_pose.child_frame_id = self.base_frame
        full_pose.pose = message.pose
        full_pose.twist = source.twist
        self.full_pose_pub.publish(full_pose)

        transform = TransformStamped()
        transform.header = message.header
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = message.pose.pose.position.x
        transform.transform.translation.y = message.pose.pose.position.y
        transform.transform.translation.z = message.pose.pose.position.z
        transform.transform.rotation = message.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = FastlioPoseBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
