"""Broadcast a moving frame called "orbit" that circles around base_link."""
import math

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class FrameBroadcaster(Node):

    def __init__(self) -> None:
        super().__init__('frame_broadcaster')
        self.declare_parameter('radius', 1.0)
        self.broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(0.05, self.on_timer)  # 20 Hz

    def on_timer(self) -> None:
        radius = self.get_parameter('radius').value
        now = self.get_clock().now()
        angle = now.nanoseconds * 1e-9 * 0.5  # half a radian per second

        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = 'base_link'
        t.child_frame_id = 'orbit'
        t.transform.translation.x = radius * math.cos(angle)
        t.transform.translation.y = radius * math.sin(angle)
        t.transform.translation.z = 0.5
        # Rotate about Z so the frame always faces along its path.
        yaw = angle + math.pi / 2
        t.transform.rotation.z = math.sin(yaw / 2)
        t.transform.rotation.w = math.cos(yaw / 2)
        self.broadcaster.sendTransform(t)


def main(args=None) -> None:
    try:
        with rclpy.init(args=args):
            rclpy.spin(FrameBroadcaster())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
