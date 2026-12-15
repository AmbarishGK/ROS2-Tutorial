"""Publish a counting "Hello" message on the /chatter topic twice per second."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class Talker(Node):

    def __init__(self) -> None:
        super().__init__('talker')
        # Topic type, topic name, queue depth (keep the last 10 messages).
        self.publisher = self.create_publisher(String, 'chatter', 10)
        # Call self.on_timer every 0.5 seconds.
        self.timer = self.create_timer(0.5, self.on_timer)
        self.count = 0

    def on_timer(self) -> None:
        msg = String()
        msg.data = f'Hello ROS 2: {self.count}'
        self.publisher.publish(msg)
        self.get_logger().info(f'Publishing: "{msg.data}"')
        self.count += 1


def main(args=None) -> None:
    try:
        with rclpy.init(args=args):
            rclpy.spin(Talker())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
