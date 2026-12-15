"""Publish a my_interfaces/msg/Num message on /num once per second."""
from my_interfaces.msg import Num
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class NumPublisher(Node):

    def __init__(self) -> None:
        super().__init__('num_publisher')
        self.publisher = self.create_publisher(Num, 'num', 10)
        self.timer = self.create_timer(1.0, self.on_timer)
        self.count = 0

    def on_timer(self) -> None:
        msg = Num()
        msg.num = self.count
        self.publisher.publish(msg)
        self.get_logger().info(f'Publishing num={msg.num}')
        self.count += 1


def main(args=None) -> None:
    try:
        with rclpy.init(args=args):
            rclpy.spin(NumPublisher())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
