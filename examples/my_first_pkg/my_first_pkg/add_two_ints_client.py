"""
Call the /add_two_ints service once.

Usage: ros2 run my_first_pkg add_two_ints_client 2 3
"""
import sys

from example_interfaces.srv import AddTwoInts
import rclpy
from rclpy.node import Node


class AddTwoIntsClient(Node):

    def __init__(self) -> None:
        super().__init__('add_two_ints_client')
        self.client = self.create_client(AddTwoInts, 'add_two_ints')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /add_two_ints ...')

    def send_request(self, a: int, b: int) -> AddTwoInts.Response:
        request = AddTwoInts.Request()
        request.a = a
        request.b = b
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()


def main(args=None) -> None:
    if len(sys.argv) < 3:
        print('Usage: ros2 run my_first_pkg add_two_ints_client A B')
        sys.exit(1)
    a, b = int(sys.argv[1]), int(sys.argv[2])
    with rclpy.init(args=args):
        node = AddTwoIntsClient()
        response = node.send_request(a, b)
        node.get_logger().info(f'{a} + {b} = {response.sum}')


if __name__ == '__main__':
    main()
