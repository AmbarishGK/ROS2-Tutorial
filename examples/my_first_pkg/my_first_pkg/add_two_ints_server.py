"""Offer an /add_two_ints service that returns the sum of two numbers."""
from example_interfaces.srv import AddTwoInts
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class AddTwoIntsServer(Node):

    def __init__(self) -> None:
        super().__init__('add_two_ints_server')
        self.service = self.create_service(
            AddTwoInts, 'add_two_ints', self.on_request)
        self.get_logger().info('Service /add_two_ints is ready.')

    def on_request(self, request: AddTwoInts.Request,
                   response: AddTwoInts.Response) -> AddTwoInts.Response:
        response.sum = request.a + request.b
        self.get_logger().info(
            f'Request: a={request.a} b={request.b} -> sum={response.sum}')
        return response


def main(args=None) -> None:
    try:
        with rclpy.init(args=args):
            rclpy.spin(AddTwoIntsServer())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
