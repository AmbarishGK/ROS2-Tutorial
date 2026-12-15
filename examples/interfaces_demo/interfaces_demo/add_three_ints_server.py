"""Offer an /add_three_ints service using the custom AddThreeInts type."""
from my_interfaces.srv import AddThreeInts
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class AddThreeIntsServer(Node):

    def __init__(self) -> None:
        super().__init__('add_three_ints_server')
        self.service = self.create_service(
            AddThreeInts, 'add_three_ints', self.on_request)

    def on_request(self, request: AddThreeInts.Request,
                   response: AddThreeInts.Response) -> AddThreeInts.Response:
        response.sum = request.a + request.b + request.c
        self.get_logger().info(
            f'{request.a} + {request.b} + {request.c} = {response.sum}')
        return response


def main(args=None) -> None:
    try:
        with rclpy.init(args=args):
            rclpy.spin(AddThreeIntsServer())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
