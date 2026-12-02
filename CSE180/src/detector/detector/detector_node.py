"""Person detector for the warehouse search: camera frames in, person detections out.

Stage 4 of the final project. This file starts as the node skeleton and grows with the
detector work; perception inside the search node is stage 5 (search/README.md, section G).
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def main():
    rclpy.init()
    node = Node('detector')
    node.get_logger().info('detector node started')

    # Ctrl+C: rclpy's signal handler shuts the context down and the executor then
    # raises instead of returning, so both exceptions mean "stopped normally" here.
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    node.destroy_node()
    if rclpy.ok():          # the signal handler may already have shut it down
        rclpy.shutdown()


if __name__ == '__main__':
    main()
