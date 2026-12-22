#!/usr/bin/env python3
import rclpy
from anlorx_four_wheel_control_adapter.adapter import FourWheelAdapter


def main():
    rclpy.init()
    node = FourWheelAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
