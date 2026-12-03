"""Separate ROS executables keep IK, VR HTTP and storage off the Grip path."""

import sys


def main():
    component = sys.argv.pop(1)
    if component == "web":
        from dagger.v4.web_bridge import main as serve

        serve()
        return
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init()
    if component == "gateway":
        from dagger.gateway.ros_node import GatewayNode

        node = GatewayNode()
    elif component == "mapper":
        from dagger.v4.mapper import CollectorVrMapper

        node = CollectorVrMapper()
    else:
        raise ValueError("unknown component")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if component == "gateway":
                node.close()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
