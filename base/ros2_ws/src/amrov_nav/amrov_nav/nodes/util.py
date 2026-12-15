import json
from std_msgs.msg import Header, String


def header(node, frame):
    h = Header()
    h.stamp = node.get_clock().now().to_msg()
    h.frame_id = frame
    return h


def now_s(node):
    return node.get_clock().now().nanoseconds * 1e-9


def jmsg(d):
    return String(data=json.dumps(d))


def run(factory):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    rclpy.init()
    node = factory()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
