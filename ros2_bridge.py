# ros2_bridge.py
import threading, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid  # kept to match your original
from utils.shared import shared

class WebNode(Node):
    def __init__(self):
        super().__init__('web_subs')
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(OccupancyGrid, '/map', lambda msg: None, 1)

    def on_scan(self, msg: LaserScan):
        with shared.scan_lock:
            shared.scan_ranges = msg.ranges
            shared.scan_angle_min = msg.angle_min
            shared.scan_angle_inc = msg.angle_increment
            shared.scan_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

def start_ros_spin_bg():
    def _spin():
        rclpy.init()
        node = WebNode()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()
    threading.Thread(target=_spin, daemon=True).start()
