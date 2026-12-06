import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool
import message_filters

class ArmController(Node):
    def __init__(self):
        super().__init__('arm_controller')

        # replace this with reading from params
        self.pose_topic = "/hand/pose"

        position  = message_filters.Subscriber(self, PointStamped, self.pose_topic)


def main():
    rclpy.init()
    node = ArmController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()