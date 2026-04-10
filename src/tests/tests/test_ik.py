import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
import numpy as np
from scipy.spatial.transform import Rotation as R

class IKTestNode(Node):
    def __init__(self):
        super().__init__('ik_test_node')
        # Topic must match the subscriber in your IK nodes
        self.publisher = self.create_publisher(Pose, 'goal_pose', 10)
        
        # Timer to send the pose once every 2 seconds
        self.timer = self.create_timer(2.0, self.timer_callback)
        self.get_logger().info('IK Test Node started. Publishing test pose to /goal_pose...')

    def timer_callback(self):
        msg = Pose()

        # --- REACHABLE TEST POSE (World Frame) ---
        # Position: Front and slightly left of the base
        msg.position.x = 0.5   # 50cm forward
        msg.position.y = 0.1   # 10cm left
        msg.position.z = 0.5   # 50cm above floor (Shoulder is at 0.335)

        # Orientation: Identity (Gripper points forward)
        msg.orientation.x = 0.0
        msg.orientation.y = 0.0
        msg.orientation.z = 0.0
        msg.orientation.w = 1.0

        self.publisher.publish(msg)

        # Readable console output
        log_msg = "\n" + "="*40
        log_msg += "\n[IK TEST: SENDING GOAL]"
        log_msg += f"\nTarget (World): [{msg.position.x}, {msg.position.y}, {msg.position.z}]"
        log_msg += "\n" + "="*40
        self.get_logger().info(log_msg)

def main(args=None):
    rclpy.init(args=args)
    node = IKTestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()