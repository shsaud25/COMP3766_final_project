import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState

class TrajectoryTestNode(Node):
    def __init__(self):
        super().__init__('trajectory_test_node')
        
        # Publisher to trigger your stanford_trajectory node
        self.publisher = self.create_publisher(Pose, 'goal_pose', 10)
        
        # Subscriber to listen to the resulting trajectory
        self.subscription = self.create_subscription(
            JointState, 
            'joint_states', 
            self.joint_state_callback, 
            10
        )
        
        # Timer to trigger the test once
        self.timer = self.create_timer(2.0, self.send_goal)
        self.get_logger().info('Trajectory Test Node: Waiting to send goal...')

    def send_goal(self):
        msg = Pose()
        # Test target in World Frame
        msg.position.x = 0.4
        msg.position.y = -0.2
        msg.position.z = 0.6
        msg.orientation.w = 1.0
        
        self.publisher.publish(msg)
        self.get_logger().info(f'Sent goal: {msg.position.x}, {msg.position.y}, {msg.position.z}')
        self.timer.cancel() # Only run once

    def joint_state_callback(self, msg):
        # Print the resulting trajectory points to the console
        pos = msg.position
        formatted_joints = [f"{p:.4f}" for p in pos]
        self.get_logger().info(f'Trajectory Point Received: {formatted_joints}')

def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryTestNode()
    rclpy.spin(node)
    rclpy.shutdown()