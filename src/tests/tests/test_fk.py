import rclpy
from rclpy.node import Node
import numpy as np
from tf2_ros import Buffer, TransformListener
from scipy.spatial.transform import Rotation as R

class FKTestNode(Node):
    def __init__(self):
        super().__init__('fk_test_node')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(1.0, self.timer_callback)

    def timer_callback(self):
        try:
            # Look up transform from {s} to {b}
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform('{s}', '{b}', now)
            
            # Extract position and rotation
            p = trans.transform.translation
            q = trans.transform.rotation
            
            # Convert to 4x4 Homogeneous Matrix
            T = np.eye(4)
            T[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            T[:3, 3] = [p.x, p.y, p.z]
            
            self.get_logger().info(f'\n--- Current Tsb (Forward Kinematics) ---\n{T}')
        except Exception as e:
            self.get_logger().warn(f'Could not find transform: {e}')

def main():
    rclpy.init()
    rclpy.spin(FKTestNode())
    rclpy.shutdown()