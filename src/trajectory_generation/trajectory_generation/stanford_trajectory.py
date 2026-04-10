import sys
from pathlib import Path
WORKSPACE_ROOT = Path("/workspaces/COMP3766_final_project")
sys.path.append(str(WORKSPACE_ROOT))

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
from stanford_interfaces.srv import GenerateTrajectory # Our new service
import modern_robotics as mr
import numpy as np
from scipy.spatial.transform import Rotation as R_scipy
import time

# Parameters from Stanford Diagram
d1, d2, d3, d4, d5, d6 = 0.335, 0.135, 0.36, 0.03, 0.09, 0.06 

# Simulation Frame Offset to match URDF
quat_sim = [-0.5, -0.5, -0.4996, 0.5004]
R_sim = R_scipy.from_quat(quat_sim).as_matrix()

M = np.eye(4)
M[:3, :3] = R_sim
M[:3, 3] = [d3 + d4 + d5 + d6, -d2, 0]

# Screw Axes with Joint 2 Inversion Fix
omega_s = np.array([[0,0,1], [0,-1,0], [0,0,0], [1,0,0], [0,-1,0], [1,0,0]])
q_s = np.array([[0,0,0], [0,0,0], [0,-d2,0], [d3,-d2,0], [d4+d3,-d2,0], [d5+d4+d3,-d2,0]])
v_s = np.zeros((6, 3))
for i in range(6):
    if i == 2: v_s[i] = [1, 0, 0] 
    else: v_s[i] = np.cross(-omega_s[i], q_s[i])
Slist = np.hstack((omega_s, v_s)).T

class StanfordTrajectoryService(Node):
    def __init__(self):
        super().__init__('stanford_trajectory_service')
        self.srv = self.create_service(GenerateTrajectory, 'generate_trajectory', self.handle_request)
        self.publisher_ = self.create_publisher(JointState, 'joint_states', 10)
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        self.thetalist_guess = np.zeros(6)

    def handle_request(self, request, response):
        self.get_logger().info('Processing Service Request...')
        Xstart = M 
        
        # Shift World goal to Shoulder frame {s}
        Xend = self.pose_to_matrix(request.goal_pose)
        Xend[2, 3] -= 0.335 

        trajectory = mr.CartesianTrajectory(Xstart, Xend, 5.0, 50, 3)
        delay = 5.0 / (50 - 1)

        for i in range(50):
            # Use Space IK solver
            thetalist, success = mr.IKinSpace(Slist, M, trajectory[i], self.thetalist_guess, 0.01, 0.001)
            if success:
                self.thetalist_guess = thetalist
                msg = JointState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = self.joint_names
                msg.position = thetalist.tolist()
                self.publisher_.publish(msg)
            time.sleep(delay)

        response.success = True
        return response

    def pose_to_matrix(self, pose):
        R = R_scipy.from_quat([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]).as_matrix()
        T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
        return T

def main():
    rclpy.init()
    rclpy.spin(StanfordTrajectoryService())
    rclpy.shutdown()