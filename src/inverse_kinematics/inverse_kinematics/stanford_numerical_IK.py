"""
stanford_numerical_IK.py
Students should edit this scritp's function "stanford_numerical_IK_calc" with their solution to Numerical IK for the stanford.
"""
import sys
from pathlib import Path

WORKSPACE_ROOT = Path("/workspaces/COMP3766_final_project")
sys.path.append(str(WORKSPACE_ROOT))

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
import modern_robotics as mr
import numpy as np
from math import sqrt
from scipy.spatial.transform import Rotation as R_scipy

# --- Kinematic Parameters ---
d1 = 0.335
d2 = 0.135
d3 = 0.36
d4 = 0.03
d5 = 0.09
d6 = 0.06 

# Simulation Frame Offset (from your simulation screenshot)
# This aligns the mathematical tool frame with the physical mounting in URDF
quat_sim = [-0.5, -0.5, -0.4996, 0.5004]
R_sim = R_scipy.from_quat(quat_sim).as_matrix()

# Updated M matrix with simulation rotation
M = np.eye(4)
M[:3, :3] = R_sim # This aligns the math with the simulation's physical gripper
M[:3, 3] = [d3 + d4 + d5 + d6, -d2, 0]


# Screw Axes Slist
omega_s = np.array([
    [0, 0, 1],
    [0, -1, 0],
    [0, 0, 0],
    [1, 0, 0],
    [0, -1, 0],
    [1, 0, 0]
])

q_s = np.array([
    [0, 0, 0],
    [0, 0, 0],
    [0, -d2, 0],
    [d3,-d2, 0],
    [d4 + d3, -d2, 0],
    [d5 + d4 + d3, -d2, 0]
])

v_s = np.zeros((6, 3))
for i in range(6):
    if i == 2:
        v_s[i] = np.array([1, 0, 0])
    else:  
        v_s[i] = np.cross(-omega_s[i], q_s[i])

# Stanford Screw axis Space
Slist = np.hstack((omega_s, v_s)).T

class GoalPoseSubscriber(Node):

    def __init__(self):
        super().__init__('stanford_numerical_IK')
        self.subscription = self.create_subscription(Pose, 'goal_pose', self.goal_pose_callback, 10)
        self.publisher_ = self.create_publisher(JointState, 'joint_states', 10)
        self.joint_names = [
            'joint1', 'joint2', 'joint3', 
            'joint4', 'joint5', 'joint6'
        ]
        self.thetalist0 = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    def goal_pose_callback(self, pose_msg):
        self.get_logger().info(f'I heard orientation: {pose_msg.orientation}')
        self.get_logger().info(f'I heard position: {pose_msg.position}')

        stanford_joints_msg = JointState()
        stanford_joints_msg.header.stamp = self.get_clock().now().to_msg()
        stanford_joints_msg.name = self.joint_names
        stanford_joints_msg.position = self.stanford_numerical_IK_calc(pose_msg)

        self.get_logger().info(f'Publishing numerical Stanford joints: {stanford_joints_msg.position}')
        self.publisher_.publish(stanford_joints_msg)

    def stanford_numerical_IK_calc(self, pose_msg):
        # 1. Convert ROS Pose to Transformation Matrix Tsd
        R = self.quaternion_to_rotation_matrix(
            pose_msg.orientation.x, pose_msg.orientation.y,
            pose_msg.orientation.z, pose_msg.orientation.w
        )
        
        # Before creating Tsd, shift the Z coordinate
        target_x = pose_msg.position.x
        target_y = pose_msg.position.y
        target_z = pose_msg.position.z - 0.335 # Subtract d1 to move from floor to shoulder

        Tsd = np.eye(4)
        Tsd[:3, :3] = R # From your quaternion
        Tsd[:3, 3] = [target_x, target_y, target_z]

        # 2. Numerical IK Solver Settings
        eomg = 0.001  # Orientation tolerance (radians)
        ev = 0.0001   # Position tolerance (meters)

        # 3. Call Modern Robotics Solver
        # IKinSpace returns (thetalist, success)
        thetalist, success = mr.IKinSpace(Slist, M, Tsd, self.thetalist0, eomg, ev)

        if success:
            # Update the guess for the next frame to ensure smooth motion
            self.thetalist0 = thetalist
            return thetalist
        else:
            self.get_logger().error('Numerical IK failed to converge!')
            return self.thetalist0

    def quaternion_to_rotation_matrix(self, qx, qy, qz, qw):
        norm = sqrt(qx**2 + qy**2 + qz**2 + qw**2)
        qx, qy, qz, qw = qx/norm, qy/norm, qz/norm, qw/norm
        return np.array([
            [1 - 2*(qy**2 + qz**2), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw)],
            [2*(qx*qy + qz*qw), 1 - 2*(qx**2 + qz**2), 2*(qy*qz - qx*qw)],
            [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx**2 + qy**2)]
        ])


def main(args=None):
    rclpy.init(args=args)

    goal_pose_subscriber = GoalPoseSubscriber()
    rclpy.spin(goal_pose_subscriber)

    goal_pose_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
