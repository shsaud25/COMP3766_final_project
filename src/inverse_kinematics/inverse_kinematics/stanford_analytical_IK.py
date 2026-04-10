"""
stanford_analytical_IK.py
Students should edit this scritp's function "stanford_analytical_IK_calc" with their solution to Analytical IK for the stanford.
"""
import sys
from pathlib import Path

WORKSPACE_ROOT = Path("/workspaces/COMP3766_final_project")
sys.path.append(str(WORKSPACE_ROOT))

import modern_robotics as mr
import numpy as np
from math import atan2, sqrt
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
# Stanford parameters
d1 = 0.335
d2 = 0.135
d3 = 0.36
d4 = 0.03
d5 = 0.09
d6 = 0.06 

# Define below the values for M, omega_s, q_s, v_s, and Slist for A4 stanford robot 

M = np.array([[1, 0, 0, d3  + d4 + d5 + d6],
              [0, 1, 0, -d2],
              [0, 0, 1, 0],
              [0, 0, 0, 1]])

omega_s = np.array([
    [0, 0, 1],
    [0, 1, 0],
    [0, 0, 0],
    [1, 0, 0],
    [0, 1, 0],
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
        super().__init__('stanford_analytical_IK')
        self.subscription = self.create_subscription(Pose, 'goal_pose', self.goal_pose_callback, 10)
        self.publisher_ = self.create_publisher(JointState, 'joint_states', 10)
        self.joint_names = [
            'joint1', 'joint2', 'joint3', 
            'joint4', 'joint5', 'joint6'
        ]

    def goal_pose_callback(self, pose_msg):
        self.get_logger().info(f'I heard orientation: {pose_msg.orientation}')
        self.get_logger().info(f'I heard position: {pose_msg.position}')

        stanford_joints_msg = JointState()
        stanford_joints_msg.header.stamp = self.get_clock().now().to_msg()
        stanford_joints_msg.name = self.joint_names
        stanford_joints_msg.position = self.stanford_analytical_IK_calc(pose_msg)

        self.get_logger().info(f'Publishing analytical Stanford joints: {stanford_joints_msg.position}')
        self.publisher_.publish(stanford_joints_msg)

    
    
    def stanford_analytical_IK_calc(self, pose_msg):
        def quaternion_to_rotation_matrix(qx, qy, qz, qw):
            """Convert ROS quaternion (x, y, z, w) to a 3x3 rotation matrix."""
            norm = sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
            if norm == 0:
                raise ValueError("Received zero-norm quaternion.")

            qx /= norm
            qy /= norm
            qz /= norm
            qw /= norm

            return np.array([
                [1 - 2*(qy*qy + qz*qz),     2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
                [    2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz),     2*(qy*qz - qx*qw)],
                [    2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy)]
            ])
        
        # Convert Pose message to homogeneous transform X
        R = quaternion_to_rotation_matrix(
            pose_msg.orientation.x,
            pose_msg.orientation.y,
            pose_msg.orientation.z,
            pose_msg.orientation.w,
        )

        X = np.eye(4)
        X[:3, :3] = R
        X[0, 3] = pose_msg.position.x
        X[1, 3] = pose_msg.position.y
        X[2, 3] = pose_msg.position.z

        try:
            # 2. Call the solver (make sure it's self. if it's a class method)
            thetalist = self.StanfordAnalyticalIK(X)
            
            thetalist[2] = thetalist[2] - 0.36
            # Return as a list for the JointState message
            return thetalist.tolist()
            
        except ValueError as exc:
            self.get_logger().error(f'Analytical IK failed: {exc}')
            # Return zeros (or your current joint positions) if IK fails
            return [0.0] * len(self.joint_names)
        

        
    def StanfordInversePosition(self, p):
        """
        Calculates theta1, theta2, and d3 for the Stanford arm.
        p: The [x, y, z] coordinates of the WRIST CENTER (not the tip).
        """
        px, py, pz = p

        # 1. Calculate the squared distance in the XY plane
        r_sq = px**2 + py**2
        
        # Safety check: ensure the point is outside the offset cylinder
        if r_sq < d2**2:
            raise ValueError("Target position is unreachable: inside the shoulder offset cylinder.")

        # 2. theta1 (Rotation about Z)
        # We subtract the angle offset caused by d2. 
        # We use -d2 to match your M matrix and screw axis definitions.
        theta1 = atan2(py, px) - atan2(-d2, sqrt(r_sq - d2**2))

        # 3. Horizontal distance from the shoulder pivot to the wrist center
        # This is the "base" of the elevation triangle
        horizontal_dist = sqrt(r_sq - d2**2)

        # 4. Vertical distance from the shoulder pivot
        z_off = pz - d1

        # 5. theta2 (Elevation angle)
        theta2 = atan2(z_off, horizontal_dist)

        # 6. d3 (Prismatic extension)
        # The physical length of the arm from the pivot to the wrist center
        d3_val = sqrt(horizontal_dist**2 + z_off**2)

        return theta1, theta2, d3_val

    def ExtractXYXAngles(self, R):
        """
        Extracts XYX Euler angles (alpha, beta, gamma) from a 3x3 rotation matrix.
        Assumes R = Rx(alpha) * Ry(beta) * Rx(gamma)
        """
        # beta is determined by R[0,0] which is cos(beta)
        # The sin(beta) component is found from the other elements in the first row/column
        sin_beta = sqrt(R[0,1]**2 + R[0,2]**2)
        beta = atan2(sin_beta, R[0,0])

        if sin_beta > 1e-6:
            # Standard case
            # R[1,0] = sin(alpha)*sin(beta)
            # R[2,0] = -cos(alpha)*sin(beta)
            alpha = atan2(R[1,0], -R[2,0])

            # R[0,1] = sin(beta)*sin(gamma)
            # R[0,2] = sin(beta)*cos(gamma)
            gamma = atan2(R[0,1], R[0,2])
        else:
            # Singularity case: beta is 0 or pi
            # If beta = 0, R = Rx(alpha + gamma)
            # We arbitrarily set alpha = 0 and solve for gamma
            alpha = 0.0
            # R[2,1] = sin(alpha+gamma)
            # R[1,1] = cos(alpha+gamma)
            gamma = atan2(R[2,1], R[1,1])

        return alpha, beta, gamma


    def StanfordInverseOrientation(self, X, theta1, theta2, d3_val):
        """
        Isolates the rotation of the wrist and extracts joint angles 4, 5, and 6.
        X: The 4x4 goal transformation matrix of the end-effector.
        """
        # 1. Use the fixed screw axes from your Slist
        S1 = Slist[:, 0]
        S2 = Slist[:, 1]
        S3 = Slist[:, 2]

        # 2. Calculate the inverse transformation of the first three joints
        # Note: The order must be reversed for the inverse: (T1*T2*T3)^-1 = T3^-1 * T2^-1 * T1^-1
        T03_inv = (
            mr.MatrixExp6(mr.VecTose3(-S3 * d3_val)) @
            mr.MatrixExp6(mr.VecTose3(-S2 * theta2)) @
            mr.MatrixExp6(mr.VecTose3(-S1 * theta1))
        )

        # 3. Calculate the rotation matrix R contributed ONLY by joints 4, 5, and 6
        # We multiply T03_inv by the goal X, and then multiply by the inverse of M
        # to find the relative rotation from the zero-position of the wrist.
        R_wrist_total = (T03_inv @ X @ mr.TransInv(M))[:3, :3]

        theta4, theta5, theta6 = self.ExtractXYXAngles(R_wrist_total)

        return theta4, theta5, theta6

        
        
        
        
    def StanfordAnalyticalIK(self, X):
        """
        Main IK function that decouples position and orientation.
        X: The 4x4 goal transformation matrix.
        """
        # 1. Extract the rotation and tip position from the goal matrix
        R_tip = X[:3, :3]
        P_tip = X[:3, 3]

        # 2. Calculate the Wrist Center (WC)
        # The wrist center is located by moving 'backward' from the tip 
        # along the tool's approach axis (X-axis in your zero configuration).
        # Length of wrist = d4 + d5 + d6
        L_wrist = d4 + d5 + d6
        
        # P_wc = P_tip - R_tip * [L_wrist, 0, 0]^T
        P_wc = P_tip - R_tip @ np.array([L_wrist, 0, 0])

        # 3. Solve Position IK using the Wrist Center
        # This gives us the correct theta1, theta2, and d3 to place the wrist
        theta1, theta2, d3_val = self.StanfordInversePosition(P_wc)

        # 4. Solve Orientation IK
        # We pass the original goal X. The function will 'back out' the 
        # rotation from the first 3 joints to find the wrist angles.
        theta4, theta5, theta6 = self.StanfordInverseOrientation(X, theta1, theta2, d3_val)

        return np.array([theta1, theta2, d3_val, theta4, theta5, theta6])


        



def main(args=None):
    rclpy.init(args=args)

    goal_pose_subscriber = GoalPoseSubscriber()
    rclpy.spin(goal_pose_subscriber)

    goal_pose_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
