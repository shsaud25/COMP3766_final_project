# COMP3766 Final Project: Stanford Robot



This repository contains a complete ROS 2 implementation for the Stanford Robot. It includes packages for forward kinematics (URDF), numerical inverse kinematics, trajectory generation via services, and a MoveIt! configuration for motion planning

# Prerequisites
ROS 2 Jazzy

modern_robotics Python library 

SciPy and NumPy


# Installation & Building
To build the project, clone this repository into your workspace and run the following commands in a terminal:

Navigate to the workspace root 

    cd /workspaces/COMP3766_final_project

Build the interfaces first (required for the trajectory service)
colcon build --packages-select stanford_interfaces

    source install/setup.bash

Build all remaining packages

    colcon build --symlink-install
    source install/setup.bash

# Launching the System

1. Robot Simulation

   
Launch the base robot description and RViz environment in the same terminal:

    ros2 launch forward_kinematics display.launch.py

Then in a new terminal, run then following command to test the forward kinematics of ther robot which prints the the homogeneous transformation of frame {b}.

    ros2 run tests test_fk

2. Inverse Kinematics Node
   
Start the IK solver node which listens for goal poses in a terminal:

    ros2 run inverse_kinematics stanford_numerical_IK

Then in a new terminal, run the following command to test the inverse kinematics of the robot which publishes a goal pose to verify the ik solver

    ros2 run tests test_ik

3. Trajectory Generation Service
   
Run the service server that handles path planning requests in a terminal:

    ros2 run trajectory_generation stanford_trajectory

Then in a new terminal, run the following command to test the trajectory generation by calling the trajectory service and prints the joint path.

    ros2 run tests test_trajectory

4. MoveIt! (Bonus)

   
To showcase the MoveIt! motion planning environment:

    ros2 launch stanford_moveit_config demo.launch.py


Repository link: https://github.com/shsaud25/COMP3766_final_project/tree/Final-Project
