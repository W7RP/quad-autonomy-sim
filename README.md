# quad-autonomy-sim

A simulated autonomous quadrotor built on PX4 SITL, Gazebo Harmonic, and ROS 2 (C++20). It includes a custom error-state Kalman filter for GPS-less state estimation, RGB-D mapping with RTAB-Map, and a 3D RRT* planner that replans around new obstacles mid-flight.

![Quadrotor avoiding an obstacle in Gazebo](docs/media/phase4_gazebo.jpg)
