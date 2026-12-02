# quad-autonomy-sim

A simulated autonomous quadrotor built on PX4 SITL, Gazebo Harmonic, and ROS 2 (C++20). 

My magnum opus is a "custom" error-state Kalman filter (EKSF) for GPS-less state estimation. 

RGB-D mapping done with RTAB-Map, and a 3D RRT* planner that replans around new obstacles mid flight.

![Quadrotor avoiding an obstacle in Gazebo](docs/media/phase4_gazebo.jpg)
