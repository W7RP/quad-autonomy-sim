# quad-autonomy-sim

My first ever drone sim project. Had no clue how to sim anything drone related before this and had only worked with FPGAs and C# libs for ATmega boards til now.

Built the autonomy loop in PX4, Gazebo, and ROS 2 (C++20). I spent a lot of time on the custom Kalman filter for GPS less flight, which tracked position within 0.34 meters and altitude within 1.1 centimeters while averaging 10 to 14 microseconds per IMU callback. Added RGB-D mapping with RTAB-Map (about 2 centimeters median error) and a 3D RRT* planner that spots a dropped box in 80 to 150 milliseconds and replans in roughly 30 milliseconds.

Ran into a few issues here and there.
- The drone dropped out of offboard mode only when the GUI was open because of a stale DDS timestamp offset
- Gazebo's magnetometer broke whenever the drone tilted
- RTAB-Map loop closures bent the map from 1.9 centimeters to 7.5 centimeters error and made ghost walls

![Quadrotor avoiding an obstacle in Gazebo](docs/media/phase4_gazebo.jpg)
