# TFM
Generalized Voronoi-based path planning for mobile robots using MATLAB, Dijkstra and ROS 2.

## ROS 2 simulation: robot base code and reproducibility

The mobile robot base code used in this project was provided by TARS Robotics at the Universitat Politècnica de València (UPV). The original ROS 2 seminar repository is available here:

- [Seminario-2-ROS2-TARS-Robotics](https://github.com/ETM2097/Seminario-2-ROS2-TARS-Robotics)

The contribution of this TFM focuses on generalized Voronoi diagram construction and Dijkstra path planning in MATLAB, reconstruction of the geometric environment in Gazebo, and integration and tracking of the precomputed trajectories in ROS 2. The robot base code is credited to TARS Robotics and is not presented as an original contribution of this thesis.

For reproduction, consult the linked repository for the robot base setup and the `MATLAB/` and `ROS2/` directories of this repository for the thesis-specific implementation. The simulation also requires the corresponding SDF world, exported CSV data, and appropriate local file paths. The linked upstream version has not been pinned to a specific commit, so exact compatibility has not been verified.
