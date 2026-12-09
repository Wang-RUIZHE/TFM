# TFM — Generalized Voronoi-based mobile robot path planning

Master's thesis by Ruizhe Wang, Universitat Politècnica de València (UPV).

This project constructs generalized Voronoi diagrams from geometric obstacle primitives in MATLAB, computes a shortest route on the resulting graph using Dijkstra, and integrates the precomputed route into a ROS 2 / Gazebo simulation.

## 1. MATLAB implementation

Run [main_Voronoi.m](MATLAB/main_Voronoi.m) from the MATLAB directory. The default configuration uses scenario 5.

| File | Function |
| --- | --- |
| `main_Voronoi.m` | Main workflow: environment, candidate generation, clipping, graph construction, planning, visualization and export. |
| `definirEscenario.m` | Defines the geometric test environments. |
| `configurarEntorno.m` | Builds the configuration-space model and geometric primitives for the robot radius. |
| `generarPuntoPunto.m` | Generates point–point equidistant lines. |
| `generarPuntoArista.m` | Generates point–line parabolic candidates. |
| `generarAristaArista.m` | Generates line–line bisectors. |
| `generarPuntoArcoFormula.m` | Generates point–arc equidistance candidates. |
| `generarArcoRectaFormula.m` | Generates arc–line equidistance candidates. |
| `generarArcoArcoFormula.m` | Generates arc–arc equidistance candidates. |
| `recorteVoronoi.m` | Clips and validates classical and arc-related candidates. |
| `ajustarTransicionesVoronoi.m` | Adjusts connections between Voronoi fragments. |
| `diagnosticarRelacionesVoronoi.m` | Compares candidate and valid fragments for the six geometric families. |
| `construirGrafoVoronoiModulo.m` | Constructs the discrete Voronoi graph through its graph-building routine. |
| `planificarRuta.m` | Validates terminal points, connects them to the graph and computes the route. |
| `visualizarResultados.m` | Displays original and expanded environments, candidates, clipped diagram and planned route. |
| `dib_rectas2.m` | Drawing helper for line segments. |

### Exported results

- [voronoi_edges.csv](MATLAB/voronoi_edges.csv): graph edges, with columns x1, y1, x2, y2.
- [voronoi_resultado.mat](MATLAB/voronoi_resultado.mat): saved planning result, graph and terminal coordinates.
- [dijkstra_path.csv](MATLAB/dijkstra_path.csv): ordered route coordinates (x, y). The supplied main script exports the graph CSV and MAT file; the route CSV is supplied separately.

## 2. ROS 2 / Gazebo implementation

| File | Function |
| --- | --- |
| [matlab_scenario5_native.sdf](ROS2/matlab_scenario5_native.sdf) | Gazebo world corresponding to the geometric test environment. |
| [visualize_map.py](ROS2/visualize_map.py) | Reads the SDF and publishes obstacle markers to RViz on /scenario5_obstacles. |
| [visualize_voronoi.py](ROS2/visualize_voronoi.py) | Reads the exported CSV files and publishes the Voronoi skeleton and planned route on /voronoi_skeleton and /planned_path. |
| [dijkstra_path_follower.py](ROS2/dijkstra_path_follower.py) | Tracks the precomputed route using TF robot pose and velocity commands on /diff_drive_controller/cmd_vel; stops on excessive deviation or goal arrival. |
| [check_path_clearance.py](ROS2/check_path_clearance.py) | Computes geometric clearance between reference path segments and SDF obstacles; checks a 0.22 m threshold. This is not a measurement of actual executed robot clearance. |
| [data/voronoi_edges.csv](ROS2/data/voronoi_edges.csv) | Voronoi graph data for ROS 2 visualization. |
| [data/dijkstra_path.csv](ROS2/data/dijkstra_path.csv) | Reference route for visualization and tracking. |
| [ROS2_Demo.txt](ROS2/ROS2_Demo.txt) | Original terminal-by-terminal simulation procedure. |

## 3. Running the simulation

The recorded setup uses ROS 2 Jazzy, Gazebo and the Roomba base packages from TARS Robotics.

1. Install and build the robot base workspace, then source ROS 2 and the workspace.
2. Place the SDF world at `~/Desktop/matlab_scenario5_native.sdf` and the ROS 2 scripts and data at `~/Desktop/voronoi_ros2_ready/`, or adapt the hard-coded paths to your installation.
3. Launch Gazebo with the SDF world and initialize the robot at (0.75, 0.75).
4. Publish the static world-to-odom transform and start the map and Voronoi visualization nodes.
5. Open RViz, verify TF and controller topics, then start the Dijkstra path follower.

See [ROS2_Demo.txt](ROS2/ROS2_Demo.txt) for the original commands. The route is computed offline in MATLAB; this demonstration does not implement online replanning or dynamic obstacle avoidance.

## 4. Simulation video

[Watch the Gazebo / ROS 2 simulation recording (.webm)](ROS2/Screencast%20from%202026-11-10%2017-37-57.webm)

If GitHub does not provide an inline preview, open the file and download the original recording.

## 5. Robot base code and attribution

The mobile robot base code was provided by TARS Robotics at UPV:

- [Seminario-2-ROS2-TARS-Robotics](https://github.com/ETM2097/Seminario-2-ROS2-TARS-Robotics)

The thesis contribution focuses on generalized Voronoi construction, Dijkstra planning, reconstruction of the geometric environment in Gazebo, and integration and tracking of precomputed trajectories in ROS 2. The robot base code is credited to TARS Robotics and is not presented as an original contribution of this thesis.

The upstream repository is not pinned to a specific commit. Exact compatibility and end-to-end reproduction on a clean installation have not been independently verified.
