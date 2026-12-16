# CLAUDE.md

## What this is

Swarm-Formation (Quan, Yin, Xu, Gao, "Distributed Swarm Trajectory Optimization for Formation Flight in Dense
Environments", ICRA 2022, arXiv 2109.07682), ZJU FAST Lab. Distributed quadrotor-swarm planner built on EGO-Swarm:
each drone optimises its own MINCO trajectory (spatial-temporal, LBFGS-Lite) with a joint cost of obstacle
avoidance, swarm avoidance, dynamic feasibility, time and a **formation similarity** term
`f = ||L^ - L^_des||_F^2` between symmetric normalised graph Laplacians (squared-distance edge weights), which is
invariant to translation, rotation and scale of the formation. Drones share trajectories over a broadcast topic.
ROS 1 (catkin, C++); tested upstream on Melodic/Noetic.

## Layout (`src/`, a catkin source space)

- `planner/plan_manage` - package `ego_planner`: `ego_planner_node` (FSM `ego_replan_fsm.cpp`, planner manager),
  `traj_server`; `launch/normal_hexagon.launch` (7 drones in a regular hexagon through a random forest, 52 m),
  `run_in_sim.launch` (per drone: planner + traj server + simulator), `advanced_param.xml`, `simulator.xml`,
  `rviz.launch`; `config/normal_hexagon.yaml` (weights, `formation_type: 1`, global-goal relative positions).
- `planner/swarm_graph` - the graph-Laplacian formation metric and its gradient (`swarm_graph.cpp`).
- `planner/traj_opt` - `poly_traj_optimizer` (MINCO + penalties; desired hexagon in `setDesiredFormation`),
  `lbfgs.hpp`. `planner/plan_env` (grid map from simulated depth/cloud), `path_searching` (A*), `traj_utils`,
  `swarm_bridge` (UDP/topic trajectory bridge).
- `uav_simulator/` - `map_generator` (`random_forest`: cylinders + rings, global cloud on
  `/map_generator/global_cloud`), `local_sensing` (`pcl_render_node`), `fake_drone` (`poscmd_2_odom`, ideal
  tracking used by the launch files), `so3_*` (full dynamics, commented out), `mockamap`.
- `Utils/` - `quadrotor_msgs`, `odom_visualization`, `rviz_plugins`, `uav_utils`, `pose_utils`.
- `src/CMakeLists.txt` is a symlink to `/opt/ros/melodic/.../toplevel.cmake` (broken on Noetic; remove it and let
  `catkin_make` recreate it).

## Build / run (upstream)

```bash
catkin_make -j1 && source devel/setup.bash
roslaunch ego_planner rviz.launch                # terminal 1
roslaunch ego_planner normal_hexagon.launch      # terminal 2, then "2D Nav Goal" in rviz
```
`flight_type` (in `run_in_sim.launch`): 3 = rviz goal for the formation centre (`/move_base_simple/goal`),
2 = preset waypoints, started by a `geometry_msgs/PoseStamped` on `/traj_start_trigger`.
Topics per drone i: `/drone_i_visual_slam/odom`, `/drone_i_planning/{trajectory,pos_cmd,start,finish}`.

## Docker (replication)

- Upstream `Dockerfile` (`osrf/ros:noetic-desktop-full`, `catkin_make`, `CMD roscore`) builds fine but only gives an
  interactive shell for the rviz workflow (`Makefile` targets `docker_build` / `docker_run`). Left untouched.
- `docker/Dockerfile.demo` - same base, copies `src/`, removes the Melodic symlink, `catkin_make -j3` (Release),
  non-root user `swarm`, `CMD /ws/docker/demo/run_demo.bash`. CPU only.
- `docker/demo/demo_hexagon.launch` - headless copy of `normal_hexagon.launch` (same starts/goals/map params) with
  args `seed`, `obs_num`, `circle_num`, `max_vel`; includes `run_in_sim_preset.launch` (copy of `run_in_sim.launch`
  with `flight_type` default 2 and `max_vel` as args).
- `docker/demo/formation_monitor.py` - waits for the map and all odometry, publishes the start trigger, samples at
  20 Hz and reports success (all 7 drones within 1 m of goal, no obstacle point closer than 0.1 m, no drone pair
  closer than 0.3 m), mean `e_sim` (Eq. 4) and mean `e_dist` (Eq. 37, Umeyama Sim(3) alignment to the desired
  hexagon, sum of per-drone residual norms) as in Table I. Writes `<label>.json` to `$DEMO_OUT_DIR`.
- `docker/demo/run_demo.bash` - loops `DEMO_DENSITIES` (`name:obs_num:circle_num`, default `default:60:20`) x
  `DEMO_SEEDS` (default `1`), `DEMO_MAX_VEL` (1.5), `DEMO_TIMEOUT` (240 s); prints per-trial lines, a per-density
  summary and `[demo] RESULT: PASS|FAIL` (PASS = every density has at least one successful trial).

```bash
docker build -f docker/Dockerfile.demo -t swarm-formation:demo .
docker run --rm swarm-formation:demo
docker run --rm -e DEMO_MAX_VEL=0.5 -e DEMO_TIMEOUT=400 -e DEMO_SEEDS="1 2 3 4" \
  -e DEMO_DENSITIES="sparse:30:10 medium:60:20 dense:90:30" swarm-formation:demo
```
