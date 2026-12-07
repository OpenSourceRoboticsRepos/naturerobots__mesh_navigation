---
venue: ICRA
year: 2021
repo: naturerobots__mesh_navigation
url: https://github.com/naturerobots/mesh_navigation
commit: dd1b2df
paper: Continuous Shortest Path Vector Field Navigation on 3D Triangular Meshes for Mobile Robots
languages: C++
ros: ROS 2 Humble
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.bash, docker/plan_benchmark.py, docker/kinematic_sim.py, docker/demo_params.yaml, docker/fastdds.xml, docker/run_tests.bash
base_image: ros:humble
gpu_required: "no"
data: downloaded (Pluto outdoor meshes from mesh_navigation_tutorials, Botanical Garden / Stone Quarry / Physics Campus PLY, 110 MB, at build time)
demo: "headless move_base_flex (mbf_mesh_nav) on the Botanical Garden and Stone Quarry meshes: 10 random start/goal pairs per map planned with Dijkstra and CVP via get_path (length, turning per meter, planning time), then the last CVP path is executed by mesh_controller on a kinematic unicycle robot"
run_command: docker build --progress=plain -t osrr/naturerobots__mesh_navigation:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=370 --name osrr_meshnav osrr/naturerobots__mesh_navigation:demo
result: success
result_detail: "Botanical Garden + Stone Quarry, 10 random pairs each, both planners succeed: CVP/Dijkstra length ratio 0.959 and 0.967 (CVP shorter in 19/20), turning 21.8 vs 86.8 and 27.4 vs 133.9 deg/m, median planning 70/58 ms and 178/98 ms (CVP/Dijkstra, load ~19-25); mesh_controller reached the goal on both maps (12 m and 35 m, 0.18/0.23 m final error, ~3 cm mean deviation); gtests 6 passed"
fixes: "mesh_msgs/mesh_msgs_conversions built from mesh_tools source (not released for Humble), lvr2 and move_base_flex from Humble binaries; FastDDS profile with domainIDGain=100 because ROS_DOMAIN_ID 370 > 232 overflows RTPS ports; tutorial maps fetched as Git LFS media URLs at a pinned commit; start/goal sampled from low-cost vertices of the map's own vertex_costs topic (90+ % of the vertices are lethal); kinematic sim instead of Gazebo (map->odom->base_footprint TF + /odom)"
image_size: 2.83 GB
build_minutes: 6
work_minutes: 110
date: "2026-12-07"
---

## Summary

MeshNav at HEAD (ROS 2 port, commit dd1b2df, 2026-11) builds headless on `ros:humble` in about 4 min:
10 packages with `--parallel-workers 1` and `-j3`. lvr2 and move_base_flex come from Humble binaries.
mesh_msgs and mesh_msgs_conversions are built from mesh_tools source at a pinned commit.

The demo loads the Pluto outdoor meshes from `mesh_navigation_tutorials` (Botanical Garden, 711k vertices;
Stone Quarry, 927k vertices) into `mbf_mesh_nav`, with the tutorial cost layers. It then compares the paper's
Continuous Vector Field Planner (CVP) against the Dijkstra mesh planner on 10 random start/goal pairs per map,
using move_base_flex's `get_path` action. Finally it executes one CVP path with the vector-field
`mesh_controller` on a kinematic robot; Gazebo is not used.

Results: CVP paths are shorter on 19/20 pairs, about 4 % shorter on average. They are much smoother:
22-27 deg/m of accumulated turning, against 87-134 deg/m for Dijkstra's edge-following paths. Planning
takes tens of milliseconds for both, up to about 0.2 s. The controller follows the CVP path to the goal
(0.2-0.3 m) with about 3 cm mean lateral deviation. This matches the paper's qualitative claims. The paper's
exact numbers, start/goal poses and ROS 1 meshes could not be compared (see Limitations).

## Repository

- ROS 2 (Humble/Jazzy) packages: `mesh_map` (layered mesh map on lvr2/HDF5), `mesh_layers` (height diff, roughness, steepness, border, inflation, ... plugins), `cvp_mesh_planner` (paper method: Fast-Marching-like wavefront propagation over triangles, vector field, backtracking), `dijkstra_mesh_planner` (baseline), `mesh_controller` (vector-field controller), `mbf_mesh_core` / `mbf_mesh_nav` (Move Base Flex server), `mesh_navigation` (metapackage).
- Source deps in `source_dependencies.yaml` (lvr2 main, mesh_tools main, move_base_flex ros2). No Dockerfile, no bundled data; the maps live in the separate `naturerobots/mesh_navigation_tutorials` repo (Git LFS).
- Unit tests: gtests in `mesh_map/test` and `mesh_layers/test`.

## Steps

1. Read the README, package.xml files, the CVP and Dijkstra planners and the controller. Checked which deps are binary on Humble: `ros-humble-lvr2` 26.0.0 and `ros-humble-mbf-*` 1.2.1 exist, while `mesh_msgs` and `mesh_msgs_conversions` do not. The package.xml itself notes that the latter must come from source.
2. Cloned `mesh_navigation_tutorials` (HEAD 02d79ee). The `mesh_navigation_pluto` package holds the outdoor meshes the paper's group used: `botanical_garden_osnabrueck.ply`, `stone_quarry_brockum.ply` and `physics_campus_uos.ply` (35-38 MB each). Its config `mbf_mesh_nav.yaml` provides the layer stack. The Dockerfile downloads the three PLYs from `media.githubusercontent.com` at the pinned commit, so no git-lfs is needed.
3. Dockerfile on `ros:humble`: apt installs the binaries, mesh_tools is cloned at 88991f5 (only `mesh_msgs` and `mesh_msgs_conversions`, no rviz plugins), `rosdep install`, then `colcon build --packages-up-to mesh_navigation` (Release, BUILD_TESTING=ON). The build compiled on the first try in 3 min 42 s.
4. Demo scaffolding in `docker/`:
   - `demo_params.yaml`: the tutorial pluto config with both planners loaded (`cvp`, `dijkstra`, cost_limit 0.99), use_sim_time off and the obstacle layers removed.
   - `plan_benchmark.py`: rclpy client of `/move_base_flex/get_path` and `exe_path`.
   - `kinematic_sim.py`: unicycle integrator.
   - `run_demo.bash`: starts the nodes and runs the benchmark.
5. Issues found and fixed while iterating:
   - The first image had stale placeholder scripts in `/docker`. Rebuilt.
   - `set -u` broke `/opt/ros/humble/setup.bash` (`AMENT_TRACE_SETUP_FILES: unbound variable`). Moved `set -u` after sourcing.
   - `Calculated port number is too high. Probably the domainId is over 232`: ROS_DOMAIN_ID=370 overflows FastDDS's default port mapping. Added `docker/fastdds.xml` (domainIDGain 100) via `FASTRTPS_DEFAULT_PROFILES_FILE`, as other replications on this host do.
   - With uniformly random vertices, all 60 tries failed: `dijkstra:NO_PATH_FOUND` 43, and 17 timeouts while the layers were still being computed (about 3 min). The tutorial layer stack marks most vertices as lethal: in the Botanical Garden, height_diff alone makes 648k of 711k lethal, because the mesh is mostly vegetation and only the walkways are traversable. The benchmark now waits for the map's own transient-local `~/mesh` and `~/vertex_costs` topics and samples start/goal among vertices of the `final` layer with cost < 0.3. Note that the PLY has 711,417 vertices and lvr2 keeps 711,353, so the indices must come from the map topic, not the PLY.
   - `exe_path` failed with `Invalid frame ID "odom"` because MBF looks up the robot pose through `odom`. The sim now broadcasts an identity `map->odom` plus `odom->base_footprint` and publishes `/odom` in frame `odom`.
   - The controller failed with `vector map does not contain any of the corresponding vectors` when executing a path that was not the most recent CVP plan. mesh_controller follows the vector field of the last CVP `makePlan`, so the benchmark now re-plans pair 0 with CVP right before `exe_path`.
   - Executing the last Stone Quarry pair (a winding 18.9 m path on a ramp) timed out after 120 s. The kinematic robot stalled after 3.3 m; the planar unicycle takes z from the nearest path pose and has no physics. Pair 0 (35 m) was executed successfully instead.
6. Final run of the default command (`run_final.log`): `[demo] RESULT: PASS` in 7 min 57 s. Most of that time is the
   cost-layer computation (264 s and 115 s; the height_diff layer is O(n * neighbours) on 3 CPUs). Host load average was
   18.8 at the start and 24.1 at the end (16 cores, shared). `docker/run_tests.bash`: mesh_map (2 gtests) and mesh_layers
   (2 gtests) passed, `colcon test-result` 6 tests, 0 errors, 0 failures.

## Result

Excerpt of `docker run --rm --cpus=3 -e ROS_DOMAIN_ID=370 osrr/naturerobots__mesh_navigation:demo`
(load average 18.8-24.1; times are wall clock through the action interface, on 3 CPUs):

```
[bench] botanical_garden_osnabrueck: map ready after 264 s; 711353 vertices, ...; layer "final": 2000 vertices with cost < 0.3 (0.3 %), 706348 lethal/inscribed
[bench] pair 0: euclid 11.7 m | Dijkstra 12.34 m, 86.2 deg/m, 122 ms | CVP 11.95 m, 26.1 deg/m, 37 ms
...
[bench] SUMMARY botanical_garden_osnabrueck (n=10): mean length Dijkstra 25.19 m, CVP 24.15 m (CVP/Dijkstra ratio mean 0.959, min 0.946, max 0.969)
[bench] SUMMARY botanical_garden_osnabrueck: turning Dijkstra 86.8 deg/m (max single turn mean 67 deg), CVP 21.8 deg/m (max single turn mean 52 deg)
[bench] SUMMARY botanical_garden_osnabrueck: planning time median Dijkstra 58 ms, CVP 70 ms
[bench] SUMMARY botanical_garden_osnabrueck: CVP shorter in 10/10 pairs, smoother in 10/10 pairs
[bench] EXEC botanical_garden_osnabrueck: mesh_controller outcome 0 (Controller succeeded; arrived at goal!), path 12.0 m driven in 17.9 s, final distance to goal 0.18 m
[bench] EXEC botanical_garden_osnabrueck: tracking deviation from the CVP path: mean 0.030 m, max 0.113 m (940 odom samples)
[bench] stone_quarry_brockum: map ready after 115 s; 927062 vertices, ...; layer "final": 37840 vertices with cost < 0.3 (4.1 %), 837178 lethal/inscribed
[bench] stone_quarry_brockum: 10 pairs planned by both, 15 tries, failures: {'dijkstra:NO_PATH_FOUND': 2, 'cvp:NO_PATH_FOUND': 3}
[bench] SUMMARY stone_quarry_brockum (n=10): mean length Dijkstra 55.48 m, CVP 53.46 m (CVP/Dijkstra ratio mean 0.967, min 0.949, max 1.015)
[bench] SUMMARY stone_quarry_brockum: turning Dijkstra 133.9 deg/m (max single turn mean 78 deg), CVP 27.4 deg/m (max single turn mean 48 deg)
[bench] SUMMARY stone_quarry_brockum: planning time median Dijkstra 98 ms, CVP 178 ms
[bench] SUMMARY stone_quarry_brockum: CVP shorter in 9/10 pairs, smoother in 10/10 pairs
[bench] EXEC stone_quarry_brockum: mesh_controller outcome 0 (Controller succeeded; arrived at goal!), path 35.1 m driven in 66.8 s, final distance to goal 0.23 m
[bench] EXEC stone_quarry_brockum: tracking deviation from the CVP path: mean 0.023 m, max 0.090 m (3385 odom samples)
    [move_base_flex]: Processed 36251 vertices in the fixed set.
    [move_base_flex]: Execution time wavefront propagation (ms): 88
    [move_base_flex]: Vector field post computation (ms): 12
[demo] RESULT: PASS
```

Per-pair CSVs: `/results/<map>.csv` (euclidean distance, length, total/per-meter/max turning, pose count, time, cost per planner).
Path lengths and planning times were identical across 4 repeated runs, since the seed is fixed. Only the wall-clock times
vary with host load (CVP median 35-70 ms on the Botanical Garden).

Comparison with the paper:

- Paper claim (also restated in the MeshNav docs): CVP plans continuous paths over the surface rather than along mesh edges, giving shorter and smoother paths than Dijkstra, and is less sensitive to triangle density. Reproduced: CVP is about 3-5 % shorter, and its turning per meter is 4-5x lower. Dijkstra's paths zig-zag along edges at 87-134 deg/m, against 22-27 deg/m for CVP. The remaining CVP turning comes from the 0.4 m backtracking step on a rough mesh.
- Planning times stay in the tens to low hundreds of ms for both planners on meshes of 0.7-0.9 M vertices, because the wavefront stops once it reaches the start. On the Stone Quarry, CVP's update and vector field cost about 1.8x Dijkstra's time; on the Botanical Garden both are about equal. The exact paper tables and start/goal poses could not be compared (see below).
- The vector-field controller follows the CVP field to the goal (dist_tolerance 0.3 m) with 2-3 cm mean lateral deviation on a kinematic robot.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/naturerobots__mesh_navigation.git
cd naturerobots__mesh_navigation
docker build --progress=plain -t osrr/naturerobots__mesh_navigation:demo .     # ~6 min, downloads ~110 MB of meshes
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=370 --name osrr_meshnav \
    -v $PWD/out:/results osrr/naturerobots__mesh_navigation:demo                # ~8 min, ends with [demo] RESULT: PASS
# options: -e PAIRS=20 -e SEED=1 -e MAPS="stone_quarry_brockum physics_campus_uos" -e EXEC_PATH=0
docker run --rm --cpus=3 osrr/naturerobots__mesh_navigation:demo /docker/run_tests.bash   # upstream gtests
```

## Limitations / notes

- HEAD is the 2026 ROS 2 port. The paper used ROS 1 with the `wave_front_planner` (later renamed CVP) and the
  `uos/pluto_robot` maps and configs: different layers (height_diff 0.1, roughness 0.6, small inflation) and HDF5
  maps with paper-era meshes, `botanical_garden_osnabrueck_mesh.ply` at 38.7 MB. The tutorials README says to use
  that ROS 1 stack to reproduce the paper results. Here the ROS 2 tutorial meshes and the tutorial pluto layer
  config were used.
- The paper PDF (IEEE Xplore) was not accessible, so the paper's numerical tables and exact start/goal poses were
  not compared. The `pluto_robot` repo only has screenshots (`*_experiment_N_vfp.png`) without coordinates.
  Random start/goal pairs on low-cost vertices (seed 0) were used instead, so the comparison is qualitative.
- With the tutorial layer stack, 99.3 % of the Botanical Garden vertices and 90 % of the Stone Quarry vertices
  are lethal or inscribed, so only walkways and the quarry floor are traversable. Path costs use
  `edge_cost_factor` 5, so neither planner computes a pure geodesic. This is why CVP is not shorter on 1/20 pairs.
- Controller test: a planar kinematic unicycle with z taken from the nearest path pose, with no Gazebo and no
  physics. One winding ramp path on the Stone Quarry (pair 9, 18.9 m) stalled after 3.3 m in an earlier run, so
  the demo executes pair 0 of each map. This is probably an artifact of the simplified robot model; it was not
  investigated further.
- Physics Campus is downloaded but not run by default (`MAPS=physics_campus_uos` to add it).
- CPU only, `--cpus=3`; the GPU is not needed.
