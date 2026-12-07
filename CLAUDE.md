# CLAUDE.md

## What this is

Mesh Navigation (MeshNav): ROS 2 (Humble/Jazzy) navigation stack for mobile robots on 2D manifolds
represented as 3D triangle meshes. It contains the planner of the ICRA 2021 paper
"Continuous Shortest Path Vector Field Navigation on 3D Triangular Meshes for Mobile Robots"
(Puetz et al.): the Continuous Vector Field Planner (CVP), a Fast-Marching-like wavefront
propagation over the mesh surface that yields a geodesic distance field plus a vector field that
the `mesh_controller` follows. The repo HEAD (2026) is the ROS 2 port; the paper used ROS 1.

## Packages

- `mesh_map/` - layered mesh map (loads PLY/HDF5 via lvr2, manages layer plugins in a dependency graph, vertex costs, edge weights `edge_length + edge_cost_factor * cost`, face search, vector-field helpers).
- `mesh_layers/` - cost layer plugins: HeightDiff, Roughness, Steepness, Ridge, Clearance, Border, Inflation, Obstacle, Avg/Max combination.
- `cvp_mesh_planner/` - CVP (paper method): `waveFrontPropagation()` in `src/cvp_mesh_planner.cpp`, vector field + backtracking with `step_width`.
- `dijkstra_mesh_planner/` - baseline: Dijkstra over mesh edges (vertex path).
- `mesh_controller/` - vector-field-following controller (`computeVelocityCommands`).
- `mbf_mesh_core/`, `mbf_mesh_nav/` - Move Base Flex integration (`mbf_mesh_nav` node: get_path / exe_path / recovery / move_base actions).
- `mesh_navigation/` - metapackage.

## Build

Source deps (`source_dependencies.yaml`): lvr2, mesh_tools, move_base_flex. On Humble, lvr2 and
MBF exist as binaries (`ros-humble-lvr2`, `ros-humble-mbf-*`); `mesh_msgs`/`mesh_msgs_conversions`
(mesh_tools) must be built from source.

```bash
colcon build --packages-up-to mesh_navigation --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## Run

`mbf_mesh_nav` node named `move_base_flex`, parameters as in
`mesh_navigation_tutorials/*/config/mbf_mesh_nav.yaml`; `mesh_map.mesh_file` (PLY or HDF5) and
`mesh_map.mesh_working_file` (HDF5, costs cache). Planners are called via the
`/move_base_flex/get_path` action (`planner` = plugin name from `planners:`).

## Docker (replication)

- `Dockerfile` (root): `ros:humble` + binary lvr2/MBF + mesh_tools msgs from a pinned commit; builds
  the workspace in `/ws`; downloads the Pluto outdoor meshes (Botanical Garden, Stone Quarry,
  Physics Campus) from `naturerobots/mesh_navigation_tutorials` (pinned commit) into `/maps`.
- `docker/run_demo.bash` (default CMD): for each map, starts `mbf_mesh_nav` with
  `docker/demo_params.yaml` (both planners `cvp` and `dijkstra`, tutorial cost layers),
  `docker/plan_benchmark.py` samples random start/goal vertex pairs, plans with both planners and
  reports length, turning (deg/m) and planning time; then it executes the first CVP path with the
  `mesh_controller` on `docker/kinematic_sim.py` (unicycle integrator broadcasting TF/odom; no
  Gazebo). Ends with `[demo] RESULT: PASS|FAIL`. Env: `MAPS`, `PAIRS`, `SEED`, `EXEC_PATH`.
- `docker/run_tests.bash`: upstream gtests of mesh_map / mesh_layers.

```bash
docker build --progress=plain -t osrr/naturerobots__mesh_navigation:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=370 osrr/naturerobots__mesh_navigation:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/naturerobots__mesh_navigation:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/naturerobots__mesh_navigation:demo osrr/naturerobots__mesh_navigation:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
