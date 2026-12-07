#!/bin/bash
# Headless CVP vs. Dijkstra benchmark on the Pluto outdoor meshes.
# Env: MAPS (space separated, default "botanical_garden_osnabrueck stone_quarry_brockum"),
#      PAIRS (default 10), SEED (0), EXEC_PATH (1: re-plan pair 0 with CVP and follow it with mesh_controller),
#      OUT (results dir, default /results)
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
source /ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
MAPS=${MAPS:-"botanical_garden_osnabrueck stone_quarry_brockum"}
PAIRS=${PAIRS:-10}
SEED=${SEED:-0}
EXEC_PATH=${EXEC_PATH:-1}
OUT=${OUT:-/results}
mkdir -p "$OUT"
echo "[demo] ROS_DOMAIN_ID=$ROS_DOMAIN_ID maps: $MAPS, pairs/map: $PAIRS, seed: $SEED"

status=0
for MAP in $MAPS; do
  MESH=/maps/$MAP.ply
  [ -f "$MESH" ] || { echo "[demo] missing $MESH"; status=1; continue; }
  rm -f /tmp/$MAP.h5
  python3 /docker/kinematic_sim.py --ros-args -p stamped_cmd_vel:=${STAMPED_CMD_VEL:-true} > "$OUT/${MAP}_sim.log" 2>&1 &
  SIM=$!
  t0=$(date +%s)
  /ws/install/mbf_mesh_nav/lib/mbf_mesh_nav/mbf_mesh_nav --ros-args -r __node:=move_base_flex \
      -r /move_base_flex/cmd_vel:=/cmd_vel \
      --params-file /docker/demo_params.yaml \
      -p mesh_map.mesh_file:=$MESH -p mesh_map.mesh_working_file:=/tmp/$MAP.h5 \
      > "$OUT/${MAP}_mbf.log" 2>&1 &
  MBF=$!
  # wait for the map + layers to be ready (get_path server comes up after map loading)
  for i in $(seq 1 600); do
    if ros2 action list 2>/dev/null | grep -q /move_base_flex/get_path; then break; fi
    kill -0 $MBF 2>/dev/null || break
    sleep 1
  done
  echo "[demo] $MAP: move_base_flex action servers up after $(( $(date +%s) - t0 )) s; waiting for the map layers"
  EXTRA=""; [ "$EXEC_PATH" = "1" ] && EXTRA="--exec_path"
  python3 /docker/plan_benchmark.py --mesh "$MESH" --name "$MAP" --pairs "$PAIRS" --seed "$SEED" \
      --csv "$OUT/${MAP}.csv" $EXTRA
  rc=$?
  [ $rc -ne 0 ] && status=1
  echo "[demo] $MAP: CVP planner internals (from move_base_flex log):"
  tr '\r' '\n' < "$OUT/${MAP}_mbf.log" | grep -E "Processed|wavefront propagation \(ms\)|Vector field post|Path length" | tail -5 | sed 's/^/    /'
  kill $MBF $SIM 2>/dev/null; wait $MBF $SIM 2>/dev/null
done

if [ $status -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $status
