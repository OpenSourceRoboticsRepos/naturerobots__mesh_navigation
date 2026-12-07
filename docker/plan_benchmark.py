#!/usr/bin/env python3
"""CVP vs. Dijkstra benchmark through move_base_flex's get_path action.

Samples random start/goal vertex pairs on the loaded mesh (PLY parsed with numpy),
plans each pair with both planners, and reports path length, smoothness
(accumulated turning angle) and wall-clock planning time. Optionally executes the
re-planned pair-0 CVP path with the mesh_controller (vector-field following) on a kinematic
robot (docker/kinematic_sim.py) and reports the final distance to the goal.

Writes a CSV and prints a summary; exit code 0 iff the run is consistent.
"""
import argparse
import csv
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mbf_msgs.action import GetPath, ExePath
from nav_msgs.msg import Odometry, Path
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from mesh_msgs.msg import MeshGeometryStamped, MeshVertexCostsStamped

OUTCOME = {v: k for k, v in vars(GetPath.Result).items() if k.isupper() and isinstance(v, int)}


def path_metrics(poses):
    p = np.array([[q.pose.position.x, q.pose.position.y, q.pose.position.z] for q in poses])
    if len(p) < 2:
        return 0.0, 0.0, 0.0, len(p)
    d = np.diff(p, axis=0)
    seg = np.linalg.norm(d, axis=1)
    length = float(seg.sum())
    d = d[seg > 1e-4]
    d = d / np.linalg.norm(d, axis=1, keepdims=True)
    if len(d) < 2:
        return length, 0.0, 0.0, len(p)
    ang = np.degrees(np.arccos(np.clip((d[:-1] * d[1:]).sum(1), -1, 1)))
    return length, float(ang.sum()), float(ang.max()), len(p)


class Bench(Node):
    def __init__(self):
        super().__init__('mesh_nav_benchmark')
        self.gp = ActionClient(self, GetPath, '/move_base_flex/get_path')
        self.ep = ActionClient(self, ExePath, '/move_base_flex/exe_path')
        self.path_pub = self.create_publisher(Path, '/benchmark/current_path', 1)
        self.mesh = None
        self.costs = {}
        qos = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(MeshGeometryStamped, '/move_base_flex/mesh', self.on_mesh, qos)
        self.create_subscription(MeshVertexCostsStamped, '/move_base_flex/vertex_costs', self.on_costs, qos)

        self.track = []
        self.create_subscription(Odometry, '/odom', lambda m: self.track.append(
            (m.pose.pose.position.x, m.pose.pose.position.y)), 50)

    def on_mesh(self, m):
        self.mesh = np.array([(p.x, p.y, p.z) for p in m.mesh_geometry.vertices])

    def on_costs(self, m):
        self.costs[m.type] = np.array(m.mesh_vertex_costs.costs, dtype=np.float32)

    def wait(self, fut, timeout):
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result() if fut.done() else None

    def get_path(self, planner, s, g, timeout=120.0):
        goal = GetPath.Goal()
        goal.use_start_pose = True
        goal.planner = planner
        goal.tolerance = 0.2
        for ps, xyz in ((goal.start_pose, s), (goal.target_pose, g)):
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, xyz)
            ps.pose.orientation.w = 1.0
        t0 = time.perf_counter()
        h = self.wait(self.gp.send_goal_async(goal), 10.0)
        if h is None or not h.accepted:
            return None, 0.0
        r = self.wait(h.get_result_async(), timeout)
        return (r.result if r else None), (time.perf_counter() - t0) * 1000.0

    def exe_path(self, path, timeout):
        goal = ExePath.Goal()
        goal.path = path
        goal.controller = 'mesh_controller'
        goal.dist_tolerance = 0.3
        goal.angle_tolerance = 3.2
        goal.tolerance_from_action = True
        if not self.ep.wait_for_server(timeout_sec=60):
            print('[bench] exe_path action server not available')
            return None
        t0 = time.perf_counter()
        h = self.wait(self.ep.send_goal_async(goal), 30.0)
        if h is None or not h.accepted:
            print(f'[bench] exe_path goal {"not answered" if h is None else "rejected"} after {time.perf_counter()-t0:.1f} s')
            return None
        r = self.wait(h.get_result_async(), timeout)
        if r is None:
            T = np.array(self.track) if self.track else np.zeros((0, 2))
            drove = float(np.linalg.norm(np.diff(T, axis=0), axis=1).sum()) if len(T) > 1 else 0.0
            last = T[-1] if len(T) else None
            g = path.poses[-1].pose.position
            print(f'[bench] exe_path result timeout after {time.perf_counter()-t0:.1f} s; robot drove {drove:.1f} m, '
                  f'last xy {last}, goal xy ({g.x:.2f}, {g.y:.2f}); cancelling')
            self.wait(h.cancel_goal_async(), 10.0)
        return r.result if r else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mesh', default='')  # unused (vertices come from the map topic)
    ap.add_argument('--name', default='map')
    ap.add_argument('--pairs', type=int, default=10)
    ap.add_argument('--max_tries', type=int, default=60)
    ap.add_argument('--min_dist', type=float, default=10.0)
    ap.add_argument('--max_dist', type=float, default=60.0)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--csv', default='/tmp/benchmark.csv')
    ap.add_argument('--exec_path', action='store_true')
    ap.add_argument('--layer', default='final')
    ap.add_argument('--max_cost', type=float, default=0.3)
    a = ap.parse_args()

    rng = np.random.default_rng(a.seed)
    rclpy.init()
    n = Bench()
    if not n.gp.wait_for_server(timeout_sec=600):
        print('[bench] get_path action server not available'); return 2
    # the map publishes its geometry and the layer costs (transient local) once all layers are computed
    t0 = time.time()
    while (n.mesh is None or a.layer not in n.costs) and time.time() - t0 < 1200:
        rclpy.spin_once(n, timeout_sec=1.0)
    if n.mesh is None or a.layer not in n.costs:
        print(f'[bench] mesh / "{a.layer}" costs not received'); return 2
    V, C = n.mesh, n.costs[a.layer]
    free = np.flatnonzero(np.isfinite(C) & (C < a.max_cost))
    print(f'[bench] {a.name}: map ready after {time.time()-t0:.0f} s; {len(V)} vertices, '
          f'bbox {np.round(V.min(0),1)} .. {np.round(V.max(0),1)}; layer "{a.layer}": '
          f'{len(free)} vertices with cost < {a.max_cost} ({100*len(free)/len(V):.1f} %), '
          f'{int((~np.isfinite(C) | (C >= 1.0)).sum())} lethal/inscribed', flush=True)

    rows, tries, fails = [], 0, {}
    first_pair = None
    while len(rows) < a.pairs and tries < a.max_tries:
        i, j = free[rng.integers(len(free), size=2)]
        dist = np.linalg.norm(V[i] - V[j])
        if not (a.min_dist <= dist <= a.max_dist):
            continue
        tries += 1
        res = {}
        for pl in ('dijkstra', 'cvp'):
            r, ms = n.get_path(pl, V[i], V[j])
            res[pl] = (r, ms)
            if r is None or r.outcome != 0:
                key = f'{pl}:{OUTCOME.get(r.outcome, r.outcome) if r else "TIMEOUT"}'
                fails[key] = fails.get(key, 0) + 1
                break
        if any(r is None or r.outcome != 0 for r, _ in res.values()) or len(res) < 2:
            continue
        row = {'map': a.name, 'pair': len(rows), 'euclid_m': round(float(dist), 3)}
        for pl in ('dijkstra', 'cvp'):
            r, ms = res[pl]
            L, turn, maxturn, npos = path_metrics(r.path.poses)
            row.update({f'{pl}_len_m': round(L, 3), f'{pl}_turn_deg': round(turn, 1),
                        f'{pl}_turn_deg_per_m': round(turn / max(L, 1e-6), 2),
                        f'{pl}_maxturn_deg': round(maxturn, 1), f'{pl}_poses': npos,
                        f'{pl}_ms': round(ms, 1), f'{pl}_cost': round(r.cost, 3)})
        rows.append(row)
        if first_pair is None:
            first_pair = (V[i], V[j])
        print('[bench] pair {pair}: euclid {euclid_m:.1f} m | Dijkstra {dijkstra_len_m:.2f} m, '
              '{dijkstra_turn_deg_per_m:.1f} deg/m, {dijkstra_ms:.0f} ms | CVP {cvp_len_m:.2f} m, '
              '{cvp_turn_deg_per_m:.1f} deg/m, {cvp_ms:.0f} ms'.format(**row), flush=True)

    print(f'[bench] {a.name}: {len(rows)} pairs planned by both, {tries} tries, failures: {fails}', flush=True)
    ok = len(rows) > 0
    if rows:
        with open(a.csv, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader(); w.writerows(rows)
        def m(k): return float(np.mean([r[k] for r in rows]))
        def med(k): return float(np.median([r[k] for r in rows]))
        ratio = np.array([r['cvp_len_m'] / r['dijkstra_len_m'] for r in rows])
        print(f'[bench] SUMMARY {a.name} (n={len(rows)}): mean length Dijkstra {m("dijkstra_len_m"):.2f} m, '
              f'CVP {m("cvp_len_m"):.2f} m (CVP/Dijkstra ratio mean {ratio.mean():.3f}, min {ratio.min():.3f}, max {ratio.max():.3f})')
        print(f'[bench] SUMMARY {a.name}: turning Dijkstra {m("dijkstra_turn_deg_per_m"):.1f} deg/m '
              f'(max single turn mean {m("dijkstra_maxturn_deg"):.0f} deg), CVP {m("cvp_turn_deg_per_m"):.1f} deg/m '
              f'(max single turn mean {m("cvp_maxturn_deg"):.0f} deg)')
        print(f'[bench] SUMMARY {a.name}: planning time median Dijkstra {med("dijkstra_ms"):.0f} ms, CVP {med("cvp_ms"):.0f} ms')
        shorter = int((ratio < 1.0).sum())
        smoother = sum(r['cvp_turn_deg_per_m'] < r['dijkstra_turn_deg_per_m'] for r in rows)
        print(f'[bench] SUMMARY {a.name}: CVP shorter in {shorter}/{len(rows)} pairs, smoother in {smoother}/{len(rows)} pairs')

    last_cvp = None
    if a.exec_path and first_pair is not None:
        # mesh_controller follows the vector field of the most recent CVP plan -> re-plan pair 0 with CVP
        r, _ = n.get_path('cvp', *first_pair)
        last_cvp = r.path if r is not None and r.outcome == 0 else None
        if last_cvp is None:
            print('[bench] EXEC: re-planning pair 0 with CVP failed'); ok = False
    if last_cvp is not None:
        # move the kinematic robot to the start of the last CVP path, then follow its vector field
        n.path_pub.publish(last_cvp)
        time.sleep(1.0)
        g = last_cvp.poses[-1].pose.position
        L = path_metrics(last_cvp.poses)[0]
        n.track = []
        t0 = time.perf_counter()
        r = n.exe_path(last_cvp, timeout=max(120.0, 6 * L))
        dt = time.perf_counter() - t0
        if r is None:
            print('[bench] EXEC: exe_path timed out / rejected'); ok = False
        else:
            fp = r.final_pose.pose.position
            err = math.dist((fp.x, fp.y, fp.z), (g.x, g.y, g.z))
            print(f'[bench] EXEC {a.name}: mesh_controller outcome {r.outcome} ({r.message}), '
                  f'path {L:.1f} m driven in {dt:.1f} s, final distance to goal {err:.2f} m, dist_to_goal reported {r.dist_to_goal:.2f}')
            # lateral deviation of the driven xy track from the densified planned path
            P = np.array([[q.pose.position.x, q.pose.position.y] for q in last_cvp.poses])
            dense = np.concatenate([np.linspace(P[k], P[k + 1], 20, endpoint=False) for k in range(len(P) - 1)] + [P[-1:]])
            T = np.array(n.track[5:]) if len(n.track) > 5 else np.zeros((0, 2))
            if len(T):
                dev = np.min(np.linalg.norm(T[:, None, :] - dense[None, ::2, :], axis=2), axis=1)
                print(f'[bench] EXEC {a.name}: tracking deviation from the CVP path: mean {dev.mean():.3f} m, max {dev.max():.3f} m ({len(T)} odom samples)')
            ok = ok and r.outcome == 0
    n.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
