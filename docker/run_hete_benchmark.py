#!/usr/bin/env python
"""Headless benchmark of the heteTORO (IROS 2023) planners on the bundled heterogeneous instances.

Methods (paper names -> code):
  TBM / RBM    : TRLB.Bi_Directional_Search_Tree_Planner(primitive_plan='TBM'|'RBM')  (unweighted)
  ETBM / ERBM  : Vertex_Weighted_TRLB...Planner (weighted TBM / RBM, weights = HeCP ('coll') or HeTI ('effort'))
  MCTS         : Python_MCTS.Py_MCTS(heuristic=0, UCB 0.3, collision_check='bv')    (as in run_experiments.run_tests)
  EMCTS        : PP objective: Python_MCTS heuristic=2 (weight in the exploration term);
                 TI objective: Modified_Rewards_Python_MCTS (reward = sum of HeTI weights at goal)
Every instance runs in a forked child process (killed at the timeout); at most --jobs children at a time.
Each returned plan is replayed: picks must match the current pose, placements must stay inside the
1000x1000 workspace and not overlap any other object (shapely polygons, as in the planners), and every
object must end at its goal. Reports success, plan length / n, cost (PP: #actions; TI: sum of HeTI weights
of moved objects) and computation time.
"""
import argparse
import copy
import csv
import math
import multiprocessing as mp
import os
import random
import sys
import time
import traceback

import numpy as np
from shapely.geometry import Polygon, box

from tools.util import get_arrangements, poly_stick, poly_disc
from tools.general_objects import get_poly

W = H = 1000

LABELS = {'RAND': 'random_general', 'SQ': 'Klotski_blocks_2large'}


def poly_of(pose):
    if pose[3] == 'cuboid':
        pts = poly_stick([pose[0], pose[1]], pose[2], pose[4], pose[5])
    elif pose[3] == 'disc':
        pts = poly_disc([pose[0], pose[1]], pose[2], pose[4], pose[5])
    else:
        pts = get_poly(pose)
    return Polygon([tuple(p) for p in pts]).buffer(0)


def validate(start, goal, actions, tol_area=1.0, tol_pos=1e-3):
    cur = {k: list(v[:3]) for k, v in start.items()}
    shape = {k: v[3:6] for k, v in start.items()}
    ws = box(-1e-6, -1e-6, W + 1e-6, H + 1e-6)

    def P(k, xyz):
        return poly_of(list(xyz) + list(shape[k]))
    polys = {k: P(k, cur[k]) for k in cur}
    for i, (obj, frm, to) in enumerate(actions):
        if any(abs(a - b) > tol_pos for a, b in zip(frm[:2], cur[obj][:2])):
            return 'action %d: pick of obj %d does not match its pose' % (i, obj)
        p = P(obj, to[:3])
        if p.difference(ws).area > tol_area:
            return 'action %d: obj %d placed outside the workspace (%.1f)' % (i, obj, p.difference(ws).area)
        for k, q in polys.items():
            if k != obj and p.intersects(q):
                a = p.intersection(q).area
                if a > tol_area:
                    return 'action %d: obj %d overlaps obj %d (area %.1f)' % (i, obj, k, a)
        cur[obj] = list(to[:3])
        polys[obj] = p
    for k in cur:
        if any(abs(a - b) > tol_pos for a, b in zip(cur[k][:2], goal[k][:2])):
            return 'obj %d not at goal at the end' % k
    return None


def solve(method, start, goal, density, objective):
    if method in ('TBM', 'RBM'):
        from TRLB.Bi_Directional_Search_Tree_Optimization_Planner import Bi_Directional_Search_Tree_Planner as P
        return P(start, goal, H, W, density, primitive_plan=method)
    if method in ('ETBM', 'ERBM'):
        from Vertex_Weighted_TRLB.Bi_Directional_Search_Tree_Optimization_Planner import \
            Bi_Directional_Search_Tree_Planner as P
        return P(start, goal, H, W, density, primitive_plan=method[1:])
    kw = dict(UCB_scalar=0.3, collision_check='bv', fineness=20, max_depth=4, buffer_strategy='naive',
              interval_size=1)
    if method == 'MCTS':
        from Python_MCTS.MCTS import Py_MCTS
        return Py_MCTS(start, goal, 0, W, H, heuristic=0, **kw)
    if method == 'EMCTS':
        if objective == 'PP':
            from Python_MCTS.MCTS import Py_MCTS
            return Py_MCTS(start, goal, 0, W, H, heuristic=2, **kw)
        from Modified_Rewards_Python_MCTS.MCTS import Py_MCTS
        return Py_MCTS(start, goal, 0, W, H, heuristic=0, **kw)
    raise ValueError(method)


def child(conn, method, label, n, density, iid, objective, seed):
    try:
        random.seed(seed)
        np.random.seed(seed)
        devnull = open(os.devnull, 'w')
        old = sys.stdout
        sys.stdout = devnull  # the upstream code prints a lot (weights, AABBs, ...)
        flag = 'coll' if objective == 'PP' else 'effort'
        start, goal = get_arrangements(n, label, density, instances_choice=iid, descending_by_size=True, flag=flag)
        ref_start = copy.deepcopy(start)
        ref_goal = copy.deepcopy(goal)
        t0 = time.time()
        planner = solve(method, start, goal, density, objective)
        dt = time.time() - t0
        sys.stdout = old
        actions = [(a[0], tuple(a[1]), tuple(a[2])) for a in planner.action_list]
        if not actions:
            conn.send(dict(status='nosolution', time=dt))
            return
        err = validate(ref_start, ref_goal, actions)
        cost = len(actions) if objective == 'PP' else sum(ref_start[a[0]][6] for a in actions)
        conn.send(dict(status='invalid' if err else 'ok', err=err, time=dt, actions=len(actions), cost=cost))
    except Exception:
        conn.send(dict(status='error', err=traceback.format_exc()[-600:]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', action='append', default=None,
                    help='SCEN:density:n:objective, e.g. RAND:0.4:20:PP (repeatable)')
    ap.add_argument('--methods', default='TBM,ETBM,RBM,ERBM,MCTS,EMCTS')
    ap.add_argument('--instances', type=int, default=3)
    ap.add_argument('--first', type=int, default=0)
    ap.add_argument('--timeout', type=float, default=60)
    ap.add_argument('--jobs', type=int, default=3)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--out', default='/tmp/hete_results')
    a = ap.parse_args()
    scen = a.scenario or ['RAND:0.4:20:PP', 'SQ:0.4:20:PP']
    methods = a.methods.split(',')

    tasks = []
    for s in scen:
        sc, d, n, obj = s.split(':')
        for m in methods:
            for iid in range(a.first, a.first + a.instances):
                tasks.append((sc, float(d), int(n), obj, m, iid))

    ctx = mp.get_context('fork')
    results = {}
    running = []
    pending = list(tasks)
    while pending or running:
        while pending and len(running) < a.jobs:
            t = pending.pop(0)
            sc, d, n, obj, m, iid = t
            r, w = ctx.Pipe(False)
            p = ctx.Process(target=child, args=(w, m, LABELS[sc], n, d, iid, obj, a.seed * 1000 + iid))
            p.start()
            w.close()
            running.append((t, p, r, time.time()))
        time.sleep(0.05)
        still = []
        for t, p, r, t0 in running:
            if r.poll():
                try:
                    res = r.recv()
                except EOFError:
                    res = dict(status='error', err='child died')
                p.join()
            elif not p.is_alive():
                res = dict(status='error', err='child exited with code %s' % p.exitcode)
            elif time.time() - t0 > a.timeout:
                p.kill()
                p.join()
                res = dict(status='timeout')
            else:
                still.append((t, p, r, t0))
                continue
            results[t] = res
            sc, d, n, obj, m, iid = t
            extra = ''
            if res['status'] in ('ok', 'invalid'):
                extra = 'actions %d (%.2f x n) cost %.1f time %.2fs' % (res['actions'], res['actions'] / n,
                                                                         res['cost'], res['time'])
            if res.get('err'):
                extra += ' ' + res['err'].strip().splitlines()[-1]
            print('[run] %s rho=%.2f n=%d %s %-5s inst %d: %s %s' % (sc, d, n, obj, m, iid, res['status'], extra),
                  flush=True)
        running = still

    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'results.csv'), 'w') as f:
        wr = csv.writer(f)
        wr.writerow(['scenario', 'density', 'n', 'objective', 'method', 'instance', 'status', 'actions', 'cost',
                     'time', 'error'])
        for t in tasks:
            r = results[t]
            wr.writerow(list(t[:4]) + [t[4], t[5], r['status'], r.get('actions', ''), r.get('cost', ''),
                                       r.get('time', ''), (r.get('err') or '').strip().replace('\n', ' | ')[:300]])

    print('[demo] ===== summary (per scenario and method; averages over solved instances) =====')
    bad = 0
    total_ok = 0
    for s in scen:
        sc, d, n, obj = s.split(':')
        for m in methods:
            rs = [results[t] for t in tasks if t[0] == sc and t[1] == float(d) and t[2] == int(n) and t[3] == obj
                  and t[4] == m]
            ok = [r for r in rs if r['status'] == 'ok']
            inv = sum(r['status'] == 'invalid' for r in rs)
            err = sum(r['status'] in ('error', 'nosolution') for r in rs)
            to = sum(r['status'] == 'timeout' for r in rs)
            bad += inv + err
            total_ok += len(ok)
            line = '[demo] %-4s rho=%s n=%s %s %-5s success %d/%d' % (sc, d, n, obj, m, len(ok), len(rs))
            if ok:
                line += '  len %.2f x n  cost %.1f  time %.2fs' % (np.mean([r['actions'] for r in ok]) / int(n),
                                                                   np.mean([r['cost'] for r in ok]),
                                                                   np.mean([r['time'] for r in ok]))
            line += '  (timeouts %d, invalid %d, errors %d)' % (to, inv, err)
            print(line, flush=True)
    print('[demo] solved %d/%d with validated plans; invalid/error %d' % (total_ok, len(tasks), bad))
    return 0 if (bad == 0 and total_ok >= 0.5 * len(tasks)) else 1


if __name__ == '__main__':
    sys.exit(main())
