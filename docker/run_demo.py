#!/usr/bin/env python3
"""Headless MORT/SIPP demo: solve bundled Random-Pile test cases with the ILP planner
(SIPP, with PyBullet DIRECT stability checks) and with the greedy baseline, then
replay every returned plan in an independent validator.

Usage: run_demo.py [--cases 5_1,10_1,...] [--disjoint] [--no-greedy] [--structured]
"""
import argparse
import math
import os
import shutil
import sys
import tempfile
import time

REPO = os.environ.get("MORT_ROOT", "/opt/mort")
for d in (REPO, os.path.join(REPO, "rearrange_solver"), os.path.join(REPO, "simulation")):
    if d not in sys.path:
        sys.path.insert(0, d)

import pybullet as p  # noqa: E402
import pybullet_data  # noqa: E402
import gurobipy  # noqa: E402
from rearrange_solver.constants import SimOptions  # noqa: E402
from simulations import general_cube_test  # noqa: E402
from utils import check_start_goal_poses  # noqa: E402

SCALE = 0.3
DEFAULT_CASES = "5_1,5_2,5_3,5_4,10_1,10_2,10_3,10_4,20_1,20_2,20_3,20_4,30_1,30_2,40_1"


def disconnect_all():
    for cid in range(16):
        try:
            p.disconnect(physicsClientId=cid)
        except Exception:
            pass


def read_actions(path):
    acts = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            _, obj, _, tgt = line.split()
            acts.append((int(obj), tgt))
    return acts


def overlap_xy(a, b, s=SCALE, eps=1e-6):
    return abs(a[0] - b[0]) < 2 * s - eps and abs(a[1] - b[1]) < 2 * s - eps


def validate(n, start, goal, acts):
    """Independent replay: clearance, goal-free, support and PyBullet stability per move."""
    s = SCALE
    blocked = []  # picks of an object whose top surface is covered (problem-rule violation)
    pos = list(start)
    where = ["start"] * n
    cid = p.connect(p.DIRECT)
    try:
        p.setGravity(0, 0, -9.8, physicsClientId=cid)
        p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=cid)
        p.loadURDF("plane.urdf", physicsClientId=cid)
        col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[s] * 3, physicsClientId=cid)
        ids = [p.createMultiBody(baseMass=10, baseCollisionShapeIndex=col, basePosition=pos[i],
                                 physicsClientId=cid) for i in range(n)]
        for k, (o, tgt) in enumerate(acts):
            if where[o] == "goal":
                return False, "move %d: obj %d already at goal" % (k, o)
            if where[o] == "start":
                for j in range(n):
                    # problem definition: o is blocked only by objects resting directly on its top surface
                    if j != o and where[j] != "buffer" and overlap_xy(pos[j], pos[o]) and abs(pos[j][2] - pos[o][2] - 2 * s) < 1e-3:
                        blocked.append("move %d: obj %d picked with obj %d on top" % (k, o, j))
            if tgt == "buffer":
                if where[o] == "buffer":
                    return False, "move %d: obj %d buffer->buffer" % (k, o)
                where[o] = "buffer"
                newp = (50.0 + 3 * k, 50.0, s)
            else:
                g = goal[o]
                for j in range(n):
                    if j != o and where[j] != "buffer" and overlap_xy(pos[j], g) and abs(pos[j][2] - g[2]) < 2 * s - 1e-6:
                        return False, "move %d: goal of obj %d occupied by obj %d" % (k, o, j)
                if g[2] > s + 1e-6:
                    sup = [j for j in range(n) if j != o and where[j] != "buffer" and overlap_xy(pos[j], g)
                           and abs(pos[j][2] - (g[2] - 2 * s)) < 1e-3]
                    if not sup:
                        return False, "move %d: goal of obj %d unsupported" % (k, o)
                where[o] = "goal"
                newp = g
            pos[o] = newp
            p.resetBasePositionAndOrientation(ids[o], newp, (0, 0, 0, 1), physicsClientId=cid)
            for _ in range(100):
                p.stepSimulation(physicsClientId=cid)
            for j in range(n):
                if where[j] == "buffer":
                    continue
                cur = p.getBasePositionAndOrientation(ids[j], physicsClientId=cid)[0]
                if math.dist(cur, pos[j]) > 0.1:
                    return False, "move %d (obj %d -> %s): obj %d fell (%.2f)" % (k, o, tgt, j, math.dist(cur, pos[j]))
        for j in range(n):
            if where[j] != "goal" and tuple(start[j]) != tuple(goal[j]):
                return False, "obj %d not at goal at the end" % j
        if blocked:
            return True, "stable+complete; RULE VIOLATION " + "; ".join(blocked)
        return True, "ok"
    finally:
        p.disconnect(physicsClientId=cid)


def run_case(tc_dir, work, case, inplace, do_greedy):
    n = int(case.split("_")[0])
    sf, gf = os.path.join(tc_dir, "start_%s.txt" % case), os.path.join(tc_dir, "goal_%s.txt" % case)
    start, goal, _, _ = check_start_goal_poses(n, SCALE, sf, gf, inplace)
    out = {"case": case, "n": n}

    # --- SIPP (ILP + stability checks in PyBullet DIRECT)
    ilp_file = os.path.join(work, "ilp_%s.txt" % case)
    solver = general_cube_test(n, SCALE, sf, gf, ilp_file, SimOptions.DIRECT, inplace=inplace)
    t0 = time.perf_counter()
    try:
        b = solver.ilp_permutation_solver()
        out["ilp_time"] = time.perf_counter() - t0
        out["ilp_buff_model"] = b
    except Exception as e:  # TimeoutError from wrapt_timeout_decorator / shim
        out["ilp_time"] = time.perf_counter() - t0
        out["ilp_err"] = type(e).__name__
    disconnect_all()
    if "ilp_err" not in out and os.path.exists(ilp_file):
        acts = read_actions(ilp_file)
        out["ilp_actions"] = len(acts)
        out["ilp_buff"] = sum(1 for a in acts if a[1] == "buffer")
        out["ilp_ok"], out["ilp_msg"] = validate(n, start, goal, acts) if acts or n == 0 else (False, "empty plan (infeasible)")
    else:
        out["ilp_ok"], out["ilp_msg"] = False, out.get("ilp_err", "no plan")

    # --- greedy baseline
    if do_greedy:
        cwd = os.getcwd()
        os.chdir(work)  # greedy writes action_sequence_greedy.txt into cwd
        solver = general_cube_test(n, SCALE, sf, gf, os.path.join(work, "g_%s.txt" % case), SimOptions.DIRECT, inplace=inplace)
        t0 = time.perf_counter()
        gb = solver.greedy_solver()
        out["gr_time"] = time.perf_counter() - t0
        disconnect_all()
        os.chdir(cwd)
        if gb == -1:
            out["gr_ok"], out["gr_msg"] = False, "greedy plan unstable"
        else:
            acts = read_actions(os.path.join(work, "action_sequence_greedy.txt"))
            out["gr_actions"] = len(acts)
            out["gr_buff"] = sum(1 for a in acts if a[1] == "buffer")
            out["gr_ok"], out["gr_msg"] = validate(n, start, goal, acts)
    return out


def structured(work):
    """The three hand-made 4/6-object instances shipped in pre-constructed_testcases (paper Figs. 3-5)."""
    tc = os.path.join(REPO, "pre-constructed_testcases")
    res = []
    # "unstable": with the current upstream code objects 0 and 2 are already at their goal (alr_solved)
    # and may not move, so no stable plan exists -> infeasible (identical with real Gurobi 13); the
    # bundled 7-move action file comes from an older version that moved object 2.
    for label, n, expect in (("unstable", 4, "infeasible"), ("wall example", 6, "feasible"), ("infeasible", 4, "infeasible")):
        sf, gf = os.path.join(tc, "start_coord %s.txt" % label), os.path.join(tc, "goal_coord %s.txt" % label)
        start, goal, _, _ = check_start_goal_poses(n, SCALE, sf, gf, True)
        of = os.path.join(work, "struct_%s.txt" % label.replace(" ", "_"))
        solver = general_cube_test(n, SCALE, sf, gf, of, SimOptions.DIRECT)
        b = solver.ilp_permutation_solver()
        disconnect_all()
        acts = read_actions(of) if os.path.exists(of) else []
        if acts:
            ok, msg = validate(n, start, goal, acts)
        else:
            ok, msg = False, "no plan (reported infeasible)"
        got = "feasible" if ok else "infeasible"
        ref = os.path.join(tc, "action_sequence %s.txt" % label)
        refn = len(read_actions(ref)) if os.path.exists(ref) else None
        print("[struct] %-13s n=%d model_buff=%s plan_actions=%d (upstream file: %s) validator=%s -> %s (expected %s)"
              % (label, n, b, len(acts), refn, msg, got, expect), flush=True)
        res.append(got == expect)
    return all(res)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cases", default=os.environ.get("MORT_CASES", DEFAULT_CASES))
    ap.add_argument("--disjoint", action="store_true")
    ap.add_argument("--no-greedy", action="store_true")
    ap.add_argument("--no-structured", action="store_true")
    a = ap.parse_args()
    tc_dir = os.path.join(REPO, "testcases")
    work = tempfile.mkdtemp(prefix="mort_")
    print("[demo] MILP backend: %s" % ("open shim (HiGHS via scipy.optimize.milp)" if getattr(gurobipy, "SHIM", False)
                                       else "Gurobi %s" % (gurobipy.gurobi.version(),)), flush=True)
    struct_ok = True
    if not a.no_structured:
        struct_ok = structured(work)
    rows = []
    for case in [c for c in a.cases.split(",") if c]:
        r = run_case(tc_dir, work, case, not a.disjoint, not a.no_greedy)
        rows.append(r)
        line = "[case] %-6s n=%2d SIPP: %s actions=%s buffers=%s t=%.2fs (%s)" % (
            r["case"], r["n"], "OK  " if r["ilp_ok"] else "FAIL", r.get("ilp_actions", "-"), r.get("ilp_buff", "-"),
            r["ilp_time"], r["ilp_msg"])
        if "gr_ok" in r:
            line += " | greedy: %s actions=%s buffers=%s t=%.2fs (%s)" % (
                "OK  " if r["gr_ok"] else "FAIL", r.get("gr_actions", "-"), r.get("gr_buff", "-"), r["gr_time"], r["gr_msg"])
        print(line, flush=True)
    # summary per n
    print("[summary] mode=%s" % ("disjoint" if a.disjoint else "in-place"))
    print("[summary]  n | SIPP ok | SIPP mean t (s) | SIPP buffers | greedy ok | greedy buffers (on cases both ok)")
    for n in sorted({r["n"] for r in rows}):
        rs = [r for r in rows if r["n"] == n]
        ok = [r for r in rs if r["ilp_ok"]]
        both = [r for r in rs if r["ilp_ok"] and r.get("gr_ok")]
        print("[summary] %2d | %d/%d | %.2f | %s | %s | %s" % (
            n, len(ok), len(rs), sum(r["ilp_time"] for r in rs) / len(rs),
            sum(r["ilp_buff"] for r in ok) if ok else "-",
            ("%d/%d" % (sum(1 for r in rs if r.get("gr_ok")), len(rs))) if not a.no_greedy else "-",
            ("%d vs SIPP %d" % (sum(r["gr_buff"] for r in both), sum(r["ilp_buff"] for r in both))) if both else "-"))
    worse = [r for r in rows if r["ilp_ok"] and r.get("gr_ok") and r["gr_buff"] < r["ilp_buff"]]
    n_ok = sum(1 for r in rows if r["ilp_ok"])
    viol = [r["case"] for r in rows if r["ilp_ok"] and "VIOLATION" in r["ilp_msg"]]
    gviol = [r["case"] for r in rows if r.get("gr_ok") and "VIOLATION" in r["gr_msg"]]
    print("[demo] plans that pick an object with another object on top: SIPP %s, greedy %s" % (viol or "none", gviol or "none"))
    passed = struct_ok and n_ok >= max(1, int(0.8 * len(rows))) and not worse
    if worse:
        print("[demo] greedy beat SIPP on:", [r["case"] for r in worse])
    print("[demo] SIPP plans complete and stable (independent PyBullet replay) %d/%d random-pile cases; structured cases %s" % (n_ok, len(rows), "as expected" if struct_ok else "NOT as expected"))
    print("[demo] RESULT: %s" % ("PASS" if passed else "FAIL"), flush=True)
    shutil.rmtree(work, ignore_errors=True)
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
