---
venue: IROS
year: 2023
repo: arc-l__mort
url: https://github.com/arc-l/mort
commit: 951ffcc
paper: Optimal and Stable Multi-Layer Object Rearrangement on a Tabletop
languages: Python
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.py, docker/shim/gurobipy.py, docker/gurobi_crosscheck.sh
base_image: python:3.10-slim-bookworm
gpu_required: "no"
data: bundled (testcases/ random piles, pre-constructed_testcases/)
demo: SIPP (ILP + PyBullet DIRECT stability checks) and greedy on 3 pre-constructed and 15 bundled random-pile cases (n=5..40), every plan replayed in an independent validator
run_command: docker build --progress=plain -t osrr/arc-l__mort:demo . && docker run --rm --name osrr_mort osrr/arc-l__mort:demo
result: success
result_detail: "default demo PASS in 125 s (15/15 SIPP plans complete and stable, SIPP buffers 110 vs greedy 141); all 85 cases n=5-40: SIPP 84/85 stable plans, mean ILP time 0.02/0.09/0.76/8.1/118 s, greedy/SIPP buffer ratio 1.15/1.43/1.40/1.28/1.21; HiGHS buffer counts identical to real Gurobi 13 on 9 cases; 28/85 SIPP plans pick an object that has another object on top"
fixes: "Gurobi (licensed) replaced by an exact open gurobipy shim on HiGHS (scipy.optimize.milp; indicator/AND constraints linearised with bound-derived big-M); new headless runner + independent plan validator (upstream main.py opens a PyBullet GUI); PyBullet clients disconnected between solver runs (the ILP path never disconnects); optional cross-check with PyPI gurobipy>=12 (9.5.x wheels: \"License expired 2023-10-25\")"
image_size: 605 MB
build_minutes: 3
work_minutes: 85
date: "2026-12-05"
---

## Summary

MORT plans pick-and-place sequences that move stacked cubes from a start arrangement to a goal arrangement. Only top-free objects may be picked, and every intermediate state must be stable. SIPP solves a permutation ILP that minimises the number of buffer moves. It replays the plan in PyBullet, and when a step is unstable it adds a lazy constraint and solves again. A greedy baseline is included.

The repo is pure Python and has no Docker files. Its only licensed dependency is Gurobi. I replaced it with a small `gurobipy` shim that builds the same MILP and solves it exactly with HiGHS through `scipy.optimize.milp`. A one-off cross-check with real Gurobi 13 (the size-limited PyPI license, installed at run time and not baked into the image) gave the same buffer counts and plan lengths on all 9 cases compared.

The default container solves the pre-constructed examples and 15 bundled random piles (n=5 to 40) with SIPP and greedy. Every plan is replayed in an independent PyBullet validator, and the run ends with `[demo] RESULT: PASS`. A full run on all 85 bundled cases (n=5 to 30 with 20 each, plus 5 cases at n=40) reproduces the paper's qualitative results. SIPP needs fewer buffers than greedy, with the largest gap at n=10 to 20. Run time grows steeply with n: about 8 s at n=30 and 30 to 250 s at n=40 with HiGHS, where the paper reports about 30 s at n=40 with Gurobi.

The validator also exposed an upstream modelling gap. In 28 of 85 SIPP plans (and 24 of 85 greedy plans), an object is placed at its goal on top of an object that is still at its start pose. Later that covered object is picked anyway.

## Repository

- `rearrange_solver/solver.py` is the `Solver` class. It holds the ILP (`ilp_permutation_solver`, `@timeout(300)`), the PyBullet stability loop with lazy constraints (indicator constraints and `and_`), and `greedy_solver`.
- `simulation/simulations.py` builds instances from `id: x, y, z` files with cube half-size 0.3. It produces the start/goal DAGs and the goal-start collision constraints. `experiments.py` contains the paper experiments and `main.py` the GUI entry point.
- `testcases/` holds 100 random piles (`start_/goal_<n>_<k>.txt`, n in 5, 10, 20, 30, 40). `pre-constructed_testcases/` holds the hand-made 4- and 6-object examples ("unstable", "wall example", "infeasible").
- The README says to run `python ../simulation/main.py` from a test case folder. That opens a PyBullet GUI and runs a random 2D pyramid.

## Steps

1. I read the README, the solver and the simulation code. The Gurobi API surface used is: `Env(empty=True)`, `setParam`, `start`, `Model`, `addVar`, linear `addConstr`, indicator `(b == 0) >> (lin >= c)`, `z == and_(list)`, `quicksum`, `setObjective`, `optimize`, `getObjective().getValue()`, `Status`, `getVarByName`, `Var.X`, and the `GRB` constants. The model has O(n²) binaries (1640 variables at n=40), which is above the PyPI restricted license (2000 variables/constraints) at larger n. So I chose an open solver for the main path.
2. I wrote `docker/shim/gurobipy.py`. It provides linear expressions, the indicator and AND constraints linearised with big-M values computed from the variable bounds (exact), and HiGHS via `scipy.optimize.milp`. It has a 300 s time limit, as in the paper.
3. I wrote the Dockerfile: python:3.10-slim with numpy 1.26.4, scipy 1.11.4, pybullet 3.2.5 (compiled from source, about 3 min) and wrapt-timeout-decorator 1.4.0. The image is 605 MB.
4. I wrote `docker/run_demo.py`. For each case it runs `general_cube_test(..., SimOptions.DIRECT)`, then `ilp_permutation_solver()` (timed, including the PyBullet stability loop), then `greedy_solver()`. It then replays the written action file in an independent validator. The validator checks that the goal pose is free, that a goal above layer 0 is supported, that no object moves after reaching its goal, that every object is at its goal at the end, and it runs a PyBullet settle (100 steps) after every move with a 0.1 displacement threshold. The upstream ILP path never calls `p.disconnect()`, so all PyBullet clients are disconnected between runs.
5. First run: several plans were flagged as "blocked". At first my validator treated any higher object that overlaps in xy as blocking, including objects resting two layers up with a gap in between. The paper rule is about the top surface, so I relaxed the check to objects resting directly on the picked object. Real blockings remained, now reported as "RULE VIOLATION" (see Limitations).
6. The pre-constructed "unstable" case is reported infeasible by the current code. Objects 0 and 2 are already at their goal (`alr_solved`) and may not move. Removing object 3 then always topples object 2. The bundled 7-move `action_sequence unstable.txt` moves object 2 first, so it was produced by an earlier version of the code. Real Gurobi gives the same "Infeasible!", so the demo now expects infeasible here.
7. I cross-checked with real Gurobi using `docker/gurobi_crosscheck.sh`. `gurobipy==9.5.1` (the paper's version) failed with `GurobiError: License expired 2023-10-25` (its embedded restricted license has expired). `gurobipy>=12` installed 13.0.3. On the pre-constructed cases and 5_1-3, 10_1-3 and 20_1-3, it gave identical model buffer counts, plan lengths and buffer moves to the HiGHS shim, and the same infeasible results. Gurobi is faster at n=20 (0.4 s vs 0.6 to 2 s).
8. I ran all 85 cases in the background (about 22 min): `--no-structured --cases <5_1..30_20,40_1..40_5>`.

## Result

Default demo (`docker run --rm --name osrr_mort osrr/arc-l__mort:demo`, 125 s wall):

```
[demo] MILP backend: open shim (HiGHS via scipy.optimize.milp)
[struct] unstable      n=4 model_buff=2 plan_actions=0 (upstream file: 7) validator=no plan (reported infeasible) -> infeasible (expected infeasible)
[struct] wall example  n=6 model_buff=5 plan_actions=11 (upstream file: 11) validator=ok -> feasible (expected feasible)
[struct] infeasible    n=4 model_buff=2 plan_actions=0 (upstream file: None) validator=no plan (reported infeasible) -> infeasible (expected infeasible)
[case] 10_3   n=10 SIPP: OK   actions=12 buffers=2 t=0.10s (ok) | greedy: OK   actions=14 buffers=4 t=0.06s (ok)
[case] 20_1   n=20 SIPP: OK   actions=29 buffers=9 t=2.10s (ok) | greedy: OK   actions=33 buffers=13 t=0.35s (ok)
[case] 30_1   n=30 SIPP: OK   actions=47 buffers=17 t=4.76s (ok) | greedy: OK   actions=53 buffers=23 t=1.00s (ok)
[case] 40_1   n=40 SIPP: OK   actions=69 buffers=29 t=77.06s (ok) | greedy: OK   actions=73 buffers=33 t=1.99s (stable+complete; RULE VIOLATION ...)
[summary]  n | SIPP ok | SIPP mean t (s) | SIPP buffers | greedy ok | greedy buffers (on cases both ok)
[summary]  5 | 4/4 | 0.02 | 1 | 4/4 | 1 vs SIPP 1
[summary] 10 | 4/4 | 0.09 | 11 | 4/4 | 14 vs SIPP 11
[summary] 20 | 4/4 | 1.06 | 36 | 4/4 | 48 vs SIPP 36
[summary] 30 | 2/2 | 7.22 | 33 | 2/2 | 45 vs SIPP 33
[summary] 40 | 1/1 | 77.06 | 29 | 1/1 | 33 vs SIPP 29
[demo] plans that pick an object with another object on top: SIPP ['20_3', '20_4', '30_2'], greedy ['20_4', '30_2', '40_1']
[demo] SIPP plans complete and stable (independent PyBullet replay) 15/15 random-pile cases; structured cases as expected
[demo] RESULT: PASS
```

Full run, in-place random piles, HiGHS (Intel CPU, single run per case):

| n | cases | SIPP stable plans | SIPP ILP time mean / median / max (s) | mean buffers SIPP / greedy | greedy/SIPP buffer ratio | paper (Fig. 10, Gurobi 9.5.1, i5 2.7 GHz) |
|---|---|---|---|---|---|---|
| 5 | 20 | 20/20 | 0.02 / 0.02 / 0.04 | 0.7 / 0.8 | 1.15 | ratio near 1, time well below 1 s |
| 10 | 20 | 20/20 | 0.09 / 0.09 / 0.1 | 2.6 / 3.5 | 1.43 | greedy worst at n=10 to 20 |
| 20 | 20 | 20/20 | 0.76 / 0.66 / 2.1 | 8.8 / 12.1 | 1.40 | greedy worst at n=10 to 20 |
| 30 | 20 | 20/20 | 8.1 / 7.7 / 28.7 | 17.4 / 22.1 | 1.28 | – |
| 40 | 5 | 4/5 | 118 / 79 / 255 | 26.0 / 31.2 | 1.21 | about 30 s; greedy fails about 20% |

SIPP never used more buffers than greedy. 40_2 is the one SIPP failure in my replay: object 15 drifted 0.11 (threshold 0.1) after move 46. The solver's own 50-step check had passed it, and my validator settles for 100 steps, so this is a marginal case. Greedy returned a plan for all 85 cases. Its own stability check never failed here, unlike the paper's about 20% failures at n=40.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/arc-l__mort.git
cd arc-l__mort
docker build --progress=plain -t osrr/arc-l__mort:demo .
docker run --rm --name osrr_mort osrr/arc-l__mort:demo                     # default demo, about 2 min
docker run --rm osrr/arc-l__mort:demo python /opt/mort/docker/run_demo.py --cases 30_1,30_2 [--disjoint] [--no-greedy] [--no-structured]
docker run --rm osrr/arc-l__mort:demo bash /opt/mort/docker/gurobi_crosscheck.sh   # optional: real Gurobi (PyPI restricted license, small n)
```
Logs: `/data/ecervera/replication_scratch/arc-l__mort/{build.log,run2.log,full.log,gurobi.log}`.

## Limitations / notes

- **Upstream modelling gap (picks under a covering object).** Equation (3) / `goal_start_constr` only covers goal poses that collide with start poses at the same or higher layers (`range(goal_layer, num_start_layers)`). A goal pose one layer above an object that is still at its start pose is not constrained. SIPP therefore often places an object at its goal partly on top of an object that must move later. That object is then picked while covered, which breaks the paper's top-free rule. The PyBullet check does not catch it because the move is a teleport and the upper object usually stays supported. This happened in 28/85 SIPP plans and 24/85 greedy plans, with overlaps of 0.004 to 0.45 on a 0.6 cube side. Real Gurobi produces the same thing (20_3). The plans are otherwise complete and stable. The demo reports these cases but does not fail on them.
- Gurobi is replaced by HiGHS. The optimal objective values match Gurobi (checked on 9 cases plus the pre-constructed ones), but HiGHS is slower on the weak big-M permutation model: n=40 takes 30 to 255 s against about 30 s in the paper. The PyPI `gurobipy` 9.5.1 wheels can no longer start (embedded license expired 2023-10-25). Recent PyPI versions run models up to 2000 variables/constraints, which covers about n≤30.
- The upstream `ilp_buff_count` is the buffer count of the first ILP solve, before any stability constraints. The demo therefore reports buffers counted from the executed action file.
- Only the in-place random piles were run in full. The `--disjoint` option, the pyramid experiments (`experiments.py`; pyramids need no stability checks) and the GUI were not run. There was no hardware experiment. Everything ran on CPU only and the GPU was not used.
