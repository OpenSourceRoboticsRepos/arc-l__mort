# CLAUDE.md

## What this is
Code for "Optimal and Stable Multi-Layer Object Rearrangement on a Tabletop" (IROS 2023, arc-l).
MORT = Multi-layer Object Rearrangement on a Tabletop: cubes stacked in layers must be moved
from a start to a goal arrangement, one pick-n-place at a time, only top-free objects may be
picked, and every intermediate arrangement must be physically stable. The method SIPP
(called SARP in the README) solves a permutation ILP that minimises the number of buffer
(temporary) placements, replays the plan in PyBullet, and on an unstable step adds a lazy
constraint and re-solves. A greedy best-first baseline is included.

## Layout
- `rearrange_solver/solver.py` – `Solver`: `ilp_permutation_solver()` (ILP via gurobipy,
  `@timeout(300)`), `generate_action_sequence()` (PyBullet stability check + lazy
  `add_stability_constraint` with indicator/AND constraints), `greedy_solver()`.
- `rearrange_solver/dag.py`, `constants.py` (`SimOptions.NONE/DIRECT/GUI`), `action.py`.
- `simulation/simulations.py` – instance builders: `general_cube_test()` reads
  `start_*.txt`/`goal_*.txt` (`id: x, y, z`, cube half-size 0.3) and builds start/goal DAGs and
  goal-start collision constraints; pyramid/shelf generators. `experiments.py` – paper experiments.
  `main.py` – entry point (GUI by default; run from inside a test case folder).
- `testcases/` – 100 random-pile instances (`start_<n>_<k>.txt`, n in 5,10,20,30,40, k=1..20).
- `pre-constructed_testcases/` – the hand-made 4/6-object examples (unstable, wall, infeasible).
- Output: action sequence text files (`Obj i -> buffer|goal`).

## Dependencies
Python 3.8+ (uses `math.dist`), pybullet, gurobipy (licensed), wrapt-timeout-decorator.

## Docker (replication)
- `Dockerfile` – python:3.10-slim, pybullet 3.2.5, scipy 1.11 (HiGHS), no Gurobi.
- `docker/shim/gurobipy.py` – open stand-in for the gurobipy subset used; builds the same MILP
  and solves it with HiGHS (`scipy.optimize.milp`); indicator and AND constraints are linearised
  with bound-derived big-M (exact).
- `docker/run_demo.py` – headless demo: pre-constructed cases + bundled random piles, SIPP and
  greedy in PyBullet DIRECT, independent plan validator; prints `[demo] RESULT: PASS|FAIL`.
- `docker/gurobi_crosscheck.sh` – optional: pip-installs gurobipy (restricted license) at run
  time and reruns small cases with real Gurobi.

```
docker build -t osrr/arc-l__mort:demo .
docker run --rm --name osrr_mort osrr/arc-l__mort:demo
docker run --rm osrr/arc-l__mort:demo python /opt/mort/docker/run_demo.py --cases 40_1,40_2 --no-greedy
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/arc-l__mort:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/arc-l__mort:demo osrr/arc-l__mort:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
