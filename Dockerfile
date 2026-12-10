# MORT / SIPP (IROS 2023, "Optimal and Stable Multi-Layer Object Rearrangement on a Tabletop")
# Headless, CPU-only replication image.
#
# Gurobi (used upstream, licensed) is replaced by docker/shim/gurobipy.py, an exact
# open-source stand-in that solves the same ILP with HiGHS (scipy.optimize.milp).
#
# Build:  docker build -t osrr/arc-l__mort:demo .
# Run:    docker run --rm --name osrr_mort osrr/arc-l__mort:demo
#         (solves 3 pre-constructed + 12 bundled random-pile cases with SIPP and greedy,
#          validates every plan in PyBullet DIRECT, ends with "[demo] RESULT: PASS|FAIL")
# Options: docker run --rm osrr/arc-l__mort:demo python /opt/mort/docker/run_demo.py \
#             --cases 20_1,20_2 [--disjoint] [--no-greedy] [--no-structured]
#          MORT_MILP_TIME_LIMIT=<s> (default 300, as in the paper)
# Cross-check with real Gurobi (pip restricted license, small models only):
#          docker run --rm osrr/arc-l__mort:demo bash /opt/mort/docker/gurobi_crosscheck.sh
FROM python:3.10-slim-bookworm

ENV PIP_NO_CACHE_DIR=1 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
RUN apt-get update && apt-get install -y --no-install-recommends g++ \
    && pip install numpy==1.26.4 scipy==1.11.4 pybullet==3.2.5 wrapt-timeout-decorator==1.4.0 \
    && apt-get purge -y g++ && apt-get autoremove -y && rm -rf /var/lib/apt/lists/*

COPY . /opt/mort
ENV MORT_ROOT=/opt/mort \
    PYTHONPATH=/opt/mort/docker/shim:/opt/mort:/opt/mort/rearrange_solver:/opt/mort/simulation
WORKDIR /opt/mort
CMD ["python", "/opt/mort/docker/run_demo.py"]
