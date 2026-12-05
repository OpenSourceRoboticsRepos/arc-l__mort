#!/bin/bash
# Optional: installs the PyPI gurobipy (size-limited license: 2000 vars/constraints)
# at run time (not baked into the image) and re-runs small cases with real Gurobi,
# so its buffer counts can be compared with the HiGHS shim.
set -e
# (old 9.5.x wheels carry an expired embedded license: "License expired 2023-10-25")
pip install -q "gurobipy>=12"
export PYTHONPATH=/opt/mort:/opt/mort/rearrange_solver:/opt/mort/simulation
python /opt/mort/docker/run_demo.py --cases "${MORT_CASES:-5_1,5_2,5_3,10_1,10_2,10_3,20_1,20_2,20_3}" "$@"
