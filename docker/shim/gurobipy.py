"""Minimal open-source stand-in for the subset of `gurobipy` used by MORT/SIPP.

Gurobi is a licensed solver.  This module implements just the API surface that
rearrange_solver/solver.py touches (Env, Model.addVar/addConstr/setObjective/
optimize/getVarByName/getObjective/Status, quicksum, and_, indicator constraints
written as `(b == 0) >> (lin >= c)`, GRB constants, Var.X) and solves the MILP
with HiGHS through scipy.optimize.milp.

Indicator and AND general constraints are linearised with big-M constants that
are computed from the variable bounds, so the model is exact (same optimum).
"""
import math
import os

import numpy as np
from scipy.optimize import Bounds, LinearConstraint, milp
from scipy.sparse import coo_matrix

SHIM = True
TIME_LIMIT = float(os.environ.get("MORT_MILP_TIME_LIMIT", "300"))


class GRB:
    INTEGER = "I"
    BINARY = "B"
    CONTINUOUS = "C"
    MINIMIZE = 1
    MAXIMIZE = -1
    OPTIMAL = 2
    INFEASIBLE = 3
    INF_OR_UNBD = 4
    TIME_LIMIT = 9
    INFINITY = 1e100


class GurobiError(Exception):
    pass


class LinExpr:
    __slots__ = ("terms", "const")

    def __init__(self, terms=None, const=0.0):
        self.terms = dict(terms) if terms else {}
        self.const = float(const)

    @staticmethod
    def of(x):
        if isinstance(x, LinExpr):
            return x
        if isinstance(x, Var):
            return LinExpr({x: 1.0})
        if isinstance(x, (int, float, np.integer, np.floating)):
            return LinExpr(const=x)
        raise TypeError("unsupported operand %r" % (x,))

    def copy(self):
        return LinExpr(self.terms, self.const)

    def __add__(self, o):
        o = LinExpr.of(o)
        r = self.copy()
        for v, c in o.terms.items():
            r.terms[v] = r.terms.get(v, 0.0) + c
        r.const += o.const
        return r

    __radd__ = __add__

    def __neg__(self):
        return LinExpr({v: -c for v, c in self.terms.items()}, -self.const)

    def __sub__(self, o):
        return self + (-LinExpr.of(o))

    def __rsub__(self, o):
        return LinExpr.of(o) + (-self)

    def __mul__(self, k):
        if not isinstance(k, (int, float, np.integer, np.floating)):
            raise GurobiError("only linear expressions are supported")
        return LinExpr({v: c * k for v, c in self.terms.items()}, self.const * k)

    __rmul__ = __mul__

    def _cmp(self, o, sense):
        e = self - LinExpr.of(o)
        return TempConstr(LinExpr(e.terms), sense, -e.const)

    def __ge__(self, o):
        return self._cmp(o, ">")

    def __le__(self, o):
        return self._cmp(o, "<")

    def __eq__(self, o):
        if isinstance(o, AndExpr):
            return AndConstr(self, o)
        return self._cmp(o, "=")

    __hash__ = object.__hash__

    def getValue(self):
        return self.const + sum(c * v.X for v, c in self.terms.items())

    def min_max(self):
        lo = hi = self.const
        for v, c in self.terms.items():
            a, b = c * v.lb, c * v.ub
            lo += min(a, b)
            hi += max(a, b)
        return lo, hi


class Var(LinExpr):
    __slots__ = ("lb", "ub", "vtype", "VarName", "idx", "X")

    def __init__(self, lb, ub, vtype, name, idx):
        self.lb, self.ub, self.vtype, self.VarName, self.idx = lb, ub, vtype, name, idx
        self.X = float("nan")

    # Var is its own single-term expression
    @property
    def terms(self):
        return {self: 1.0}

    @property
    def const(self):
        return 0.0

    def copy(self):
        return LinExpr({self: 1.0})

    def __eq__(self, o):
        if isinstance(o, AndExpr):
            return AndConstr(self, o)
        return LinExpr._cmp(self, o, "=")

    __hash__ = object.__hash__

    def __repr__(self):
        return "<gurobipy-shim Var %s>" % self.VarName


class TempConstr:
    def __init__(self, expr, sense, rhs):
        self.expr, self.sense, self.rhs = expr, sense, rhs

    def __rshift__(self, other):
        # indicator: (binvar == val) >> (linear constraint)
        if self.sense != "=" or len(self.expr.terms) != 1:
            raise GurobiError("indicator left side must be `binvar == 0/1`")
        (v, c), = self.expr.terms.items()
        return IndicatorConstr(v, round(self.rhs / c), other)


class IndicatorConstr:
    def __init__(self, binvar, val, constr):
        self.binvar, self.val, self.constr = binvar, val, constr


class AndExpr:
    def __init__(self, vars_):
        self.vars = list(vars_)


class AndConstr:
    def __init__(self, res, andexpr):
        self.res, self.vars = res, andexpr.vars


def and_(*args):
    if len(args) == 1 and isinstance(args[0], (list, tuple)):
        args = args[0]
    return AndExpr(args)


def quicksum(it):
    r = LinExpr()
    for x in it:
        r = r + x
    return r


class Env:
    def __init__(self, logfilename="", empty=False, params=None):
        self.params = {}

    def setParam(self, k, v):
        self.params[k] = v

    def start(self):
        return self

    def dispose(self):
        pass


class Model:
    def __init__(self, name="", env=None):
        self.ModelName = name
        self.env = env
        self.vars = []
        self.byname = {}
        self.rows = []  # (expr terms dict, lo, hi)
        self.obj = LinExpr()
        self.sense = GRB.MINIMIZE
        self.Status = 1
        self.ObjVal = float("nan")
        self.Runtime = 0.0

    def addVar(self, lb=0.0, ub=GRB.INFINITY, obj=0.0, vtype=GRB.CONTINUOUS, name="", column=None):
        if vtype == GRB.BINARY:
            lb, ub = max(0.0, lb), min(1.0, ub)
        v = Var(float(lb), float(ub), vtype, name or "C%d" % len(self.vars), len(self.vars))
        self.vars.append(v)
        if name:
            self.byname[name] = v
        if obj:
            self.obj = self.obj + obj * v
        return v

    def getVarByName(self, name):
        return self.byname.get(name)

    def _add_linear(self, expr, sense, rhs):
        lo, hi = -np.inf, np.inf
        if sense in (">", "="):
            lo = rhs
        if sense in ("<", "="):
            hi = rhs
        self.rows.append((dict(expr.terms), lo, hi))

    def _add_indicator(self, ic):
        b, val, con = ic.binvar, ic.val, ic.constr
        # "active" literal a = b (val==1) or 1-b (val==0); constraint must hold when a == 1
        senses = [">", "<"] if con.sense == "=" else [con.sense]
        mn, mx = con.expr.min_max()
        for s in senses:
            if s == ">":
                M = max(0.0, con.rhs - mn)       # expr >= rhs - M*(1-a)
                sign = 1.0
            else:
                M = max(0.0, mx - con.rhs)       # expr <= rhs + M*(1-a)
                sign = -1.0
            if not math.isfinite(M):
                raise GurobiError("indicator needs bounded variables")
            # (1-a) == b if val==0 else (1-b)
            if val == 0:
                self._add_linear(sign * con.expr + M * b, ">", sign * con.rhs)
            else:
                self._add_linear(sign * con.expr - M * b, ">", sign * con.rhs - M)

    def addConstr(self, c, name=""):
        if isinstance(c, TempConstr):
            self._add_linear(c.expr, c.sense, c.rhs)
        elif isinstance(c, IndicatorConstr):
            self._add_indicator(c)
        elif isinstance(c, AndConstr):
            z = c.res
            for s in c.vars:
                self._add_linear(LinExpr.of(z) - s, "<", 0.0)
            self._add_linear(LinExpr.of(z) - quicksum(c.vars), ">", 1.0 - len(c.vars))
        elif isinstance(c, bool):
            if not c:
                self.Status = GRB.INFEASIBLE
        else:
            raise GurobiError("unsupported constraint %r" % (c,))
        return c

    addLConstr = addConstr
    addGenConstrIndicator = None

    def setObjective(self, expr, sense=GRB.MINIMIZE):
        self.obj = LinExpr.of(expr)
        self.sense = sense

    def getObjective(self):
        return self.obj

    def update(self):
        pass

    def optimize(self):
        import time
        n = len(self.vars)
        c = np.zeros(n)
        for v, k in self.obj.terms.items():
            c[v.idx] += k
        c *= self.sense
        integrality = np.array([0 if v.vtype == GRB.CONTINUOUS else 1 for v in self.vars])
        bounds = Bounds([v.lb for v in self.vars], [v.ub for v in self.vars])
        r, col, data, lo, hi = [], [], [], [], []
        for i, (terms, l, h) in enumerate(self.rows):
            for v, k in terms.items():
                r.append(i); col.append(v.idx); data.append(k)
            lo.append(l); hi.append(h)
        cons = []
        if self.rows:
            A = coo_matrix((data, (r, col)), shape=(len(self.rows), n)).tocsr()
            cons = [LinearConstraint(A, lo, hi)]
        t0 = time.perf_counter()
        res = milp(c, constraints=cons, integrality=integrality, bounds=bounds,
                   options={"time_limit": TIME_LIMIT, "disp": False})
        self.Runtime = time.perf_counter() - t0
        if res.status == 0 and res.x is not None:
            self.Status = GRB.OPTIMAL
            for v, x in zip(self.vars, res.x):
                v.X = float(x)
            self.ObjVal = self.obj.getValue()
        elif res.status == 2:
            self.Status = GRB.INFEASIBLE
        elif res.status == 1:
            self.Status = GRB.TIME_LIMIT
            raise TimeoutError("HiGHS time limit reached")
        else:
            self.Status = GRB.INF_OR_UNBD

    @property
    def NumVars(self):
        return len(self.vars)

    @property
    def NumConstrs(self):
        return len(self.rows)

    def dispose(self):
        pass
