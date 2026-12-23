"""A synthetic check of galerkin_gradient_opt's LOOP (no Unreal): the driver
with its commandlet replaced by a quadratic model, exercising the elastic
constraints from an INFEASIBLE start, the move-limited rounds, the
build-failure back-off and the evaluation cache.

    python tests/test_galerkin_gradient_opt_loop.py

Model: J = (x0 - 1)^2 + (x1 - 2)^2 + 1, constraint x0 + x1 >= 5 (violated at
the start (0, 1) by 4), bounds x0 in [-1, 3], x1 in [0, 4]; a design with
x0 < -0.5 "cannot be built". The constrained minimum is (2, 3), J = 3.
"""
import os
import sys
import tempfile
import types

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import galerkin_gradient_opt as ggo  # noqa: E402

PATHS = ["entities[name=W].model.planform.te_curve.poles[0][1]", "entities[name=W].model.planform.twist_curve.poles[0][1]"]
BOUNDS = [(-1.0, 3.0), (0.0, 4.0)]
calls = {"n": 0}


def fake_run_commandlet(self, overrides, tag):
    calls["n"] += 1
    x = [0.0, 1.0]
    for path, val in overrides:
        x[PATHS.index(path)] = val
    d = os.path.join(self.args.out, tag)
    os.makedirs(d, exist_ok=True)
    if x[0] < -0.5:
        raise ggo.BuildFailure("the UE evaluation %s failed: the planform has a negative chord" % tag)
    J = (x[0] - 1.0) ** 2 + (x[1] - 2.0) ** 2 + 1.0
    dJ = [2.0 * (x[0] - 1.0), 2.0 * (x[1] - 2.0)]
    g = x[0] + x[1]
    dg = [1.0, 1.0]
    res = {
        "ok": True,
        "variables": [{"path": p, "supported": True, "active": True, "value": x[k], "min": BOUNDS[k][0], "max": BOUNDS[k][1]} for k, p in enumerate(PATHS)],
        "functionals": [{"name": "J", "value": J, "gradient": dJ}, {"name": "G", "value": g, "gradient": dg}],
        "grids": {"W": {"u": [0.0, 0.5, 1.0], "v": [0.0, 0.5, 1.0]}},
        "reference_area": 1.0, "reference_length": 1.0, "unknowns": 100,
        "_dir": d, "_seconds_wall": 0.0, "seconds_adjoint": 0.0,
    }
    return res


def main():
    out = tempfile.mkdtemp(prefix="ggo_loop_")
    args = types.SimpleNamespace(opt="", out=out, project="", objective="J", maximize=False, constraint=["G>=5"], alpha=4.0, beta=0.0,
                                 wake_chords=20.0, entities="", moment_reference="", speed=0.0, density=1.225, no_fuse=False,
                                 reference_area=0.0, reference_length=0.0, hold=None, max_iter=30, move_limit=0.1, rounds=12,
                                 penalty=10.0, no_freeze_grid=False, ftol=1e-9, fd_check="", ue="", uproject="", ue_timeout=10.0)
    ggo.Driver.run_commandlet = fake_run_commandlet
    d = ggo.Driver.__new__(ggo.Driver)
    d.args = args
    d.n_eval = 0
    d.history = []
    d.cache = {}
    d.variables = None
    d.active = []
    d.lo = d.hi = d.scale = None
    d.best = None
    d.least_infeasible = None
    d.constraints = [ggo.parse_constraint(c) for c in args.constraint]
    d.con_scale = [max(abs(b), 1.0) for _, _, b in d.constraints]
    d.reference_area = d.reference_length = 0.0
    d.grid_path = ""
    d.half = None
    d.rounds = []
    res, x0 = d.first_evaluation()
    values0 = {f["name"]: f["value"] for f in res["functionals"]}
    grads0 = {f["name"]: [f["gradient"][i] for i in d.active] for f in res["functionals"]}
    d.cache[d.cache_key(x0)] = (values0, grads0, res)
    d.note_point(list(x0), values0, res)
    assert d.grid_path.endswith("result.json"), "the grid path should point at the baseline"
    assert abs(d.con_scale[0] - 5.0) < 1e-12, d.con_scale   # bound 5 > violation 4
    r = d.optimise(x0)
    assert d.best is not None, "no feasible point found"
    xb = d.best["x"]
    print("best x = (%.5f, %.5f), J = %.6f after %d model calls, %d rounds" % (xb[0], xb[1], d.best["objective"], calls["n"], len(d.rounds)))
    assert abs(xb[0] - 2.0) < 2e-3 and abs(xb[1] - 3.0) < 2e-3, "did not reach the constrained minimum (2, 3)"
    assert abs(d.best["objective"] - 3.0) < 1e-4
    # The half-width rule: x1 is bounded below by zero and started at 1, so
    # the first round's box on it is min(0.1 * 4, 0.5 * 1) = 0.4.
    assert abs(d.rounds[0]["moved_of_box"]) <= 1.0 + 1e-9
    # The back-off: a start that steps into the unbuildable region.
    calls["n"] = 0
    d2 = ggo.Driver.__new__(ggo.Driver)
    d2.__dict__.update(d.__dict__)
    d2.cache = {}
    d2.history = []
    d2.rounds = []
    d2.best = None
    d2.least_infeasible = None
    d2.n_eval = 0
    d2.args = types.SimpleNamespace(**vars(args))
    d2.args.out = tempfile.mkdtemp(prefix="ggo_loop2_")
    d2.args.constraint = ["G<=-1.2"]       # pushes x0 + x1 down: towards x0 < -0.5 with x1 at 0
    d2.constraints = [ggo.parse_constraint(c) for c in d2.args.constraint]
    d2.con_scale = [max(abs(b), 1.0) for _, _, b in d2.constraints]
    d2.args.move_limit = 0.5               # a big first box: the first round steps into the failure
    d2.args.objective = "J"
    x0b = [-0.2, 0.0]
    d2.scale = [4.0, 4.0]
    d2.lo = [-1.0, 0.0]
    d2.hi = [3.0, 4.0]
    v0 = {"J": (x0b[0] - 1.0) ** 2 + 5.0, "G": -0.2}
    d2.con_scale = [max(1.2, (-0.2) - (-1.2))]
    d2.cache[d2.cache_key(x0b)] = (v0, {"J": [2.0 * (x0b[0] - 1.0), -4.0], "G": [1.0, 1.0]}, {"_dir": d2.args.out})
    try:
        d2.optimise(x0b)
    except ggo.BuildFailure:
        raise AssertionError("a build failure escaped the loop")
    halved = [r for r in d2.rounds if r["move_limit"] < 0.5]
    print("back-off: %d rounds, move limits %s" % (len(d2.rounds), ", ".join("%.3g" % r["move_limit"] for r in d2.rounds)))
    assert d2.rounds, "no round completed after the back-off"
    assert halved, "the move limit was never halved although the first box reaches the unbuildable region"
    print("OK")


if __name__ == "__main__":
    main()
