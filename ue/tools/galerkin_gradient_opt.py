#!/usr/bin/env python
"""A single-level gradient optimisation of an aero functional over the
optimisation file's WING PLANFORM variables (2026-12-23), the first driver
on the Galerkin panel method's discrete adjoint through the application:

    minimise   J(x)            e.g. CDi_trefftz at a fixed angle of attack
    subject to g_k(x) >= 0     e.g. CL_wake >= 0.45  (--constraint "CL_wake>=0.45")
               lo <= x <= hi   the file's bounds

with SciPy's SLSQP on the gradient the AerotelicGradient commandlet returns
(no finite difference anywhere in the chain: forward-mode AD of the wing's
aero copy, the placement, the fuse's provenance, the panel adjoint). One
evaluation = one headless UE run on a per-evaluation copy of the project
with the trial values set by path (as range_opt.py writes them), giving
every functional's value AND its full gradient row at once.

What this does not do (deliberately, the first driver): no trim (alpha is
fixed; put a CL constraint on instead), no structure (the TACS sizing and
its coupling stay the range optimiser's), no thickness variables, no
variables other than entities[name=<wing>].model.planform.<parameter>
(the commandlet lists the others as unsupported and they are held at the
project's values). The reference area and length are HELD at the
baseline's for every evaluation (-ReferenceArea= / -ReferenceLength=, the
wake length following the latter): a chord or span variable would
otherwise move S_ref with the geometry, which the gradient rows do not
differentiate; CL here is the force per q over one constant area, which is
what a lift constraint should hold anyway.

    python galerkin_gradient_opt.py --opt <optimization.yaml> --out <dir>
        [--objective CDi_trefftz] [--maximize] [--constraint "CL_wake>=0.45" ...]
        [--alpha 4] [--max-iter 20] [--ftol 1e-6] [--entities Wing,Fuselage]
        [--speed 33 --moment-reference cg] [--move-limit 0.1 --rounds 8 --penalty 10]
        [--fd-check <path or index> [--fd-step 1e-3]]

--fd-check evaluates the configuration at x +- h along one variable and
prints every functional's central difference beside the adjoint's column:
the end-to-end check of the chain as the application runs it.

THE LOOP (2026-12-23, after the first my_drone attempts):
  * The GRID IS FROZEN: the baseline's result.json (its "grids": every
    wing's loft stations and ring parameters) is passed back to every later
    evaluation with -Grid=, so all of them loft the same grid. Without it
    the error-driven refinement re-sized the grid from the geometry (a tip
    chord shrunk by a tenth doubled the panel count) and the optimiser was
    comparing two discretisations. --no-freeze-grid turns it off.
  * ROUNDS in a MOVE-LIMITED box (SLSQP has no step control of its own: its
    first full step put a trailing edge ahead of the leading edge): each
    round is an SLSQP solve inside +- move_limit x range about the round's
    start (a variable bounded below by zero also within half its value),
    re-centred until a round moves less than a tenth of the limit.
  * ELASTIC constraints: g_k/c_k + s_k >= 0 with slacks s_k >= 0 and an L1
    penalty rho sum s_k on the objective (rho = --penalty x |J0|, c_k the
    larger of the bound and the baseline's violation). An infeasible start
    (my_drone's moment about the centre of gravity was -450 N m against a
    +-3 N m band) is then reduced as far as the box allows instead of SLSQP
    failing with "positive directional derivative" and re-evaluating the
    same corner fourteen times; once feasible the penalty is inactive and
    the solution is the constrained one (an exact penalty for rho above the
    multipliers).
  * A trial geometry that cannot be built (a negative chord) ends the round:
    it is restarted from the same centre with the move limit halved.
  * Evaluations within 1e-9 of the range of one another are served from the
    cache (SLSQP's line search asks for the same point to the bit).

Outputs in --out: eval_NNN/ (project.yaml, result.json, ue_log.txt),
history.json (every evaluation), best_project.yaml and summary.json.
"""
import argparse
import copy
import json
import math
import os
import re
import subprocess
import sys
import time

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import range_opt  # noqa: E402  (the path grammar, the optimisation file reader, the UE paths)

from scipy.optimize import minimize  # noqa: E402


def log(msg):
    print(time.strftime("%H:%M:%S ") + msg, flush=True)


# ---- the constraint grammar: "<functional> >= <value>" / "<= " ----

_CON = re.compile(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*(>=|<=)\s*([-+0-9.eE]+)\s*$")


def parse_constraint(text):
    m = _CON.match(text)
    if not m:
        raise SystemExit("constraint %r is not '<functional> >= <value>' or '<= <value>'" % text)
    return m.group(1), m.group(2), float(m.group(3))


class BuildFailure(Exception):
    """The commandlet ran but the trial design could not be built or solved
    (a negative chord, a loft that did not close): the design's fault, not
    the tooling's -- the round backs off instead of the run stopping."""


class Driver:
    def __init__(self, args):
        self.args = args
        self.spec = range_opt.load_optimization_yaml(args.opt)
        if args.project:
            self.spec["project"] = os.path.abspath(args.project)
        with open(self.spec["project"], "r", encoding="utf-8-sig") as f:
            self.base_project = yaml.safe_load(f)
        os.makedirs(args.out, exist_ok=True)
        self.n_eval = 0
        self.history = []
        self.cache = {}
        self.variables = None   # the commandlet's view, after the first evaluation
        self.active = []        # indices into the file's variables that the optimiser moves
        self.lo = None
        self.hi = None
        self.scale = None
        self.best = None
        self.least_infeasible = None   # the smallest scaled violation seen, when nothing is feasible
        self.constraints = [parse_constraint(c) for c in (args.constraint or [])]
        self.con_scale = [max(abs(b), 1.0) for _, _, b in self.constraints]   # refined at the baseline
        self.reference_area = float(args.reference_area)
        self.reference_length = float(args.reference_length)
        self.grid_path = ""     # the baseline's result.json, whose grids every later evaluation lofts
        self.half = None        # the current round's half-widths per active variable (project units)
        self.rounds = []        # one record per round for summary.json

    # ---- one evaluation: a project copy, the commandlet, the result ----
    def run_commandlet(self, overrides, tag):
        d = os.path.join(self.args.out, tag)
        os.makedirs(d, exist_ok=True)
        proj = copy.deepcopy(self.base_project)
        range_opt.apply_overrides(proj, overrides)
        project_path = os.path.join(d, "project.yaml")
        with open(project_path, "w", encoding="utf-8") as f:
            yaml.safe_dump(proj, f, sort_keys=False, default_flow_style=False)
        cmd = [self.args.ue, self.args.uproject, "-run=AerotelicGradient", "-Optimization=" + os.path.abspath(self.args.opt),
               "-GradientProject=" + os.path.abspath(project_path), "-Out=" + os.path.abspath(d),
               "-Alpha=%g" % self.args.alpha, "-Beta=%g" % self.args.beta, "-WakeChords=%g" % self.args.wake_chords,
               "-unattended", "-nullrhi", "-nosplash", "-stdout", "-FullStdOutLogOutput"]
        # The references held at the baseline's across the run (the chord and
        # span variables would otherwise move S_ref and the wake length too,
        # which the gradient rows do not differentiate).
        if self.reference_area > 0.0:
            cmd.append("-ReferenceArea=%.17g" % self.reference_area)
        if self.reference_length > 0.0:
            cmd.append("-ReferenceLength=%.17g" % self.reference_length)
        if self.args.entities:
            cmd.append("-Entities=" + self.args.entities)
        if self.args.moment_reference:
            cmd.append("-MomentReference=" + self.args.moment_reference)
        if self.args.speed > 0.0:
            cmd.append("-Speed=%.17g" % self.args.speed)
            cmd.append("-Density=%.17g" % self.args.density)
        if self.args.no_fuse:
            cmd.append("-NoFuse")
        if self.grid_path:
            cmd.append("-Grid=" + self.grid_path)
        elif self.args.no_freeze_grid:
            cmd.append("-NoFreezeGrid")
        t0 = time.time()
        with open(os.path.join(d, "ue_log.txt"), "w", encoding="utf-8", errors="replace") as logf:
            try:
                rc = subprocess.run(cmd, stdout=logf, stderr=subprocess.STDOUT, timeout=self.args.ue_timeout).returncode
            except subprocess.TimeoutExpired:
                raise SystemExit("the UE evaluation %s timed out after %.0f s" % (tag, time.time() - t0))
        path = os.path.join(d, "result.json")
        if not os.path.isfile(path):
            raise SystemExit("the UE evaluation %s wrote no result (exit %s); see %s" % (tag, rc, os.path.join(d, "ue_log.txt")))
        with open(path, "r", encoding="utf-8-sig") as f:
            res = json.load(f)
        if not res.get("ok"):
            raise BuildFailure("the UE evaluation %s failed: %s" % (tag, res.get("error")))
        res["_seconds_wall"] = time.time() - t0
        res["_dir"] = d
        return res

    def overrides_for(self, x_file):
        """The absolute overrides for the file's variables at the values x_file
        (one per variable of the file, NaN = leave the project's value)."""
        out = []
        for v, val in zip(self.variables, x_file):
            if v.get("supported") and not (isinstance(val, float) and math.isnan(val)):
                out.append((v["path"], float(val)))
        return out

    def first_evaluation(self):
        try:
            res = self.run_commandlet([], "eval_000")
        except BuildFailure as e:
            raise SystemExit(str(e))
        self.variables = res["variables"]
        # Every later evaluation lofts the baseline's grids.
        grids = res.get("grids") or {}
        if not self.args.no_freeze_grid and grids:
            self.grid_path = os.path.join(res["_dir"], "result.json")
            log("aero grids frozen to the baseline's (itself built on them): " + "; ".join("%s %d stations x %d points" % (n, len(g.get("u", [])), len(g.get("v", []))) for n, g in grids.items()))
        elif not grids:
            log("WARNING: the baseline reports no wing grids (an older DLL?): the grid will refine per evaluation")
        # The baseline's references are every later evaluation's.
        if self.reference_area <= 0.0:
            self.reference_area = float(res.get("reference_area", 0.0))
        if self.reference_length <= 0.0:
            self.reference_length = float(res.get("reference_length", 0.0))
        log("references held at S_ref %.6g, L_ref %.6g (wake %g lengths)" % (self.reference_area, self.reference_length, self.args.wake_chords))
        # The centre of gravity likewise: the baseline's, numerically, for
        # every later evaluation (the mass report moves with the planform and
        # nothing differentiates it; the drift is logged per evaluation).
        if self.args.moment_reference.lower() == "cg":
            c = res.get("mass_centre") or [0.0, 0.0, 0.0]
            self.args.moment_reference = "%.17g,%.17g,%.17g" % tuple(c)
            log("moment reference held at the baseline's centre of gravity (%.4f, %.4f, %.4f); mass %.3f kg, weight %.2f N" % (c[0], c[1], c[2], res.get("mass_kg", 0.0), res.get("weight_n", 0.0)))
        if "q_pa" in res:
            log("q = %.1f Pa at %.2f m/s EAS; S_ref %.4f m^2" % (res["q_pa"], res.get("speed_mps", 0.0), res.get("reference_area_si", 0.0)))
        names = [f["name"] for f in res["functionals"]]
        log("functionals: " + ", ".join(names))
        for v in self.variables:
            tag = "GRADIENT" if v.get("supported") else "held   "
            why = "" if v.get("supported") else "  (" + v.get("reason", "") + ")"
            val = v.get("value", float("nan"))
            log("  %s %-60s value %s%s" % (tag, v["path"], ("%.6g" % val) if isinstance(val, (int, float)) else "-", why))
        held = set(self.args.hold or [])
        self.active = [i for i, v in enumerate(self.variables) if v.get("supported") and v.get("active", True) and v["path"] not in held]
        for p in held:
            if not any(v["path"] == p for v in self.variables):
                raise SystemExit("--hold %s: not a variable of the file" % p)
        if not self.active:
            raise SystemExit("no active wing planform variable in the file: nothing to optimise")
        self.lo = [self.variables[i].get("min", -1e300) for i in self.active]
        self.hi = [self.variables[i].get("max", 1e300) for i in self.active]
        x0 = [float(self.variables[i]["value"]) for i in self.active]
        # Scaling: a bounded variable by its range, else by its size.
        self.scale = []
        for k in range(len(self.active)):
            if self.hi[k] < 1e299 and self.lo[k] > -1e299 and self.hi[k] > self.lo[k]:
                self.scale.append(self.hi[k] - self.lo[k])
            else:
                self.scale.append(max(1.0, abs(x0[k])))
        # The constraints' scales: the larger of the bound and the baseline's
        # violation, so a slack of 1 is "as far out as we started".
        values0 = {f["name"]: f["value"] for f in res["functionals"]}
        for j, (n, op, b) in enumerate(self.constraints):
            v = values0.get(n)
            if v is not None:
                viol = (b - v) if op == ">=" else (v - b)
                self.con_scale[j] = max(abs(b), viol, 1e-6 * max(abs(v), 1.0))
        return res, x0

    def violation(self, values):
        """The scaled constraint violation, summed (0 when feasible)."""
        total = 0.0
        for j, (n, op, b) in enumerate(self.constraints):
            v = values.get(n)
            if v is None:
                return float("inf")
            g = (v - b) if op == ">=" else (b - v)
            total += max(0.0, -g) / self.con_scale[j]
        return total

    def x_file(self, x_active):
        xf = [float("nan")] * len(self.variables)
        for k, i in enumerate(self.active):
            xf[i] = x_active[k]
        return xf

    def cache_key(self, x_active):
        # Relative to the variables' ranges: SLSQP's line search asks for the
        # same point to within its own round-off, and a 110 s evaluation for
        # a difference in the 10th digit is wasted.
        if self.scale is not None and len(self.scale) == len(x_active):
            return tuple(round(float(v) / s, 9) for v, s in zip(x_active, self.scale))
        return tuple(round(float(v), 15) for v in x_active)

    def evaluate(self, x_active, tag=None):
        key = self.cache_key(x_active)
        if key in self.cache:
            return self.cache[key]
        self.n_eval += 1
        tag = tag or ("eval_%03d" % self.n_eval)
        res = self.run_commandlet(self.overrides_for(self.x_file(x_active)), tag)
        values = {f["name"]: f["value"] for f in res["functionals"]}
        grads = {f["name"]: [f["gradient"][i] for i in self.active] for f in res["functionals"]}
        entry = {"tag": tag, "x": [float(v) for v in x_active], "values": values, "seconds": res["_seconds_wall"],
                 "seconds_adjoint": res.get("seconds_adjoint"), "unknowns": res.get("unknowns")}
        self.history.append(entry)
        with open(os.path.join(self.args.out, "history.json"), "w", encoding="utf-8") as f:
            json.dump(self.history, f, indent=1)
        obj = values.get(self.args.objective)
        cons = ["%s %s %g: %.6g" % (n, op, b, values.get(n, float("nan"))) for n, op, b in self.constraints]
        log("%s: %s = %.6g  [%s]  (%.0f s, adjoint %.1f s, %s unknowns)" % (tag, self.args.objective, obj if obj is not None else float("nan"),
            "; ".join(cons), res["_seconds_wall"], res.get("seconds_adjoint") or 0.0, res.get("unknowns")))
        out = (values, grads, res)
        self.cache[key] = out
        self.note_point(list(x_active), values, res)
        return out

    def note_point(self, x, values, res):
        """Keeps the best feasible point and, failing any, the least infeasible."""
        sign = -1.0 if self.args.maximize else 1.0
        obj = values.get(self.args.objective)
        if obj is None:
            return
        if self.feasible(values):
            if self.best is None or sign * obj < sign * self.best["objective"]:
                self.best = {"x": x, "objective": obj, "values": values, "dir": res["_dir"]}
        else:
            viol = self.violation(values)
            if self.least_infeasible is None or viol < self.least_infeasible["violation"]:
                self.least_infeasible = {"x": x, "objective": obj, "values": values, "dir": res["_dir"], "violation": viol}

    # ---- the optimiser's functions (scaled variables) ----
    def unscale(self, s):
        return [self.lo_ref[k] + s[k] * self.scale[k] for k in range(len(s))]

    def feasible(self, values):
        for n, op, b in self.constraints:
            v = values.get(n)
            if v is None:
                return False
            # SLSQP satisfies a constraint to its own tolerance, not to the bit:
            # a point a few 1e-6 inside the band is the converged answer.
            tol = 1e-5 * max(1.0, abs(b))
            if op == ">=" and v < b - tol:
                return False
            if op == "<=" and v > b + tol:
                return False
        return True

    def half_widths(self, x0, m):
        """The round's box: +- m x range per variable, and for a variable
        bounded below by zero (a chord-like length) no more than half its
        value, so one round cannot drive it through zero."""
        h = []
        for k in range(len(x0)):
            w = m * self.scale[k]
            if self.lo[k] >= 0.0:
                # (a tenth of the box stays open at zero, so a variable sitting
                # on its lower bound can still move up)
                w = min(w, max(0.5 * x0[k], 0.1 * m * self.scale[k]))
            h.append(max(w, 1e-12))
        return h

    def optimise(self, x0):
        """Rounds of SLSQP, each inside a MOVE-LIMITED box about the round's
        start (SLSQP has no step control of its own: its first full step took
        a trailing-edge pole to its bound and put the trailing edge ahead of
        the leading edge), re-centred on the round's result until a round
        moves less than a tenth of the limit. A round whose trial geometry
        cannot be built restarts from the same centre with the limit halved."""
        x_start = list(x0)
        last = None
        m = self.args.move_limit
        halvings = 0
        round_no = 0
        while round_no < self.args.rounds:
            round_no += 1
            self.half = self.half_widths(x_start, m)
            log("round %d from %s  (box +- %s)" % (round_no, ", ".join("%.5g" % v for v in x_start), ", ".join("%.3g" % h for h in self.half)))
            try:
                r = self.optimise_round(x_start, round_no)
            except BuildFailure as e:
                halvings += 1
                log("round %d: %s" % (round_no, e))
                if halvings > 4:
                    log("the move limit was halved %d times without a buildable round: stopping" % (halvings - 1))
                    break
                m *= 0.5
                round_no -= 1
                log("the move limit is halved to %.4g of the range; the round restarts from the same point" % m)
                continue
            x_end = self.unscale(r.x[:len(x0)])
            moved = max(abs(x_end[k] - x_start[k]) / self.half[k] for k in range(len(x0)))
            values_end, _, _ = self.evaluate(x_end)
            viol = self.violation(values_end)
            cons = ["%s %s %g: %.6g" % (n, op, b, values_end.get(n, float("nan"))) for n, op, b in self.constraints]
            log("round %d: %s; moved %.3g of the box; %s = %.6g; [%s]; scaled violation %.3g" % (round_no, r.message, moved, self.args.objective,
                values_end.get(self.args.objective, float("nan")), "; ".join(cons), viol))
            self.rounds.append({"round": round_no, "move_limit": m, "message": str(r.message), "nit": int(r.nit), "moved_of_box": moved,
                                "x": x_end, "values": values_end, "violation": viol})
            last = r
            x_start = x_end
            if moved < 0.1 and self.feasible(values_end):
                break
        return last

    def optimise_round(self, x0, round_no):
        """One SLSQP solve in the box about x0, with ELASTIC constraints:
        g_k(x)/c_k + s_k >= 0, s_k >= 0, and rho sum s_k on the objective."""
        import numpy as np
        self.lo_ref = list(x0)   # the scaled variable is the offset from x0 in units of the scale
        sign = -1.0 if self.args.maximize else 1.0
        n = len(x0)
        nc = len(self.constraints)
        values0, _, _ = self.evaluate(x0)
        rho = self.args.penalty * max(abs(values0[self.args.objective]), 1e-12)

        def design(z):
            return self.unscale(list(z[:n]))

        def objective(z):
            values, grads, _ = self.evaluate(design(z))
            return sign * values[self.args.objective] + rho * float(np.sum(z[n:]))

        def objective_grad(z):
            values, grads, _ = self.evaluate(design(z))
            g = [sign * grads[self.args.objective][k] * self.scale[k] for k in range(n)] + [rho] * nc
            return np.array(g)

        cons = []
        for j, (name, op, bound) in enumerate(self.constraints):
            sgn = 1.0 if op == ">=" else -1.0
            c = self.con_scale[j]

            def fun(z, name=name, sgn=sgn, bound=bound, c=c, j=j):
                values, grads, _ = self.evaluate(design(z))
                return sgn * (values[name] - bound) / c + z[n + j]

            def jac(z, name=name, sgn=sgn, c=c, j=j):
                values, grads, _ = self.evaluate(design(z))
                row = [sgn * grads[name][k] * self.scale[k] / c for k in range(n)] + [0.0] * nc
                row[n + j] = 1.0
                return np.array(row)
            cons.append({"type": "ineq", "fun": fun, "jac": jac})
        bounds = []
        for k in range(n):
            lo = (self.lo[k] - x0[k]) / self.scale[k] if self.lo[k] > -1e299 else -1e300
            hi = (self.hi[k] - x0[k]) / self.scale[k] if self.hi[k] < 1e299 else 1e300
            hw = self.half[k] / self.scale[k]
            bounds.append((max(lo, -hw), min(hi, hw)))
        for j in range(nc):
            bounds.append((0.0, None))
        # The slacks start at the baseline's violation, so the start is feasible
        # for the elastic problem and SLSQP's first QP is consistent.
        z0 = np.zeros(n + nc)
        for j, (name, op, bound) in enumerate(self.constraints):
            sgn = 1.0 if op == ">=" else -1.0
            z0[n + j] = max(0.0, -sgn * (values0[name] - bound) / self.con_scale[j])
        r = minimize(objective, z0, jac=objective_grad, method="SLSQP", bounds=bounds, constraints=cons,
                     options={"maxiter": self.args.max_iter, "ftol": self.args.ftol, "disp": True})
        return r

    # ---- the finite-difference check of one variable ----
    def fd_check(self, x0):
        which = self.args.fd_check
        if which.isdigit():
            k = int(which)
        else:
            cands = [k for k, i in enumerate(self.active) if self.variables[i]["path"] == which]
            if not cands:
                raise SystemExit("--fd-check: %s is not an active wing planform variable" % which)
            k = cands[0]
        h = self.args.fd_step * self.scale[k]
        path = self.variables[self.active[k]]["path"]
        log("finite-difference check of %s at h = %.3g" % (path, h))
        values0, grads0, _ = self.evaluate(x0, "fd_base")
        xp = list(x0); xp[k] += h
        xm = list(x0); xm[k] -= h
        try:
            vp, _, rp = self.evaluate(xp, "fd_plus")
            vm, _, rm = self.evaluate(xm, "fd_minus")
        except BuildFailure as e:
            raise SystemExit(str(e))
        for tag, r in (("fd_plus", rp), ("fd_minus", rm)):
            log("%s: %s unknowns (the baseline's %s)%s" % (tag, r.get("unknowns"), self.history[0]["unknowns"] if self.history else "?",
                "" if r.get("unknowns") == (self.history[0]["unknowns"] if self.history else None) else "  <-- the grid changed: this difference is across two discretisations"))
        rows = []
        worst = 0.0
        print("%-14s %14s %14s %14s %10s" % ("functional", "value", "adjoint", "difference", "rel"))
        for name in values0:
            fd = (vp[name] - vm[name]) / (2.0 * h)
            ad = grads0[name][k]
            rel = abs(fd - ad) / max(abs(fd), abs(ad), 1e-6)
            worst = max(worst, rel)
            rows.append({"functional": name, "value": values0[name], "adjoint": ad, "difference": fd, "relative": rel})
            print("%-14s %14.6g %14.6g %14.6g %10.2e" % (name, values0[name], ad, fd, rel))
        with open(os.path.join(self.args.out, "fd_check.json"), "w", encoding="utf-8") as f:
            json.dump({"variable": path, "h": h, "rows": rows, "worst_relative": worst}, f, indent=1)
        log("worst relative difference %.2e (written to fd_check.json)" % worst)
        return worst


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--opt", required=True, help="the optimisation YAML (its project is the baseline)")
    ap.add_argument("--out", required=True, help="the run directory")
    ap.add_argument("--project", default="", help="the baseline project YAML (default: the one the optimisation file names)")
    ap.add_argument("--objective", default="CDi_trefftz", help="a functional of the commandlet's result (default CDi_trefftz)")
    ap.add_argument("--maximize", action="store_true")
    ap.add_argument("--constraint", action="append", help='"<functional> >= <value>" or "<= <value>"; repeatable')
    ap.add_argument("--alpha", type=float, default=4.0)
    ap.add_argument("--beta", type=float, default=0.0)
    ap.add_argument("--wake-chords", type=float, default=20.0)
    ap.add_argument("--entities", default="", help="comma-separated entity names (default: every panelable entity)")
    ap.add_argument("--moment-reference", default="", help="x,y,z in project units, or 'cg' = the mass report's centre of gravity, held at the baseline's across the run (default the origin)")
    ap.add_argument("--speed", type=float, default=0.0, help="equivalent airspeed, m/s: adds the dimensional functionals Lift_N, Lift_wake_N, Drag_pressure_N, Drag_induced_N, My_Nm")
    ap.add_argument("--density", type=float, default=1.225, help="kg/m^3 for q (default sea level)")
    ap.add_argument("--no-fuse", action="store_true")
    ap.add_argument("--reference-area", type=float, default=0.0, help="S_ref held for every evaluation (default: the baseline's own)")
    ap.add_argument("--reference-length", type=float, default=0.0, help="L_ref held for every evaluation (default: the baseline's own)")
    ap.add_argument("--hold", action="append", help="a variable path of the file to hold at the project's value for this run; repeatable")
    ap.add_argument("--max-iter", type=int, default=20, help="SLSQP iterations per round")
    ap.add_argument("--move-limit", type=float, default=0.1, help="a round's box: +- this fraction of each variable's range about the round's start (halved when a trial design cannot be built)")
    ap.add_argument("--rounds", type=int, default=8, help="at most this many move-limited rounds")
    ap.add_argument("--penalty", type=float, default=10.0, help="the elastic constraints' L1 penalty, in units of the baseline objective per unit scaled violation")
    ap.add_argument("--no-freeze-grid", action="store_true", help="let every evaluation refine its own aero grid (default: the baseline's grids are prescribed to all)")
    ap.add_argument("--ftol", type=float, default=1e-6)
    ap.add_argument("--fd-check", default="", help="a variable path (or its index among the active ones): compare the adjoint with central differences and stop")
    ap.add_argument("--fd-step", type=float, default=1e-3, help="the step as a fraction of the variable's scale (its bound range)")
    ap.add_argument("--ue", default=range_opt.UE_CMD)
    ap.add_argument("--uproject", default=range_opt.UPROJECT)
    ap.add_argument("--ue-timeout", type=float, default=3600.0)
    args = ap.parse_args()

    d = Driver(args)
    log("baseline evaluation of %s" % d.spec["project"])
    res, x0 = d.first_evaluation()
    values0 = {f["name"]: f["value"] for f in res["functionals"]}
    if args.objective not in values0:
        raise SystemExit("objective %s is not a functional (%s)" % (args.objective, ", ".join(values0)))
    for n, _, _ in d.constraints:
        if n not in values0:
            raise SystemExit("constraint on %s: not a functional" % n)
    # The baseline into the cache and history under its own tag.
    key = d.cache_key(x0)
    grads0 = {f["name"]: [f["gradient"][i] for i in d.active] for f in res["functionals"]}
    d.cache[key] = (values0, grads0, res)
    d.history.append({"tag": "eval_000", "x": x0, "values": values0, "seconds": res["_seconds_wall"], "seconds_adjoint": res.get("seconds_adjoint"), "unknowns": res.get("unknowns")})
    log("baseline: %s = %.6g; gradient over the active variables: %s" % (args.objective, values0[args.objective], ", ".join("%.4g" % g for g in grads0[args.objective])))
    if d.constraints:
        log("baseline constraints: " + "; ".join("%s %s %g: %.6g (scale %.4g)" % (n, op, b, values0.get(n, float("nan")), c) for (n, op, b), c in zip(d.constraints, d.con_scale))
            + "; scaled violation %.3g" % d.violation(values0))
    if args.fd_check:
        d.fd_check(x0)
        return 0
    d.note_point(list(x0), values0, res)
    r = d.optimise(x0)
    summary = {"objective": args.objective, "maximize": args.maximize, "constraints": args.constraint or [], "alpha": args.alpha,
               "evaluations": d.n_eval + 1, "grid_frozen_to": d.grid_path,
               "slsqp": {"success": bool(r.success), "message": str(r.message), "nit": int(r.nit)} if r is not None else None,
               "rounds": d.rounds,
               "variables": [d.variables[i]["path"] for i in d.active], "x0": x0, "baseline": values0, "best": d.best, "least_infeasible": d.least_infeasible}
    with open(os.path.join(args.out, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=1)
    if d.best is not None:
        proj = copy.deepcopy(d.base_project)
        range_opt.apply_overrides(proj, d.overrides_for(d.x_file(d.best["x"])))
        with open(os.path.join(args.out, "best_project.yaml"), "w", encoding="utf-8") as f:
            yaml.safe_dump(proj, f, sort_keys=False, default_flow_style=False)
        log("best feasible: %s = %.6g (baseline %.6g) at %s; best_project.yaml written" % (args.objective, d.best["objective"], values0[args.objective],
            ", ".join("%s = %.6g" % (range_opt._short_label(d.variables[i]["path"]), d.best["x"][k]) for k, i in enumerate(d.active))))
    elif d.least_infeasible is not None:
        li = d.least_infeasible
        proj = copy.deepcopy(d.base_project)
        range_opt.apply_overrides(proj, d.overrides_for(d.x_file(li["x"])))
        with open(os.path.join(args.out, "least_infeasible_project.yaml"), "w", encoding="utf-8") as f:
            yaml.safe_dump(proj, f, sort_keys=False, default_flow_style=False)
        log("no feasible point found; the least infeasible (scaled violation %.3g, %s = %.6g) is in least_infeasible_project.yaml: %s" % (li["violation"], args.objective, li["objective"],
            "; ".join("%s = %.6g" % (n, li["values"].get(n, float("nan"))) for n, _, _ in d.constraints)))
    else:
        log("no feasible point found")
    return 0


if __name__ == "__main__":
    sys.exit(main())
