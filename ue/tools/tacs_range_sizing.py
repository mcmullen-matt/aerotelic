"""Minimum-mass thickness sizing over SEVERAL load cases at once, with a
frequency floor, on TACS's adjoint gradients (2026-12-01; the one-case tool
is tacs_thickness_opt.py, whose scheme this keeps).

    python tacs_range_sizing.py --jobs <dir> [<dir> ...] --groups <groups.json> --out <dir>
                                [--start <thicknesses.json>] [--ks-limit 1.0] [--f-min 6.0]
                                [--modes-job 0] [--modes 3] [--t-min 0.0003] [--t-max 0.01]
                                [--max-iter 15] [--ftol 1e-4] [--workers N]
                                [--move-limit 0.2] [--no-restore]

SLSQP works in LOG THICKNESSES (2026-12-08, Matt: "I've used log variables in
the past"): y = ln(t / 1 mm), so a step is a relative change of every group
alike and the floors are approached, not hit; each SLSQP call is confined to
a move-limited box (--move-limit, 20% at first, widening while the solution
presses on it) and continued from its result; an INFEASIBLE warm start first
goes through a restoration phase (the nearest feasible point in log space)
unless --no-restore. The 2026-12-01 scheme (millimetres, one SLSQP call) hit
the iteration cap on every evaluation of the first runs and reported the
warm start back. TACS is untouched: it is handed t, and df/dt is chain-ruled.

The jobs of each evaluation are independent and run in PARALLEL, one worker
process per job by default (--workers caps it; --workers 1 forces serial),
so an evaluation costs about the longest single job rather than their sum.

Each job directory is one the application wrote for a trimmed aero load
case (AerotelicRangeEval keeps them: nodes/faces/ribs/pressure .bin and
job.json). The design variables are GROUPS of TACS components -- one
thickness per group, every component whose label matches one of the
group's patterns and kind ("skin" or "rib") -- so that, say, the wing skin
of the fused body and of the two flap bodies is one variable, or the two
spar webs are one. Components no group names keep the job's thickness and
are still constrained.

    minimise   structural mass m(t)              (the first job's)
    subject to KS_c,j(t) <= ks_limit            every component c of every job j
               f_1(t) >= f_min                  the first elastic mode of the modes job (free-free, point masses on)
               t_lo <= t_g <= t_hi              per group (defaults --t-min / --t-max)

KS is the discrete KS aggregate of the von Mises index (an upper bound on
the component's peak within ln(N)/100); f_1 comes with its thickness
sensitivities from structural_fea_tacs.py's modal problem
("frequency_sensitivities", TACS's phi^T (dK/dt - lambda dM/dt) phi). SLSQP
in millimetres; the best FEASIBLE iterate is reported when SLSQP's last
point is over a limit (the adjoint omits the inertial load's own dependence
on the mass matrix, see tacs_thickness_opt.py).

The groups file: {"<group>": {"kind": "skin"|"rib", "match": [regex, ...],
"min": m, "max": m}} -- `match` against the component label the job gives
("BoolOp 1 / Body 1 / skin of Wing / Main skin", "... / Wing / Front spar ribs").

Writes <out>/sizing.json: the sized thickness per group, the mass, every
job's worst KS, the frequencies, the history; and <out>/work/<job>/ working
copies.
"""

import concurrent.futures
import json
import multiprocessing as mp
import os
import re
import shutil
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import structural_fea_tacs as st  # noqa: E402

try:
    from scipy.optimize import minimize
except ImportError:  # pragma: no cover
    minimize = None


def _log(msg):
    print(msg, flush=True)


# One job solved in a worker process (2026-12-02: the jobs of an evaluation
# are independent, so they run in parallel -- each a near-single-threaded
# TACS solve, and there are many cores). A top-level function so a spawned
# process can pickle it. run_job reads job.json from the directory, solves,
# and returns the (JSON-serialisable) result dict.
def _run_one(work_dir):
    return st.run_job(work_dir)


class MultiCaseSizing:
    def __init__(self, jobs, groups, out_dir, ks_limit, f_min, modes_job, n_modes, t_min, t_max, start, workers=0):
        self.jobs = [os.path.abspath(j) for j in jobs]
        self.groups = groups
        self.group_names = list(groups.keys())
        self.out_dir = os.path.abspath(out_dir)
        self.ks_limit, self.f_min = ks_limit, f_min
        self.modes_job, self.n_modes = modes_job, n_modes
        self.t_min, self.t_max = t_min, t_max
        os.makedirs(self.out_dir, exist_ok=True)
        self.work = []
        self.job_json = []
        for k, j in enumerate(self.jobs):
            w = os.path.join(self.out_dir, "work", "job%d" % k)
            if os.path.isdir(w):
                shutil.rmtree(w)
            shutil.copytree(j, w, ignore=shutil.ignore_patterns("opt", "work", "*.vtk", "*.bdf"))
            with open(os.path.join(w, "job.json"), "r", encoding="utf-8-sig") as f:
                job = json.load(f)
            job["solver"] = dict(job.get("solver") or {}, backend="tacs", modes=(n_modes if k == modes_job else 0))
            # An ABSOLUTE result path so parallel workers never collide on one file.
            job["outputs"] = {"vtk": os.path.join(w, "iterate.vtk"), "result": os.path.join(w, "result.json")}
            self.work.append(w)
            self.job_json.append(job)
        # The process pool that solves an evaluation's jobs in parallel (spawn,
        # so each worker imports TACS fresh and has its own MPI world; reused
        # across evaluations so the import cost is paid once per worker).
        self.pool = None
        n_workers = workers if workers > 0 else min(len(self.work), os.cpu_count() or 4)
        if n_workers > 1 and len(self.work) > 1:
            # TACS's dense kernels (the factorisation, the eigensolve) are
            # BLAS-multithreaded, so one job already spreads over several
            # cores; running N jobs at once would oversubscribe and each
            # would slow down. Cap each worker's thread pools to cores/N so
            # the jobs truly run side by side (spawned workers inherit these).
            per = max(1, (os.cpu_count() or n_workers) // n_workers)
            for var in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
                os.environ.setdefault(var, str(per))
            try:
                self.pool = concurrent.futures.ProcessPoolExecutor(max_workers=n_workers, mp_context=mp.get_context("spawn"))
                _log("  solving the %d jobs of each evaluation in parallel (%d worker process(es), %s threads each)" % (len(self.work), n_workers, os.environ.get("OMP_NUM_THREADS")))
            except Exception as exc:  # noqa: BLE001 -- fall back to serial
                _log("  parallel pool unavailable (%s: %s); jobs will run serially" % (type(exc).__name__, exc))
                self.pool = None
        self.history = []
        self.cache = {}
        self.best = None
        self.members = None     # group -> [(job index, region id, kind)] from the first evaluation
        self.dv_index = None    # per job: {(region, kind): dv number}
        self.t_job = None       # per group: the job's own thickness (the start when no --start)
        base = self.evaluate(None, label="baseline")
        self.t0 = np.array([start.get(g, self.t_job[g]) if start else self.t_job[g] for g in self.group_names])
        _log("design variables (%d groups over %d components):" % (len(self.group_names), sum(len(v) for v in self.members.values())))
        for g in self.group_names:
            _log("  %-28s %2d component(s)  start %.4g mm  bounds %.3g..%.3g mm" % (g, len(self.members[g]), 1e3 * self.t0[self.group_names.index(g)],
                 1e3 * self.lo(g), 1e3 * self.hi(g)))
        unmatched = base["unmatched"]
        if unmatched:
            _log("components kept at the job's thickness (no group): %s" % ", ".join(unmatched))

    def lo(self, g):
        return float(self.groups[g].get("min", self.t_min))

    def hi(self, g):
        return float(self.groups[g].get("max", self.t_max))

    # ---- the mapping from groups to the jobs' cards ----
    def _resolve(self, dv_tables):
        members = {g: [] for g in self.group_names}
        self.dv_index = []
        self.t_job = {}
        unmatched = []
        for k, table in enumerate(dv_tables):
            idx = {}
            for d in table:
                idx[(int(d["region"]), d["kind"])] = int(d["dv"])
                found = None
                for g in self.group_names:
                    spec = self.groups[g]
                    if spec.get("kind") and spec["kind"] != d["kind"]:
                        continue
                    if any(re.search(p, d["component"]) for p in spec.get("match", [])):
                        found = g
                        break
                if found is None:
                    if k == 0:
                        unmatched.append(d["component"])
                    continue
                members[found].append((k, int(d["region"]), d["kind"]))
                if k == 0:
                    self.t_job.setdefault(found, float(d["thickness"]))
            self.dv_index.append(idx)
        for g in self.group_names:
            if g not in self.t_job:
                self.t_job[g] = float(self.groups[g].get("t0", 0.001))
                _log("  WARNING: group %s matched no component of the first job" % g)
        self.members = members
        return unmatched

    def _set_thicknesses(self, t):
        for g, tg in zip(self.group_names, t):
            for (k, rid, kind) in self.members[g]:
                for r in self.job_json[k]["regions"]:
                    if int(r["id"]) == rid and r.get(kind):
                        r[kind]["thickness"] = float(tg)

    # ---- one evaluation: every job solved, gradients summed into the groups ----
    def evaluate(self, t, label=None):
        key = None if t is None else tuple(np.round(np.asarray(t, dtype=np.float64), 12))
        if key in self.cache:
            return self.cache[key]
        if t is not None:
            self._set_thicknesses(t)
        t_start = time.time()
        # Write every job's thicknesses, then solve them -- in parallel when a
        # pool is up, else serially (also the fallback if a worker dies).
        for k, w in enumerate(self.work):
            with open(os.path.join(w, "job.json"), "w", encoding="utf-8") as f:
                json.dump(self.job_json[k], f, indent=1)
        results = None
        if self.pool is not None:
            try:
                results = list(self.pool.map(_run_one, self.work))
            except Exception as exc:  # noqa: BLE001 -- a broken pool: finish this eval serially and stop using it
                _log("  a parallel worker failed (%s: %s); running serially from here" % (type(exc).__name__, exc))
                try:
                    self.pool.shutdown(wait=False, cancel_futures=True)
                except Exception:
                    pass
                self.pool = None
                results = None
        if results is None:
            results = [st.run_job(w) for w in self.work]
        unmatched = []
        if self.members is None:
            unmatched = self._resolve([(r.get("sensitivities") or {}).get("design_variables") or [] for r in results])
        ng = len(self.group_names)

        def group_grad(k, grad):
            g_out = np.zeros(ng)
            if grad is None or len(grad) == 0:
                return g_out
            grad = np.asarray(grad, dtype=np.float64)
            for gi, g in enumerate(self.group_names):
                for (kk, rid, kind) in self.members[g]:
                    if kk != k:
                        continue
                    dv = self.dv_index[k].get((rid, kind))
                    if dv is not None and dv < len(grad):
                        g_out[gi] += grad[dv]
            return g_out

        funcs0 = (results[0].get("sensitivities") or {}).get("functions") or []
        mass_f = next((f for f in funcs0 if f["name"] == "mass"), None)
        mass = float(results[0]["mass"]) if mass_f is None else float(mass_f["value"])
        mass_grad = group_grad(0, mass_f["gradient"] if mass_f else None)
        ks = []
        for k, r in enumerate(results):
            for f in (r.get("sensitivities") or {}).get("functions") or []:
                if f["name"] == "mass":
                    continue
                ks.append({"job": k, "component": f["component"], "value": float(f["value"]), "grad": group_grad(k, f.get("gradient"))})
        rm = results[self.modes_job]
        freqs = [float(v) for v in rm.get("natural_frequencies") or []]
        fs = rm.get("frequency_sensitivities") or []
        f1 = freqs[0] if freqs else float("nan")
        f1_grad = group_grad(self.modes_job, fs[0]["gradient"]) if fs else np.zeros(ng)
        out = {
            "label": label, "thicknesses": None if t is None else [float(v) for v in t], "seconds": time.time() - t_start,
            "mass": mass, "mass_structure": float(results[0].get("mass_structure", mass)), "mass_grad": mass_grad,
            "ks": ks, "f1": f1, "f1_grad": f1_grad, "frequencies": freqs,
            # Airframe modes only (2026-12-12): structural_fea_tacs.py leaves
            # modes with little skin/mass-item participation -- a rib's own
            # plate mode -- out of natural_frequencies and lists them here.
            "local_modes": rm.get("local_modes") or [],
            "balanced": all(bool(r.get("balanced")) for r in results),
            "warnings": [w for r in results for w in (r.get("warnings") or [])],
            "unmatched": unmatched,
            "max_von_mises": [float(r.get("max_von_mises", 0.0)) for r in results],
            "load_factor_at_cg": [float(r.get("load_factor_at_cg", 0.0)) for r in results],
        }
        self.cache[key] = out
        worst = max(ks, key=lambda e: e["value"]) if ks else {"value": 0.0, "component": "-", "job": 0}
        feasible = worst["value"] <= self.ks_limit * (1.0 + 1e-3) and (not np.isfinite(f1) or f1 >= self.f_min * (1.0 - 1e-3))
        self.history.append({"label": label, "thicknesses": out["thicknesses"], "seconds": out["seconds"], "mass": mass, "mass_structure": out["mass_structure"],
                             "worst_ks": worst["value"], "worst_component": worst["component"], "worst_job": worst["job"], "f1": f1, "frequencies": freqs,
                             "feasible": feasible, "balanced": out["balanced"]})
        if t is not None and feasible and (self.best is None or mass < self.best["mass"]):
            self.best = out
        self._flush()
        _log("  eval %3d %-13s mass %.4f kg  worst KS %.4f (job %d, %s)  f1 %.3f Hz  %.1f s%s" % (
            len(self.history), label or "", mass, worst["value"], worst["job"], str(worst["component"]).replace("BoolOp 1 / ", ""), f1, out["seconds"],
            "" if out["balanced"] else "  NOT BALANCED"))
        return out

    def _flush(self):
        with open(os.path.join(self.out_dir, "history.json"), "w", encoding="utf-8") as f:
            json.dump({"jobs": self.jobs, "groups": self.group_names, "ks_limit": self.ks_limit, "f_min": self.f_min, "history": self.history,
                       "best_feasible": None if self.best is None else {"mass": self.best["mass"], "thicknesses": self.best["thicknesses"]}}, f, indent=1)

    # ---- SLSQP in LOG thicknesses, with a move limit and a restoration phase (2026-12-08) ----
    #
    # The variable SLSQP sees is y = ln(t / T_REF). A step of 0.1 in y is a 10%
    # change of every group alike, whether it sits at 0.2 mm or 2 mm, so one
    # linearisation serves all of them and the lower bound is approached, not
    # hit. In millimetres (the 2026-12-01 scheme) the first step from a warm
    # start threw the thin skins onto their floors, the first mode fell to 3.9
    # Hz, and every remaining iteration was a line-search backtrack that never
    # regained feasibility: every sizing of opt5 and opt6 ended at the
    # iteration cap (status 9) and the driver fell back to the warm start.
    # TACS itself is untouched -- it is handed t, and its df/dt is chain-ruled
    # here: df/dy = t df/dt.
    T_REF = 1.0e-3

    def _t(self, y):
        return self.T_REF * np.exp(np.asarray(y, dtype=np.float64))

    def _y(self, t):
        return np.log(np.maximum(np.asarray(t, dtype=np.float64), 1e-7) / self.T_REF)

    def objective(self, y):
        return self.evaluate(self._t(y))["mass"]

    def objective_grad(self, y):
        t = self._t(y)
        return self.evaluate(t)["mass_grad"] * t

    def ks_constraints(self, y):
        e = self.evaluate(self._t(y))
        return np.array([self.ks_limit - k["value"] for k in e["ks"]])

    def ks_jac(self, y):
        t = self._t(y)
        e = self.evaluate(t)
        return np.array([-k["grad"] * t for k in e["ks"]])

    def f_constraint(self, y):
        e = self.evaluate(self._t(y))
        return np.array([(e["f1"] - self.f_min) / self.f_min if np.isfinite(e["f1"]) else 1.0])

    def f_jac(self, y):
        t = self._t(y)
        e = self.evaluate(t)
        return np.array([e["f1_grad"] * t / self.f_min if np.isfinite(e["f1"]) else np.zeros(len(y))])

    def _is_feasible(self, e):
        worst = max((k["value"] for k in e["ks"]), default=0.0)
        f_ok = not np.isfinite(e["f1"]) or e["f1"] >= self.f_min * (1.0 - 1e-3)
        return worst <= self.ks_limit * (1.0 + 1e-3) and f_ok

    # The restoration objective: the squared constraint VIOLATION, smooth and
    # zero exactly on the feasible set, with bounds only -- no inequalities in
    # SLSQP's subproblem, so it cannot be inequality-infeasible inside a box
    # (the first restoration, "stay near y0 under the real constraints", sat
    # on one point for 15 evaluations when the box could not reach feasibility).
    def violation(self, y):
        e = self.evaluate(self._t(y))
        v = [max(0.0, k["value"] - self.ks_limit) / self.ks_limit for k in e["ks"]]
        vf = max(0.0, (self.f_min - e["f1"]) / self.f_min) if np.isfinite(e["f1"]) and self.f_min > 0.0 else 0.0
        return 0.5 * float(np.dot(v, v)) + 0.5 * vf * vf

    def violation_grad(self, y):
        t = self._t(y)
        e = self.evaluate(t)
        g = np.zeros(len(y))
        for k in e["ks"]:
            v = max(0.0, k["value"] - self.ks_limit) / self.ks_limit
            if v > 0.0:
                g += v * k["grad"] * t / self.ks_limit
        if np.isfinite(e["f1"]) and self.f_min > 0.0:
            vf = max(0.0, (self.f_min - e["f1"]) / self.f_min)
            if vf > 0.0:
                g -= vf * e["f1_grad"] * t / self.f_min
        return g

    def run(self, max_iter, ftol, move_limit=0.2, restore=True):
        """Minimise the mass from the warm start in log thicknesses, in a
        sequence of MOVE-LIMITED boxes: each SLSQP call may change no group by
        more than the box (20% at first, widening by 1.5 each time the solution
        presses on the box, to a factor 2), and is re-centred and continued
        while it does press, within the shared iteration budget. A warm start
        that is INFEASIBLE (every perturbed design of the outer loop: the
        planform moved, the thicknesses did not) first goes through a
        RESTORATION phase: the nearest feasible point in log space (minimise
        0.5 |y - y0|^2 under the real constraints), so the mass phase starts
        from a feasible point instead of SLSQP's merit function having to find
        one along its own line search. The iteration cap stays as the safety
        net; the convergence criterion (ftol, on the mass) is meant to be the
        normal exit."""
        if minimize is None:
            raise SystemExit("scipy is needed: micromamba install -n tacs scipy")
        lo = np.array([max(self.lo(g), 1e-7) for g in self.group_names])
        hi = np.array([self.hi(g) for g in self.group_names])
        t0 = np.minimum(np.maximum(np.asarray(self.t0, dtype=np.float64), lo), hi)
        y_lo, y_hi = self._y(lo), self._y(hi)
        y = self._y(t0)
        cons = [{"type": "ineq", "fun": self.ks_constraints, "jac": self.ks_jac}]
        if self.f_min > 0.0:
            cons.append({"type": "ineq", "fun": self.f_constraint, "jac": self.f_jac})
        _log("SLSQP in log thicknesses from %s mm (move limit %.0f%% per box, restoration %s)"
             % (", ".join("%.3g" % v for v in 1e3 * t0), 100 * move_limit, "on" if restore else "off"))
        phases = []
        iters_left = int(max_iter)
        delta = float(np.log1p(move_limit))
        delta_max = float(np.log(2.0))

        def box(center, d):
            return [(float(max(a, c - d)), float(min(b, c + d))) for a, b, c in zip(y_lo, y_hi, center)]

        def record(name, res, d):
            phases.append({"phase": name, "status": int(res.status), "message": str(res.message), "nit": int(res.nit),
                           "box_fraction": float(np.expm1(d))})
            _log("  %s: %s (status %d, %d iteration(s))" % (name, res.message, res.status, res.nit))

        start = self.evaluate(t0, label="start")
        res = None
        if restore and not self._is_feasible(start) and iters_left > 0:
            # Drive the squared constraint violation to zero (violation /
            # violation_grad: bounds only, so the subproblem is always
            # feasible), in widening boxes re-centred on each round's result.
            # Two earlier forms failed on the 0.3 mm start of 2026-12-08: one
            # box of 40% sat on its edge, and "nearest point under the real
            # constraints" re-evaluated one point 15 times because the
            # linearised inequalities could not be met inside the box. At most
            # half the iteration budget.
            # Short rounds (3 iterations) in the widest box, re-centred each
            # time, for as long as the point is infeasible: a long round sat
            # on the box edge for its whole budget and the widening never
            # happened. The mass phase is pointless on an infeasible point, so
            # restoration may use the whole budget if it has to.
            d = delta_max
            current = start
            round_r = 0
            while iters_left > 0 and not self._is_feasible(current) and round_r < 8:
                round_r += 1
                res = minimize(self.violation, y, jac=self.violation_grad, method="SLSQP",
                               bounds=box(y, d), options={"maxiter": min(iters_left, 3), "ftol": 1e-10, "disp": False})
                record("restoration %d" % round_r, res, d)
                iters_left -= max(int(res.nit), 1)
                y = np.asarray(res.x, dtype=np.float64)
                current = self.evaluate(self._t(y))
            if not self._is_feasible(current):
                _log("  restoration did not reach feasibility within the budget (worst KS %.3f, f1 %.3f Hz): no mass phase"
                     % (max((k["value"] for k in current["ks"]), default=0.0), current["f1"]))
                iters_left = 0
        rounds = 0
        while iters_left > 0 and rounds < 6:
            rounds += 1
            b = box(y, delta)
            res = minimize(self.objective, y, jac=self.objective_grad, method="SLSQP", bounds=b, constraints=cons,
                           options={"maxiter": iters_left, "ftol": ftol, "disp": False})
            record("mass, box %d" % rounds, res, delta)
            iters_left -= max(int(res.nit), 1)
            y_new = np.asarray(res.x, dtype=np.float64)
            # pressing on the box (not on a true bound) means the step wanted to be
            # longer: re-centre, widen, continue
            pressing = any(abs(v - edge) < 1e-9 and abs(edge - true) > 1e-9
                           for v, (lo_b, hi_b), lo_t, hi_t in zip(y_new, b, y_lo, y_hi) for edge, true in ((lo_b, lo_t), (hi_b, hi_t)))
            y = y_new
            if not pressing:
                break
            delta = min(delta * 1.5, delta_max)
        final = self.evaluate(self._t(y), label="final")
        if self.best is not None and (not self._is_feasible(final) or self.best["mass"] < final["mass"]):
            worst = max((k["value"] for k in final["ks"]), default=0.0)
            _log("SLSQP's last point: worst KS %.4f, f1 %.3f Hz at %.4f kg; reporting the best feasible iterate instead (%.4f kg)" % (worst, final["f1"], final["mass"], self.best["mass"]))
            final = self.evaluate(np.array(self.best["thicknesses"]), label="best feasible")
        # the summary carries the LAST phase's status and the total iterations
        res.nit = int(sum(p["nit"] for p in phases))
        res.phases = phases
        return res, final

    def write(self, res, final):
        base = self.history[0]
        worst = max(final["ks"], key=lambda e: e["value"]) if final["ks"] else {"value": 0.0, "component": "-", "job": 0}
        feasible = worst["value"] <= self.ks_limit * (1.0 + 1e-3) and (not np.isfinite(final["f1"]) or final["f1"] >= self.f_min * (1.0 - 1e-3))
        per_job = []
        for k in range(len(self.jobs)):
            ks_k = [e for e in final["ks"] if e["job"] == k]
            w = max(ks_k, key=lambda e: e["value"]) if ks_k else None
            per_job.append({"job": self.jobs[k], "worst_ks": None if w is None else w["value"], "worst_component": None if w is None else w["component"],
                            "load_factor_at_cg": final["load_factor_at_cg"][k], "max_von_mises": final["max_von_mises"][k]})
        out = {
            "ok": True, "feasible": feasible, "ks_limit": self.ks_limit, "f_min": self.f_min,
            "mass": final["mass"], "mass_structure": final["mass_structure"], "mass_baseline": base["mass"], "mass_structure_baseline": base["mass_structure"],
            "thicknesses": {g: float(v) for g, v in zip(self.group_names, final["thicknesses"] or self.t0)},
            "thicknesses_start": {g: float(v) for g, v in zip(self.group_names, self.t0)},
            "thicknesses_job": self.t_job,
            "members": {g: [{"job": k, "region": rid, "kind": kind} for (k, rid, kind) in self.members[g]] for g in self.group_names},
            "worst_ks": worst["value"], "worst_component": worst["component"], "worst_job": worst["job"],
            "f1": final["f1"], "frequencies": final["frequencies"], "f1_baseline": base["f1"],
            "per_job": per_job, "ks": [{"job": k["job"], "component": k["component"], "value": k["value"]} for k in final["ks"]],
            "slsqp": {"status": int(res.status), "message": str(res.message), "nit": int(res.nit), "success": bool(res.success),
                      "variables": "log thickness", "phases": getattr(res, "phases", [])},
            "evaluations": len(self.history), "seconds": sum(h["seconds"] for h in self.history),
            "warnings": final["warnings"], "balanced": final["balanced"],
        }
        with open(os.path.join(self.out_dir, "sizing.json"), "w", encoding="utf-8") as f:
            json.dump(out, f, indent=1)
        lines = ["multi-case sizing: %d job(s), KS <= %g, f1 >= %g Hz" % (len(self.jobs), self.ks_limit, self.f_min),
                 "SLSQP: %s (status %d, %d iterations, %d evaluations; log thicknesses, %d phase(s): %s)" % (
                     res.message, res.status, res.nit, len(self.history), len(getattr(res, "phases", [])),
                     "; ".join("%s -> status %d in %d" % (p["phase"], p["status"], p["nit"]) for p in getattr(res, "phases", []))),
                 "mass %.4f kg -> %.4f kg (%+.2f%%); worst KS %.4f (%s, job %d); f1 %.3f -> %.3f Hz; %s" % (
                     base["mass"], final["mass"], 100 * (final["mass"] / base["mass"] - 1), worst["value"], str(worst["component"]).replace("BoolOp 1 / ", ""), worst["job"],
                     base["f1"], final["f1"], "FEASIBLE" if feasible else "NOT FEASIBLE"),
                 "", "%-28s %10s %10s" % ("group", "from mm", "to mm")]
        for g, a, b in zip(self.group_names, self.t0, final["thicknesses"] or self.t0):
            lines.append("%-28s %10.3f %10.3f" % (g, 1e3 * a, 1e3 * b))
        text = "\n".join(lines)
        _log(text)
        with open(os.path.join(self.out_dir, "summary.txt"), "w", encoding="utf-8") as f:
            f.write(text + "\n")
        self._flush()
        return out


def main(argv):
    args = list(argv[1:])
    if not args:
        print(__doc__)
        return 2
    jobs, groups_path, out_dir, start_path = [], None, None, None
    ks_limit, f_min, modes_job, n_modes, t_min, t_max, max_iter, ftol, workers = 1.0, 6.0, 0, 3, 0.0003, 0.01, 15, 1e-4, 0
    move_limit, restore = 0.2, True
    while args:
        a = args.pop(0)
        if a == "--jobs":
            while args and not args[0].startswith("--"):
                jobs.append(args.pop(0))
        elif a == "--groups":
            groups_path = args.pop(0)
        elif a == "--out":
            out_dir = args.pop(0)
        elif a == "--start":
            start_path = args.pop(0)
        elif a == "--ks-limit":
            ks_limit = float(args.pop(0))
        elif a == "--f-min":
            f_min = float(args.pop(0))
        elif a == "--modes-job":
            modes_job = int(args.pop(0))
        elif a == "--modes":
            n_modes = int(args.pop(0))
        elif a == "--t-min":
            t_min = float(args.pop(0))
        elif a == "--t-max":
            t_max = float(args.pop(0))
        elif a == "--max-iter":
            max_iter = int(args.pop(0))
        elif a == "--ftol":
            ftol = float(args.pop(0))
        elif a == "--workers":
            workers = int(args.pop(0))   # 0: one per job, capped at the core count; 1: serial
        elif a == "--move-limit":
            move_limit = float(args.pop(0))   # the first box, as a fraction of each thickness (0.2 = 20%)
        elif a == "--no-restore":
            restore = False
        else:
            raise SystemExit("unknown option %s" % a)
    if not jobs or not groups_path or not out_dir:
        raise SystemExit("--jobs, --groups and --out are required")
    with open(groups_path, "r", encoding="utf-8-sig") as f:
        groups = json.load(f)
    start = None
    if start_path:
        with open(start_path, "r", encoding="utf-8-sig") as f:
            start = json.load(f)
    s = MultiCaseSizing(jobs, groups, out_dir, ks_limit, f_min, modes_job, n_modes, t_min, t_max, start, workers=workers)
    try:
        res, final = s.run(max_iter, ftol, move_limit=move_limit, restore=restore)
        s.write(res, final)
    finally:
        if s.pool is not None:
            s.pool.shutdown(wait=True, cancel_futures=True)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
