"""Minimum-mass thickness sizing over SEVERAL load cases at once, with a
frequency floor, on TACS's adjoint gradients (2026-12-01; the one-case tool
is tacs_thickness_opt.py, whose scheme this keeps).

    python tacs_range_sizing.py --jobs <dir> [<dir> ...] --groups <groups.json> --out <dir>
                                [--start <thicknesses.json>] [--ks-limit 1.0] [--f-min 6.0]
                                [--modes-job 0] [--modes 3] [--t-min 0.0003] [--t-max 0.01]
                                [--max-iter 15] [--ftol 1e-4] [--workers N]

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

    # ---- SLSQP in millimetres ----
    def objective(self, x):
        return self.evaluate(x * 1e-3)["mass"]

    def objective_grad(self, x):
        return self.evaluate(x * 1e-3)["mass_grad"] * 1e-3

    def ks_constraints(self, x):
        e = self.evaluate(x * 1e-3)
        return np.array([self.ks_limit - k["value"] for k in e["ks"]])

    def ks_jac(self, x):
        e = self.evaluate(x * 1e-3)
        return np.array([-k["grad"] * 1e-3 for k in e["ks"]])

    def f_constraint(self, x):
        e = self.evaluate(x * 1e-3)
        return np.array([(e["f1"] - self.f_min) / self.f_min if np.isfinite(e["f1"]) else 1.0])

    def f_jac(self, x):
        e = self.evaluate(x * 1e-3)
        return np.array([e["f1_grad"] * 1e-3 / self.f_min if np.isfinite(e["f1"]) else np.zeros(len(x))])

    def run(self, max_iter, ftol):
        if minimize is None:
            raise SystemExit("scipy is needed: micromamba install -n tacs scipy")
        x0 = np.array([min(max(v, self.lo(g)), self.hi(g)) for v, g in zip(self.t0, self.group_names)]) * 1e3
        bounds = [(self.lo(g) * 1e3, self.hi(g) * 1e3) for g in self.group_names]
        cons = [{"type": "ineq", "fun": self.ks_constraints, "jac": self.ks_jac}]
        if self.f_min > 0.0:
            cons.append({"type": "ineq", "fun": self.f_constraint, "jac": self.f_jac})
        _log("SLSQP from %s mm" % ", ".join("%.3g" % v for v in x0))
        res = minimize(self.objective, x0, jac=self.objective_grad, method="SLSQP", bounds=bounds, constraints=cons,
                       options={"maxiter": max_iter, "ftol": ftol, "disp": True})
        final = self.evaluate(res.x * 1e-3, label="final")
        worst = max((k["value"] for k in final["ks"]), default=0.0)
        f_ok = not np.isfinite(final["f1"]) or final["f1"] >= self.f_min * (1.0 - 1e-3)
        if self.best is not None and (worst > self.ks_limit * (1.0 + 1e-3) or not f_ok or self.best["mass"] < final["mass"]):
            _log("SLSQP's last point: worst KS %.4f, f1 %.3f Hz at %.4f kg; reporting the best feasible iterate instead (%.4f kg)" % (worst, final["f1"], final["mass"], self.best["mass"]))
            final = self.evaluate(np.array(self.best["thicknesses"]), label="best feasible")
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
            "slsqp": {"status": int(res.status), "message": str(res.message), "nit": int(res.nit), "success": bool(res.success)},
            "evaluations": len(self.history), "seconds": sum(h["seconds"] for h in self.history),
            "warnings": final["warnings"], "balanced": final["balanced"],
        }
        with open(os.path.join(self.out_dir, "sizing.json"), "w", encoding="utf-8") as f:
            json.dump(out, f, indent=1)
        lines = ["multi-case sizing: %d job(s), KS <= %g, f1 >= %g Hz" % (len(self.jobs), self.ks_limit, self.f_min),
                 "SLSQP: %s (status %d, %d iterations, %d evaluations)" % (res.message, res.status, res.nit, len(self.history)),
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
        res, final = s.run(max_iter, ftol)
        s.write(res, final)
    finally:
        if s.pool is not None:
            s.pool.shutdown(wait=True, cancel_futures=True)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
