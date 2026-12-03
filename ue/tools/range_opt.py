"""Aerostructural range optimisation of an electric aircraft (2026-12-01).

    python range_opt.py --project <baseline.yaml> --out <dir> --groups <groups.json>
                        [--max-evals 60] [--budget-hours 10] [--passes 2] [--weight-tol 0.02]
                        [--ue <UnrealEditor-Cmd.exe>] [--uproject <AerotelicUE.uproject>]
                        [--sizing-max-iter 12] [--f-min 6] [--no-sizing] [--baseline-only]

THE OBJECTIVE. For a battery-electric aircraft the Breguet range is
R = eta E_batt / (m g) x L/D: with the propulsive efficiency and the battery
energy fixed (Matt's assumption), range goes as (L/D) / m. The driver
minimises J = (m / (L/D)) / (m0 / (L/D)0) -- the inverse of the range
relative to the baseline -- plus penalties for what the design must not do
(an untrimmable case, a failure index above 1, a first mode below 6 Hz, a
variable past its bound). m is the sized airframe plus the point masses
(battery, motors: fixed); L/D is the cruise lift over the Trefftz-plane
induced drag of the configuration's span loading plus the flat-plate
skin friction, both from the panel method at the cruise speed, trimmed at
1 g about the mass centre.

THE VARIABLES (seven, the simplex's): the main wing's semi-span scale,
chord scales at the root and the tip (anchored on the quarter-chord line),
twist pole increments at mid-span and the tip, the tailplane's chord
scale, and the cruise speed (so the optimiser flies at the best L/D of
each design rather than at a speed chosen here). The structure's
thicknesses are sized INSIDE each evaluation by SLSQP on TACS's adjoint
gradients (tacs_range_sizing.py) to the four V-n cases and the frequency
floor, so the simplex sees a structure already sized for every planform it
tries -- the thickness groups are the groups file's.

THE OPTIMISER is Nelder & Mead's downhill simplex exactly as
core/src/tools/span_load_optimizer.cpp runs it (reflection 1, expansion 2,
contraction 0.5, shrink 0.5): the evaluation is a noisy black box (meshes
and seams move with every parameter) and gradient-free is the honest
choice at this cost (~6-10 minutes per evaluation).

ONE EVALUATION: (1) AerotelicRangeEval (a UE commandlet) applies the
design with the current sized thicknesses, weighs it, recomputes the V-n
corners for that weight (Case 1 at V_A and n_max, Case 2 at 1.5 V_A and
n_max, Case 3 at 1.5 V_A and n_min, Case 4 at the negative stall line and
n_min), trims the four cases (|C_m| < 0.05) and the cruise, builds and
solves the four FEA models on TACS keeping the job directories; (2)
tacs_range_sizing.py sizes the thickness groups on those jobs; (3) when
the sized weight differs from the one the trims used by more than
--weight-tol, (1) and (2) run again with the sized thicknesses (--passes).
Every evaluation is cached in <out>/evaluations.json, so a run that was
interrupted resumes where it was (the simplex is re-driven through the
cache, which costs nothing).

Writes <out>/eval_NNN/ per evaluation (design.json, result.json, the FEA
jobs, sizing/), <out>/history.csv, <out>/best/ (the best feasible design's
project file and a summary) and <out>/report.md at the end.
"""

import csv
import json
import math
import os
import shutil
import subprocess
import sys
import time

# numpy's DLLs live in the environment's Library\bin, on PATH only inside
# an activated environment (gmsh_common's bootstrap).
_lib_bin = os.path.join(sys.prefix, "Library", "bin")
if os.path.isdir(_lib_bin):
    os.environ["PATH"] = _lib_bin + os.pathsep + os.environ.get("PATH", "")
    if hasattr(os, "add_dll_directory"):
        os.add_dll_directory(_lib_bin)
import numpy as np  # noqa: E402

TOOLS = os.path.dirname(os.path.abspath(__file__))
UE_CMD = r"C:\Program Files\Epic Games\UE_5.8\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
UPROJECT = os.path.normpath(os.path.join(TOOLS, "..", "AerotelicUE.uproject"))
TACS_PYTHON = "~/micromamba/envs/tacs/bin/python"

# The design vector: name, lower, upper, initial simplex step, baseline value.
VARIABLES = [
    ("span_scale", 0.70, 1.50, 0.15, 1.0),
    ("chord_scale_root", 0.60, 1.50, 0.15, 1.0),
    ("chord_scale_tip", 0.40, 1.50, 0.15, 1.0),
    ("twist_add_mid", -8.0, 8.0, 2.0, 0.0),
    ("twist_add_tip", -8.0, 8.0, 2.0, 0.0),
    ("ht_chord_scale", 0.60, 1.40, 0.15, 1.0),
    # The cruise speed as a ratio k = V_C / V_A (2026-12-02): bounded to the
    # V-n diagram's cruise band, it sets the cruise lift coefficient
    # CL_max/(k^2 n_max), so the optimiser flies each design within a
    # sensible operating-CL window rather than at an absolute speed.
    ("v_c_k", 0.75, 1.30, 0.12, 1.0),
]
G0 = 9.80665


def log(msg):
    print(time.strftime("%H:%M:%S ") + msg, flush=True)


def to_wsl(path):
    p = os.path.abspath(path).replace("\\", "/")
    return "/mnt/" + p[0].lower() + p[2:]


# ---- the Trefftz-plane induced drag of a binned span loading ----

def trefftz(y, l_over_q, span, area, n_terms=8):
    """Glauert's series fitted to l/q(y): (l/q)(theta) = 4 b sum A_n sin(n theta),
    y = -(b/2) cos theta; C_L = pi AR A_1, C_Di = pi AR sum n A_n^2 (odd n: the
    loading is symmetric). Returns (C_L, C_Di, e = A_1^2 / sum n A_n^2, A)."""
    y = np.asarray(y, dtype=np.float64)
    l = np.asarray(l_over_q, dtype=np.float64)
    b = float(span)
    if not b > 0.0 or not area > 0.0 or len(y) < 4:
        return float("nan"), float("nan"), float("nan"), []
    eta = np.clip(-2.0 * y / b, -1.0, 1.0)
    theta = np.arccos(eta)
    ns = np.arange(1, 2 * n_terms, 2)
    M = np.array([[4.0 * b * math.sin(n * t) for n in ns] for t in theta])
    A, _, _, _ = np.linalg.lstsq(M, l, rcond=None)
    ar = b * b / area
    cl = math.pi * ar * A[0]
    cdi = math.pi * ar * float(np.sum(ns * A * A))
    e = A[0] ** 2 / float(np.sum(ns * A * A)) if np.sum(ns * A * A) > 0 else float("nan")
    return cl, cdi, e, [float(a) for a in A]


# ---- one evaluation ----

class Evaluator:
    def __init__(self, args, groups):
        self.args = args
        self.groups = groups
        self.out = os.path.abspath(args.out)
        os.makedirs(self.out, exist_ok=True)
        self.cache_path = os.path.join(self.out, "evaluations.json")
        self.state_path = os.path.join(self.out, "state.json")
        self.cache = self._load(self.cache_path, {"evaluations": []})
        self.state = self._load(self.state_path, {"thicknesses": None, "trim_start": None, "reference": None})
        self.n_eval = len(self.cache["evaluations"])
        # The cached measures re-scored with the current penalty weights, so a
        # resumed run is consistent with itself.
        for e in self.cache["evaluations"]:
            if e.get("measure") is not None:
                e["J"] = self.objective(e["measure"])
        self.extra = None
        if args.extra_design:
            with open(args.extra_design, "r", encoding="utf-8-sig") as f:
                self.extra = json.load(f)

    @staticmethod
    def _load(path, default):
        if os.path.isfile(path):
            with open(path, "r", encoding="utf-8") as f:
                return json.load(f)
        return default

    def _save(self):
        with open(self.cache_path, "w", encoding="utf-8") as f:
            json.dump(self.cache, f, indent=1)
        with open(self.state_path, "w", encoding="utf-8") as f:
            json.dump(self.state, f, indent=1)

    @staticmethod
    def key(x):
        return ",".join("%.6g" % v for v in x)

    def find(self, x):
        k = self.key(x)
        for e in self.cache["evaluations"]:
            if e["key"] == k:
                return e
        return None

    # ---- the design file ----
    def design_json(self, x, thicknesses, trim_start):
        v = dict(zip([n for n, *_ in VARIABLES], x))
        d = {
            "wing": {"entity": "Wing", "span_scale": v["span_scale"], "chord_scale_root": v["chord_scale_root"], "chord_scale_tip": v["chord_scale_tip"],
                     "twist_add_mid": v["twist_add_mid"], "twist_add_tip": v["twist_add_tip"]},
            "ht": {"entity": "HT", "chord_scale": v["ht_chord_scale"]},
            "cruise": {"k": v["v_c_k"], "bins": 40},
            "tolerances": {"cm": 0.05},
            "skins": {}, "wing_structures": {}, "frame_structures": {},
        }
        # Fixed entries every design carries (--extra-design): e.g. the
        # material of bodies the file leaves without one, default trim
        # starting points, trim settings.
        for key, val in (self.extra or {}).items():
            if isinstance(val, dict) and isinstance(d.get(key), dict):
                d[key].update(json.loads(json.dumps(val)))
            else:
                d[key] = json.loads(json.dumps(val))
        # The last evaluation's trimmed states as this one's starting points.
        if trim_start:
            d.setdefault("trim_start", {}).update(trim_start)
        if thicknesses:
            for g, t in thicknesses.items():
                apply = self.groups.get(g, {}).get("apply", {})
                for skin in apply.get("skins", []):
                    if isinstance(d["skins"].get(skin), dict):
                        d["skins"][skin]["thickness"] = t
                    else:
                        d["skins"][skin] = t
                for ent in apply.get("wing_ribs", []):
                    d["wing_structures"].setdefault(ent, {})["ribs"] = t
                for ent in apply.get("wing_spars", []):
                    d["wing_structures"].setdefault(ent, {}).setdefault("spars", {})["*"] = t
                for ent in apply.get("frames", []):
                    d["frame_structures"].setdefault(ent, {})["frames"] = t
                for ent in apply.get("stringers", []):
                    d["frame_structures"].setdefault(ent, {})["stringers"] = t
        return d

    # ---- the two external steps ----
    def run_ue(self, design_path, out_dir):
        cmd = [self.args.ue, self.args.uproject, "-run=AerotelicRangeEval", "-RangeProject=" + os.path.abspath(self.args.project),
               "-Design=" + design_path, "-Out=" + out_dir, "-unattended", "-nullrhi", "-nosplash", "-stdout", "-FullStdOutLogOutput"]
        if self.args.no_sizing:
            cmd.append("-NoFea")
        t0 = time.time()
        with open(os.path.join(out_dir, "ue_log.txt"), "w", encoding="utf-8", errors="replace") as logf:
            try:
                rc = subprocess.run(cmd, stdout=logf, stderr=subprocess.STDOUT, timeout=self.args.ue_timeout).returncode
            except subprocess.TimeoutExpired:
                log("  UE evaluation timed out after %.0f s" % (time.time() - t0))
                return None, time.time() - t0
        path = os.path.join(out_dir, "result.json")
        if not os.path.isfile(path):
            log("  UE evaluation wrote no result (exit %s)" % rc)
            return None, time.time() - t0
        with open(path, "r", encoding="utf-8-sig") as f:
            return json.load(f), time.time() - t0

    def run_sizing(self, jobs, out_dir, start):
        size_dir = os.path.join(out_dir, "sizing")
        os.makedirs(size_dir, exist_ok=True)
        start_path = None
        if start:
            start_path = os.path.join(size_dir, "start.json")
            with open(start_path, "w", encoding="utf-8") as f:
                json.dump(start, f)
        groups_path = os.path.join(size_dir, "groups.json")
        with open(groups_path, "w", encoding="utf-8") as f:
            json.dump({g: {k: v for k, v in spec.items() if k != "apply"} for g, spec in self.groups.items()}, f)
        parts = ["cd %s" % to_wsl(TOOLS), "%s -u tacs_range_sizing.py --jobs %s --groups %s --out %s --ks-limit 1.0 --f-min %g --modes-job 0 --modes 3 --max-iter %d --ftol %g%s" % (
            TACS_PYTHON, " ".join(to_wsl(j) for j in jobs), to_wsl(groups_path), to_wsl(size_dir), self.args.f_min, self.args.sizing_max_iter, self.args.sizing_ftol,
            (" --start " + to_wsl(start_path)) if start_path else "")]
        script = os.path.join(size_dir, "run.sh")
        with open(script, "w", encoding="utf-8", newline="\n") as f:
            f.write("#!/bin/sh\nset -e\n" + " && ".join(parts) + "\n")
        t0 = time.time()
        with open(os.path.join(size_dir, "log.txt"), "w", encoding="utf-8", errors="replace") as logf:
            try:
                rc = subprocess.run(["wsl", "-e", "sh", to_wsl(script)], stdout=logf, stderr=subprocess.STDOUT, timeout=self.args.sizing_timeout).returncode
            except subprocess.TimeoutExpired:
                log("  sizing timed out after %.0f s" % (time.time() - t0))
                return None, time.time() - t0
        path = os.path.join(size_dir, "sizing.json")
        if not os.path.isfile(path):
            log("  sizing wrote no result (exit %s); see %s" % (rc, os.path.join(size_dir, "log.txt")))
            return None, time.time() - t0
        with open(path, "r", encoding="utf-8-sig") as f:
            return json.load(f), time.time() - t0

    # ---- the figures of merit from one UE result + one sizing ----
    def measure(self, ue, sizing):
        m = {"penalty": 0.0, "notes": []}
        air = ue.get("airframe") or {}
        m["mass_trim"] = float(air.get("mass_kg", float("nan")))
        m["v_a"] = (ue.get("vn") or {}).get("v_a")
        # the four cases
        cases = ue.get("cases") or []
        m["cases"] = []
        for c in cases:
            cc = {"name": c.get("name"), "speed": c.get("speed"), "n": c.get("load_factor"), "ok": bool(c.get("ok")), "converged": bool(c.get("converged")),
                  "alpha": c.get("alpha"), "delta": c.get("delta"), "cl": c.get("cl"), "cl_required": c.get("cl_required"), "cm": c.get("cm"),
                  "lift_error": c.get("lift_error"), "solves": c.get("solves"), "note": c.get("note", "")}
            fea = c.get("fea") or {}
            cc["fea_ok"] = bool(fea.get("ok"))
            cc["fea_error"] = fea.get("error", "")
            cc["load_factor_at_cg"] = fea.get("load_factor_at_cg")
            cc["frequencies"] = fea.get("natural_frequencies") or []
            if not cc["ok"]:
                m["penalty"] += 3.0
                m["notes"].append("%s: no trim (%s)" % (cc["name"], cc["note"]))
            else:
                if not cc["converged"]:
                    # A load case short of its trim is a slightly wrong load
                    # (the inertia relief absorbs the residual moment), not a
                    # design failure: a small penalty, a tiebreaker. Case 1
                    # of my_drone wanders between |C_m| 0.03 and 0.10 at the
                    # same design, so a heavy weight here would be noise.
                    pen = 1.0 * abs(cc["lift_error"] or 0.0) + 0.5 * max(0.0, abs(cc["cm"] or 0.0) - 0.05)
                    m["penalty"] += pen
                    m["notes"].append("%s: trim not converged (lift %+.1f%%, Cm %.3f)" % (cc["name"], 100 * (cc["lift_error"] or 0), cc["cm"] or 0))
                if not cc["fea_ok"] and not self.args.no_sizing:
                    m["penalty"] += 3.0
                    m["notes"].append("%s: FEA failed (%s)" % (cc["name"], cc["fea_error"][:120]))
            m["cases"].append(cc)
        if len(cases) < 4:
            m["penalty"] += 3.0 * (4 - len(cases))
        # cruise
        cr = ue.get("cruise") or {}
        m["cruise"] = {"speed": cr.get("speed"), "ok": bool(cr.get("ok")), "converged": bool(cr.get("converged")), "alpha": cr.get("alpha"), "delta": cr.get("delta"),
                       "cl": cr.get("cl"), "cm": cr.get("cm"), "cd_pressure": cr.get("cd_pressure"), "cd_friction": cr.get("cd_friction"), "l_over_d_panel": cr.get("l_over_d_panel"),
                       "lift_error": cr.get("lift_error"), "solves": cr.get("solves"), "note": cr.get("note", "")}
        if not m["cruise"]["ok"]:
            m["penalty"] += 5.0
            m["notes"].append("cruise: no trim (%s)" % m["cruise"]["note"])
            m["l_over_d"] = float("nan")
        else:
            if not m["cruise"]["converged"]:
                m["penalty"] += 1.0 * abs(m["cruise"]["lift_error"] or 0.0) + 0.5 * max(0.0, abs(m["cruise"]["cm"] or 0.0) - 0.05)
                m["notes"].append("cruise: trim not converged (lift %+.1f%%)" % (100 * (m["cruise"]["lift_error"] or 0)))
            sl = cr.get("span_loading") or {}
            span = float(air.get("wing_span") or (sl.get("y_max", 0) - sl.get("y_min", 0)))
            s_ref = float(air.get("reference_area_si") or 1.0)
            cl_t, cdi, e, A = trefftz(sl.get("y", []), sl.get("l_over_q", []), span, s_ref)
            m["cruise"]["cl_trefftz"] = cl_t
            m["cruise"]["cd_induced_trefftz"] = cdi
            m["cruise"]["span_efficiency"] = e
            m["cruise"]["aspect_ratio_ref"] = span * span / s_ref if s_ref > 0 else float("nan")
            cl = float(cr.get("cl") or 0.0)
            cdf = float(cr.get("cd_friction") or 0.0)
            m["l_over_d"] = cl / (cdi + cdf) if (cdi + cdf) > 0 and np.isfinite(cdi) else float("nan")
            m["cruise"]["cd_total_trefftz"] = cdi + cdf
            if not np.isfinite(m["l_over_d"]):
                m["penalty"] += 5.0
                m["notes"].append("cruise: no induced drag from the span loading")
        # the structure
        m["sizing_ok"] = sizing is not None
        if sizing is not None:
            m["mass_structure_baseline"] = sizing.get("mass_structure_baseline")
            m["mass_structure"] = sizing.get("mass_structure")
            m["mass"] = m["mass_trim"] - float(sizing.get("mass_structure_baseline") or 0.0) + float(sizing.get("mass_structure") or 0.0)
            m["f1"] = sizing.get("f1")
            m["frequencies"] = sizing.get("frequencies")
            m["worst_ks"] = sizing.get("worst_ks")
            m["worst_component"] = sizing.get("worst_component")
            m["thicknesses"] = sizing.get("thicknesses")
            m["feasible"] = bool(sizing.get("feasible"))
            ks = float(sizing.get("worst_ks") or 0.0)
            f1 = sizing.get("f1")
            if ks > 1.0 + 1e-3:
                m["penalty"] += 5.0 * (ks - 1.0)
                m["notes"].append("structure: worst KS %.3f (%s)" % (ks, sizing.get("worst_component")))
            if f1 is not None and np.isfinite(f1) and f1 < self.args.f_min * (1 - 1e-3):
                m["penalty"] += 5.0 * (self.args.f_min - f1) / self.args.f_min
                m["notes"].append("structure: f1 %.2f Hz below %.1f" % (f1, self.args.f_min))
        else:
            m["mass"] = m["mass_trim"]
            m["feasible"] = False
            if not self.args.no_sizing:
                m["penalty"] += 3.0
                m["notes"].append("structure: sizing failed")
        return m

    # ---- the evaluation with its passes ----
    def evaluate(self, x, label=None):
        found = self.find(x)
        if found is not None:
            return found
        self.n_eval += 1
        idx = self.n_eval
        out_dir = os.path.join(self.out, "eval_%03d" % idx)
        os.makedirs(out_dir, exist_ok=True)
        v = dict(zip([n for n, *_ in VARIABLES], x))
        log("eval %d %s: %s" % (idx, label or "", ", ".join("%s %.4g" % (k, val) for k, val in v.items())))
        thicknesses = self.state.get("thicknesses")
        trim_start = self.state.get("trim_start")
        record = {"index": idx, "key": self.key(x), "x": [float(a) for a in x], "label": label, "passes": [], "out": out_dir, "time": time.strftime("%Y-%m-%d %H:%M:%S")}
        measure = None
        for p in range(self.args.passes):
            pass_dir = os.path.join(out_dir, "pass%d" % (p + 1))
            os.makedirs(pass_dir, exist_ok=True)
            design = self.design_json(x, thicknesses, trim_start)
            design_path = os.path.join(pass_dir, "design.json")
            with open(design_path, "w", encoding="utf-8") as f:
                json.dump(design, f, indent=1)
            ue, t_ue = self.run_ue(design_path, pass_dir)
            if ue is None or not ue.get("ok"):
                err = (ue or {}).get("error", "no result")
                log("  pass %d: the design could not be evaluated: %s (%.0f s)" % (p + 1, err, t_ue))
                record["passes"].append({"pass": p + 1, "ok": False, "error": err, "seconds_ue": t_ue})
                measure = {"penalty": 10.0, "notes": ["design not buildable: " + str(err)[:200]], "mass": float("nan"), "l_over_d": float("nan"), "feasible": False, "cases": [], "cruise": {}}
                break
            cases = ue.get("cases") or []
            jobs = [((c.get("fea") or {}).get("job_dir")) for c in cases]
            # the cruise FEA is a required constraint too (2026-12-02): size on it as well
            cruise_job = ((ue.get("cruise") or {}).get("fea") or {}).get("job_dir")
            if cruise_job:
                jobs.append(cruise_job)
            jobs = [j for j in jobs if j and os.path.isfile(os.path.join(j, "job.json"))]
            expected = len(cases) + (1 if cruise_job else 0)
            sizing, t_sz = (None, 0.0)
            if not self.args.no_sizing and jobs and len(jobs) == expected:
                sizing, t_sz = self.run_sizing(jobs, pass_dir, thicknesses)
            measure = self.measure(ue, sizing)
            measure["seconds_ue"], measure["seconds_sizing"] = t_ue, t_sz
            # the next pass starts from what this one learned
            # (only trims that landed near their target: a state the iteration
            # abandoned far off would send the next trim the wrong way)
            new_start = dict(trim_start or {})
            for c in list(ue.get("cases") or []) + [dict(ue.get("cruise") or {}, name="Cruise")]:
                if c.get("ok") and (c.get("converged") or abs(c.get("lift_error") or 1.0) < 0.05):
                    new_start[c["name"]] = {"alpha": c["alpha"], "delta": c["delta"]}
            if new_start:
                trim_start = new_start
            record["passes"].append({"pass": p + 1, "ok": True, "seconds_ue": t_ue, "seconds_sizing": t_sz, "mass_trim": measure.get("mass_trim"),
                                     "mass_sized": measure.get("mass"), "l_over_d": measure.get("l_over_d"), "penalty": measure.get("penalty"),
                                     "feasible": measure.get("feasible"), "f1": measure.get("f1"), "worst_ks": measure.get("worst_ks"), "notes": measure.get("notes")})
            log("  pass %d: W_trim %.3f kg -> sized %.3f kg, L/D %.2f (panel %.2f), penalty %.3f, f1 %s Hz, worst KS %s; UE %.0f s, sizing %.0f s%s" % (
                p + 1, measure.get("mass_trim", float("nan")), measure.get("mass", float("nan")), measure.get("l_over_d", float("nan")),
                (measure.get("cruise") or {}).get("l_over_d_panel") or float("nan"), measure["penalty"], "%.2f" % measure["f1"] if measure.get("f1") is not None else "-",
                "%.3f" % measure["worst_ks"] if measure.get("worst_ks") is not None else "-", t_ue, t_sz, ("; " + "; ".join(measure["notes"])) if measure["notes"] else ""))
            if sizing is not None and measure.get("thicknesses"):
                thicknesses = measure["thicknesses"]
            if sizing is None or not np.isfinite(measure.get("mass_trim", float("nan"))):
                break
            dw = abs(measure["mass"] - measure["mass_trim"]) / max(measure["mass_trim"], 1e-9)
            if dw <= self.args.weight_tol:
                break
            log("  the sized weight differs from the trimmed one by %.1f%%: another pass" % (100 * dw))
        record["measure"] = measure
        # keep the state for the next design: the sized thicknesses and the trims as warm starts
        if measure and measure.get("feasible") and thicknesses:
            self.state["thicknesses"] = thicknesses
        elif thicknesses and self.state.get("thicknesses") is None:
            self.state["thicknesses"] = thicknesses
        if trim_start:
            self.state["trim_start"] = trim_start
        if self.state.get("reference") is None and measure and np.isfinite(measure.get("mass", float("nan"))) and np.isfinite(measure.get("l_over_d", float("nan"))):
            self.state["reference"] = {"mass": measure["mass"], "l_over_d": measure["l_over_d"]}
        record["J"] = self.objective(measure)
        self.cache["evaluations"].append(record)
        self._save()
        self.append_csv(record)
        log("  J = %.4f (range ratio %s)" % (record["J"], "%.4f" % (1.0 / record["J"]) if record["J"] > 0 and measure.get("penalty", 0) == 0 else "-"))
        return record

    def objective(self, m):
        ref = self.state.get("reference")
        mass, ld = m.get("mass", float("nan")), m.get("l_over_d", float("nan"))
        if ref is None or not np.isfinite(mass) or not np.isfinite(ld) or ld <= 0:
            return 10.0 + float(m.get("penalty", 0.0))
        return (mass / ld) / (ref["mass"] / ref["l_over_d"]) + float(m.get("penalty", 0.0))

    def append_csv(self, r):
        path = os.path.join(self.out, "history.csv")
        new = not os.path.isfile(path)
        m = r.get("measure") or {}
        cr = m.get("cruise") or {}
        with open(path, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["eval", "label", "J", "penalty", "feasible"] + [n for n, *_ in VARIABLES] + ["mass_trim", "mass", "l_over_d", "l_over_d_panel", "cl_cruise", "cd_induced", "cd_friction", "e_span", "f1", "worst_ks", "v_a", "notes"])
            w.writerow([r["index"], r.get("label"), "%.5f" % r["J"], "%.4f" % m.get("penalty", 0), m.get("feasible")] + ["%.5g" % v for v in r["x"]] +
                       ["%.4f" % m.get("mass_trim", float("nan")), "%.4f" % m.get("mass", float("nan")), "%.3f" % m.get("l_over_d", float("nan")), "%.3f" % (cr.get("l_over_d_panel") or float("nan")),
                        "%.4f" % (cr.get("cl") or float("nan")), "%.5f" % (cr.get("cd_induced_trefftz") or float("nan")), "%.5f" % (cr.get("cd_friction") or float("nan")),
                        "%.3f" % (cr.get("span_efficiency") or float("nan")), "%.3f" % (m.get("f1") or float("nan")), "%.3f" % (m.get("worst_ks") or float("nan")),
                        "%.3f" % (m.get("v_a") or float("nan")), "; ".join(m.get("notes") or [])])


# ---- Nelder-Mead, the span-load optimiser's ----

def nelder_mead(evaluate, x0, lo, hi, step, max_evals, budget_s, t_start):
    n = len(x0)

    def f(x):
        xc = np.clip(x, lo, hi)
        viol = float(np.sum(np.abs(xc - x) / (hi - lo)))
        r = evaluate(xc)
        return r["J"] + 0.5 * viol
    X = [np.array(x0, dtype=np.float64)]
    for i in range(n):
        xi = np.array(x0, dtype=np.float64)
        xi[i] += step[i]
        X.append(np.clip(xi, lo, hi))
    F = [f(x) for x in X]
    n_evals = n + 1
    it = 0
    best_logged = min(F)

    def order():
        idx = np.argsort(F)
        return [X[i] for i in idx], [F[i] for i in idx]
    X, F = order()
    while n_evals < max_evals and time.time() - t_start < budget_s:
        it += 1
        cen = np.mean(np.array(X[:n]), axis=0)
        xr = cen + 1.0 * (cen - X[n])
        fr = f(xr)
        n_evals += 1
        if fr < F[0]:
            xe = cen + 2.0 * (cen - X[n])
            fe = f(xe)
            n_evals += 1
            if fe < fr:
                X[n], F[n] = xe, fe
            else:
                X[n], F[n] = xr, fr
        elif fr < F[n - 1]:
            X[n], F[n] = xr, fr
        else:
            # outside contraction when the reflection beat the worst point, inside otherwise
            xc = cen - 0.5 * (X[n] - cen) if fr < F[n] else cen + 0.5 * (X[n] - cen)
            fc = f(xc)
            n_evals += 1
            if fc < min(fr, F[n]):
                X[n], F[n] = xc, fc
            else:
                for i in range(1, n + 1):
                    X[i] = X[0] + 0.5 * (X[i] - X[0])
                    F[i] = f(X[i])
                    n_evals += 1
        X, F = order()
        if F[0] < best_logged - 1e-4:
            best_logged = F[0]
            log("simplex iteration %d, %d evaluations: best J %.4f at %s" % (it, n_evals, F[0], ", ".join("%.4g" % v for v in X[0])))
        spread = max(abs(F[i] - F[0]) for i in range(1, n + 1))
        if spread < 1e-4 and it > 20:
            log("converged (simplex spread %.1e)" % spread)
            break
    return X[0], F[0], n_evals, it


# ---- the report ----

def write_report(ev, best, baseline, n_evals, iterations, seconds):
    out = ev.out
    m0, mb = baseline["measure"], best["measure"]
    lines = ["# Range optimisation of my_drone (electric Breguet: range ~ (L/D) / m)", "",
             "Run of %s; %d evaluations, %d simplex iterations, %.1f h." % (time.strftime("%Y-%m-%d"), n_evals, iterations, seconds / 3600.0), "",
             "| | baseline | best | change |", "|---|---|---|---|"]

    def row(name, a, b, fmt="%.4f", pct=True):
        try:
            ch = ("%+.1f%%" % (100 * (b / a - 1))) if pct and a not in (0, None) and b is not None else ""
            lines.append("| %s | %s | %s | %s |" % (name, fmt % a if a is not None else "-", fmt % b if b is not None else "-", ch))
        except (TypeError, ValueError):
            lines.append("| %s | %s | %s | |" % (name, a, b))
    names = [n for n, *_ in VARIABLES]
    for i, nme in enumerate(names):
        row(nme, baseline["x"][i], best["x"][i], "%.4g", pct=False)
    row("mass, kg (sized airframe + items)", m0.get("mass"), mb.get("mass"))
    row("structure mass, kg", m0.get("mass_structure"), mb.get("mass_structure"))
    row("cruise L/D (Trefftz + friction)", m0.get("l_over_d"), mb.get("l_over_d"), "%.3f")
    row("cruise L/D (panel pressure drag + friction)", (m0.get("cruise") or {}).get("l_over_d_panel"), (mb.get("cruise") or {}).get("l_over_d_panel"), "%.3f")
    row("cruise C_L", (m0.get("cruise") or {}).get("cl"), (mb.get("cruise") or {}).get("cl"))
    row("cruise C_Di (Trefftz)", (m0.get("cruise") or {}).get("cd_induced_trefftz"), (mb.get("cruise") or {}).get("cd_induced_trefftz"), "%.5f")
    row("cruise C_Df", (m0.get("cruise") or {}).get("cd_friction"), (mb.get("cruise") or {}).get("cd_friction"), "%.5f")
    row("span efficiency e", (m0.get("cruise") or {}).get("span_efficiency"), (mb.get("cruise") or {}).get("span_efficiency"), "%.3f")
    row("cruise alpha, deg", (m0.get("cruise") or {}).get("alpha"), (mb.get("cruise") or {}).get("alpha"), "%.2f", pct=False)
    row("cruise elevator, deg", (m0.get("cruise") or {}).get("delta"), (mb.get("cruise") or {}).get("delta"), "%.2f", pct=False)
    row("first mode, Hz", m0.get("f1"), mb.get("f1"), "%.2f")
    row("worst failure index", m0.get("worst_ks"), mb.get("worst_ks"), "%.3f")
    row("V_A, m/s", m0.get("v_a"), mb.get("v_a"), "%.2f")
    r0, rb = 1.0 / baseline["J"] if baseline["J"] > 0 else float("nan"), 1.0 / best["J"] if best["J"] > 0 else float("nan")
    row("range relative to the baseline", r0, rb, "%.4f")
    lines += ["", "## Sized thicknesses (mm)", "", "| group | baseline | best |", "|---|---|---|"]
    for g in sorted(set((m0.get("thicknesses") or {}).keys()) | set((mb.get("thicknesses") or {}).keys())):
        a, b = (m0.get("thicknesses") or {}).get(g), (mb.get("thicknesses") or {}).get(g)
        lines.append("| %s | %s | %s |" % (g, "%.3f" % (1e3 * a) if a is not None else "-", "%.3f" % (1e3 * b) if b is not None else "-"))
    lines += ["", "## Load cases of the best design", "", "| case | V m/s | n | alpha | elevator | C_L | C_L req | C_m | converged | n at cg (FEA) |", "|---|---|---|---|---|---|---|---|---|---|"]
    for c in mb.get("cases") or []:
        lines.append("| %s | %.2f | %.2f | %s | %s | %s | %s | %s | %s | %s |" % (
            c["name"], c["speed"] or 0, c["n"] or 0, "%.2f" % c["alpha"] if c.get("alpha") is not None else "-", "%.2f" % c["delta"] if c.get("delta") is not None else "-",
            "%.4f" % c["cl"] if c.get("cl") is not None else "-", "%.4f" % c["cl_required"] if c.get("cl_required") is not None else "-",
            "%.4f" % c["cm"] if c.get("cm") is not None else "-", c["converged"], "%.3f" % c["load_factor_at_cg"] if c.get("load_factor_at_cg") is not None else "-"))
    if mb.get("notes"):
        lines += ["", "Notes on the best design: " + "; ".join(mb["notes"])]
    lines += ["", "Files: best/design.yaml (the project), evaluations.json, history.csv, eval_NNN/pass*/ (UE result.json, FEA jobs, sizing/)."]
    with open(os.path.join(out, "report.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    log("report written to %s" % os.path.join(out, "report.md"))


def main(argv):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--project", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--groups", required=True)
    ap.add_argument("--max-evals", type=int, default=60)
    ap.add_argument("--budget-hours", type=float, default=10.0)
    ap.add_argument("--passes", type=int, default=2)
    ap.add_argument("--weight-tol", type=float, default=0.02)
    ap.add_argument("--ue", default=UE_CMD)
    ap.add_argument("--uproject", default=UPROJECT)
    ap.add_argument("--ue-timeout", type=float, default=3600.0)
    ap.add_argument("--sizing-timeout", type=float, default=3600.0)
    ap.add_argument("--sizing-max-iter", type=int, default=12)
    ap.add_argument("--sizing-ftol", type=float, default=1e-4)
    ap.add_argument("--f-min", type=float, default=6.0)
    ap.add_argument("--no-sizing", action="store_true")
    ap.add_argument("--extra-design", default=None, help="JSON merged into every design (fixed skins/materials, control, ...)")
    ap.add_argument("--baseline-only", action="store_true")
    ap.add_argument("--x0", default=None, help="comma-separated start vector (default: the baseline)")
    args = ap.parse_args(argv[1:])
    with open(args.groups, "r", encoding="utf-8-sig") as f:
        groups = json.load(f)
    ev = Evaluator(args, groups)
    t_start = time.time()
    x0 = np.array([v for *_, v in VARIABLES], dtype=np.float64)
    if args.x0:
        x0 = np.array([float(s) for s in args.x0.split(",")], dtype=np.float64)
    lo = np.array([l for _, l, *_ in VARIABLES])
    hi = np.array([h for _, _, h, *_ in VARIABLES])
    step = np.array([s for _, _, _, s, _ in VARIABLES])
    baseline = ev.evaluate(x0, label="baseline")
    if args.baseline_only:
        return 0
    xb, fb, n_evals, iterations = nelder_mead(ev.evaluate, x0, lo, hi, step, args.max_evals, args.budget_hours * 3600.0, t_start)
    best = ev.find(np.clip(xb, lo, hi)) or baseline
    # the best FEASIBLE evaluation in the cache (the simplex's best may carry a penalty)
    feas = [e for e in ev.cache["evaluations"] if (e.get("measure") or {}).get("feasible") and (e.get("measure") or {}).get("penalty", 1) == 0]
    if feas:
        best = min(feas, key=lambda e: e["J"])
    best_dir = os.path.join(ev.out, "best")
    os.makedirs(best_dir, exist_ok=True)
    last_pass = sorted(d for d in os.listdir(best["out"]) if d.startswith("pass"))
    if last_pass:
        for name in ("design.yaml", "result.json", "design.json"):
            src = os.path.join(best["out"], last_pass[-1], name)
            if os.path.isfile(src):
                shutil.copy(src, os.path.join(best_dir, name))
    with open(os.path.join(best_dir, "best.json"), "w", encoding="utf-8") as f:
        json.dump(best, f, indent=1)
    write_report(ev, best, baseline, n_evals, iterations, time.time() - t_start)
    log("best J %.4f (eval %d): %s" % (best["J"], best["index"], ", ".join("%s %.4g" % (n, v) for (n, *_), v in zip(VARIABLES, best["x"]))))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
