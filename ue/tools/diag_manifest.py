"""The MANIFEST of an optimisation run: what the run was asked to do, what it
did, and what that means -- in labelled, self-describing terms (2026-12-07).

    python diag_manifest.py <run folder> [--eval N] [--project] [--json]

WHY THIS EXISTS. A run folder is a pile of artefacts whose meaning is implicit:
`"status": 9` is SLSQP's iteration cap, a thickness of exactly 0.0002 is a
variable pinned on its floor, a load case with no `control_entity` is trimmed
on lift alone. A reader -- a person, or a language model asked to diagnose the
run -- should not have to know those conventions to see what happened. This
module reads the artefacts and renders them as a manifest: every number
keeps its units and its limit beside it, and every state that means something
carries that meaning as a sentence in `observations`.

The manifest is also the unit the episode library stores and the unit two runs
are compared on, so it must be SMALL (a few kB), derived (no geometry, no
meshes, no pole coordinates -- it travels), and stable (new keys may be added;
existing ones do not change meaning).

WHAT IT IS NOT. Not a diagnosis. The observations are statements of fact about
the run -- "no evaluation has improved on the baseline", "the first-mode floor
was the binding constraint in 9 of 11 evaluations" -- not causes or remedies.
Working out why is the agent's job (diagnose.py); the manifest's job is to make
the evidence legible and to say which file each fact came from.

READS (all optional -- a run interrupted at any point still yields a manifest):
    optimization.yaml   the configuration the run was launched with (copied in)
    state.json          variable names, the reference evaluation, warm starts
    history.csv         one row per evaluation: J, penalty, variables, measures
    evaluations.json    the full cache (read only for per-evaluation detail)
    driver_log.txt      the console log (tail only)
    eval_NNN/pass*/     result.json (trims, airframe, V-n), sizing/sizing.json
"""

import csv
import datetime
import json
import math
import os
import re

import yaml

# ---------------------------------------------------------------------------
# small helpers
# ---------------------------------------------------------------------------

#: a sized thickness within this fraction of a bound counts as sitting ON it
#: (SLSQP returns the bound to ~1e-12, but a value 0.1% off is also "pinned")
BOUND_FRACTION = 1e-3

#: SLSQP exit codes worth words (scipy.optimize.minimize, method SLSQP)
SLSQP_STATUS = {
    0: "converged",
    1: "stopped: the function evaluation limit was reached",
    2: "stopped: more equality constraints than independent variables",
    3: "stopped: more than three iterations without a feasible point",
    4: "stopped: the linearised problem is inequality-infeasible",
    5: "stopped: the linearised problem is equality-infeasible",
    6: "stopped: the search direction could not be computed",
    7: "stopped: the line search failed (rank-deficient equality constraints)",
    8: "stopped: the directional derivative is positive (the line search failed)",
    9: "stopped at its ITERATION LIMIT without converging",
}


def _f(v, default=float("nan")):
    """A float, or `default` -- '', None, 'nan' and junk all give the default."""
    try:
        x = float(v)
    except (TypeError, ValueError):
        return default
    return x


def _finite(v):
    return isinstance(v, float) and math.isfinite(v)


def _read_json(path):
    if not os.path.isfile(path):
        return None
    try:
        with open(path, "r", encoding="utf-8-sig") as fh:
            return json.load(fh)
    except (ValueError, OSError):
        return None


def _read_yaml(path):
    if not os.path.isfile(path):
        return None
    try:
        with open(path, "r", encoding="utf-8-sig") as fh:
            return yaml.safe_load(fh)
    except (yaml.YAMLError, OSError):
        return None


def _mtime(path):
    if not os.path.exists(path):
        return None
    return datetime.datetime.fromtimestamp(os.path.getmtime(path)).strftime("%Y-%m-%d %H:%M:%S")


def _tail(path, n):
    """The last n non-empty lines of a text file, or []."""
    if not os.path.isfile(path):
        return []
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            lines = [ln.rstrip() for ln in fh]
    except OSError:
        return []
    lines = [ln for ln in lines if ln.strip()]
    return lines[-n:]


def _short_label(path):
    """'Wing twist_curve.poles[1][1]' from a project-YAML path (range_opt's)."""
    if "." not in path and "[" not in path:
        return path
    m = re.search(r"\[name=([^\]]+)\]", path)
    ent = m.group(1) if m else None
    tail = (path[m.end():] if m else path).lstrip(".")
    parts = re.findall(r"[^.\[\]]+(?:\[[^\]]*\])*", tail)
    short = ".".join(parts[-2:]) if len(parts) >= 2 else (parts[-1] if parts else tail)
    return ("%s %s" % (ent, short)) if ent else short


def _on_bound(value, lo, hi):
    """'min' / 'max' / None -- which bound the value is sitting on."""
    if not _finite(value):
        return None
    for name, b in (("min", lo), ("max", hi)):
        if b is None or not _finite(_f(b)):
            continue
        b = _f(b)
        if abs(value - b) <= max(abs(b), 1e-12) * BOUND_FRACTION:
            return name
    return None


def _pct(n, total):
    return (100.0 * n / total) if total else 0.0


# ---------------------------------------------------------------------------
# the configuration, as resolved against the project
# ---------------------------------------------------------------------------

def _path_get(root, path):
    """The value at a project-YAML path (range_opt's grammar); None if absent."""
    node = root
    for tok in re.findall(r"[^.\[\]]+|\[[^\]]*\]", path):
        try:
            if tok.startswith("["):
                sel = tok[1:-1]
                if sel.startswith("name="):
                    node = next(e for e in node if isinstance(e, dict) and str(e.get("name")) == sel[5:])
                else:
                    node = node[int(sel)]
            else:
                node = node[tok]
        except (KeyError, IndexError, TypeError, StopIteration):
            return None
    return node


def _is_thickness_path(path):
    """Mirrors optimization_spec.cpp / range_opt.is_thickness_path."""
    toks = re.findall(r"[^.\[\]]+|\[[^\]]*\]", path)
    if not toks:
        return False
    if toks[-1] == "skin_thickness":
        return True
    return toks[-1] == "thickness" and "structure" in toks[:-1]


def config_manifest(spec, project):
    """The run's configuration in resolved form: each variable with its bounds
    and the project value it starts from (and whether that value is OUTSIDE its
    bounds, which the driver silently clips -- so the search does not start
    where the project is), the sizing groups with their members, the
    constraints with their bands, the load cases, the run settings."""
    if not spec:
        return None
    out = {"optimisation_file": spec.get("_file"), "project": spec.get("project"), "description": spec.get("description") or ""}
    simplex, sizing_groups = [], {}
    for row in (spec.get("design_variables") or []):
        path = row.get("path")
        if not path:
            continue
        lo, hi = row.get("min"), row.get("max")
        baseline = _f(_path_get(project, path)) if project else float("nan")
        entry = {
            "path": path, "label": _short_label(path),
            "min": lo, "max": hi,
            "project_value": baseline if _finite(baseline) else None,
            "active": bool(row.get("active", True)),
        }
        if _finite(baseline):
            if lo is not None and _finite(_f(lo)) and baseline < _f(lo):
                entry["clipped"] = {"to": _f(lo), "by": "min"}
            elif hi is not None and _finite(_f(hi)) and baseline > _f(hi):
                entry["clipped"] = {"to": _f(hi), "by": "max"}
        if _is_thickness_path(path):
            entry["loop"] = "sizing"
            g = row.get("group") or entry["label"]
            spec_g = sizing_groups.setdefault(g, {"group": g, "members": [], "min": None, "max": None})
            spec_g["members"].append(entry["label"])
            for key, pick in (("min", max), ("max", min)):
                b = _f(row.get(key), None) if row.get(key) is not None else None
                if b is not None and _finite(b):
                    spec_g[key] = b if spec_g[key] is None else pick(spec_g[key], b)
        else:
            entry["loop"] = "simplex"
            simplex.append(entry)
    out["simplex_variables"] = simplex
    out["sizing_groups"] = list(sizing_groups.values())
    con = spec.get("constraints") or {}
    out["constraint_functions"] = [
        {"function": c.get("function"), "min": c.get("min"), "max": c.get("max")}
        for c in (con.get("functions") or [])
    ]
    st = con.get("structure") or {}
    out["structural_limits"] = {
        "failure_index_max": st.get("ks_limit", 1.0),
        "first_mode_min_hz": st.get("f_min_hz", 6.0),
    }
    tr = con.get("trim") or {}
    out["trim_tolerance_cm"] = tr.get("cm_tolerance")   # None: the project's own
    lc = spec.get("load_cases") or {}
    out["load_cases"] = {
        "cases": list(lc.get("cases") or []) or "all of the project's",
        "cruise": lc.get("cruise") or "(inferred: the V_C-anchored case or one named Cruise)",
        "modes": lc.get("modes") or "(inferred: the first non-cruise case)",
    }
    run = spec.get("run") or {}
    out["run_settings"] = {
        "output": run.get("output"),
        "max_evals": run.get("max_evals", 60), "budget_hours": run.get("budget_hours", 10.0),
        "passes": run.get("passes", 2), "weight_tolerance": run.get("weight_tolerance", 0.02),
        "sizing": bool(run.get("sizing", True)),
        "sizing_max_iter": run.get("sizing_max_iter", 12), "sizing_ftol": run.get("sizing_ftol", 1e-4),
    }
    return out


# ---------------------------------------------------------------------------
# history.csv
# ---------------------------------------------------------------------------

def _read_history(run_dir):
    path = os.path.join(run_dir, "history.csv")
    if not os.path.isfile(path):
        return [], []
    try:
        with open(path, "r", encoding="utf-8", newline="") as fh:
            rows = list(csv.DictReader(fh))
            head = rows[0].keys() if rows else []
    except OSError:
        return [], []
    return rows, list(head)


#: the note prefixes range_opt.measure writes, as categories
NOTE_CATEGORIES = (
    ("first mode below the floor", re.compile(r"structure: f1 .* below")),
    ("failure index above the limit", re.compile(r"structure: worst KS")),
    ("sizing failed", re.compile(r"structure: sizing failed")),
    ("a case would not trim", re.compile(r": no trim")),
    ("a case trimmed off target", re.compile(r"trim not converged")),
    ("the FEA failed", re.compile(r"FEA failed")),
    ("the design would not build", re.compile(r"not buildable")),
    ("the fuse made extra pieces", re.compile(r"disconnected pieces")),
    ("a tail volume outside its band", re.compile(r"tail volume coefficient")),
    ("no induced drag from the span loading", re.compile(r"no induced drag")),
)


def _categorise(note):
    for name, rx in NOTE_CATEGORIES:
        if rx.search(note):
            return name
    return "other"


def progress_manifest(rows, config):
    """What the run has done so far: the counts, the best, the activity of each
    constraint, and which penalty categories dominate."""
    if not rows:
        return {"evaluations": 0}
    limits = (config or {}).get("structural_limits") or {}
    f_min = _f(limits.get("first_mode_min_hz"), 6.0)
    ks_max = _f(limits.get("failure_index_max"), 1.0)
    n = len(rows)
    feasible, in_bounds, penalised, unbuildable = [], [], [], []
    cats = {}
    best_j, best_eval = float("inf"), None
    best_feasible_j, best_feasible_eval = float("inf"), None
    f1s, kss = [], []
    for r in rows:
        ev = int(_f(r.get("eval"), 0))
        j, pen = _f(r.get("J")), _f(r.get("penalty"), 0.0)
        sized = str(r.get("feasible", "")).strip() == "True"
        if _finite(j) and j < best_j:
            best_j, best_eval = j, ev
        if sized and pen == 0.0:
            feasible.append(ev)
            if _finite(j) and j < best_feasible_j:
                best_feasible_j, best_feasible_eval = j, ev
        elif pen == 0.0:
            in_bounds.append(ev)
        else:
            penalised.append(ev)
        if not _finite(_f(r.get("mass"))):
            unbuildable.append(ev)
        for note in (r.get("notes") or "").split(";"):
            note = note.strip()
            if note:
                cats[_categorise(note)] = cats.get(_categorise(note), 0) + 1
        f1, ks = _f(r.get("f1")), _f(r.get("worst_ks"))
        if _finite(f1):
            f1s.append((ev, f1))
        if _finite(ks):
            kss.append((ev, ks))
    out = {
        "evaluations": n,
        "feasible": {"count": len(feasible), "evals": feasible[:20]},
        "in_bounds_not_sized": {"count": len(in_bounds), "evals": in_bounds[:20]},
        "penalised": {"count": len(penalised), "percent": round(_pct(len(penalised), n), 1)},
        "not_buildable": {"count": len(unbuildable), "evals": unbuildable[:20]},
        "best": {"eval": best_eval, "J": round(best_j, 5) if _finite(best_j) else None},
        "best_feasible": {"eval": best_feasible_eval, "J": round(best_feasible_j, 5) if _finite(best_feasible_j) else None},
        "penalty_categories": dict(sorted(cats.items(), key=lambda kv: -kv[1])),
    }
    if f1s:
        out["first_mode_hz"] = {
            "floor": f_min, "min": round(min(v for _, v in f1s), 3), "max": round(max(v for _, v in f1s), 3),
            "below_the_floor": sum(1 for _, v in f1s if v < f_min * (1 - 1e-3)), "of": len(f1s),
        }
    if kss:
        out["failure_index"] = {
            "limit": ks_max, "min": round(min(v for _, v in kss), 3), "max": round(max(v for _, v in kss), 3),
            "above_the_limit": sum(1 for _, v in kss if v > ks_max * (1 + 1e-3)), "of": len(kss),
        }
    for c in (config or {}).get("constraint_functions") or []:
        key = c.get("function")
        vals = [(int(_f(r.get("eval"), 0)), _f(r.get(key))) for r in rows if _finite(_f(r.get(key)))]
        if not vals:
            continue
        lo, hi = _f(c.get("min"), -math.inf), _f(c.get("max"), math.inf)
        out.setdefault("constraint_activity", {})[key] = {
            "band": [c.get("min"), c.get("max")],
            "min": round(min(v for _, v in vals), 5), "max": round(max(v for _, v in vals), 5),
            "outside_the_band": sum(1 for _, v in vals if v < lo or v > hi), "of": len(vals),
        }
    return out


# ---------------------------------------------------------------------------
# one evaluation
# ---------------------------------------------------------------------------

def _sizing_manifest(sizing, groups_file, config):
    """One sizing result in words: did SLSQP converge, was the result feasible,
    which groups ended on a bound, what moved."""
    if not sizing:
        return None
    sl = sizing.get("slsqp") or {}
    status = sl.get("status")
    out = {
        "feasible": bool(sizing.get("feasible")),
        "slsqp": {
            "status": status,
            "meaning": SLSQP_STATUS.get(status, sl.get("message") or "unknown"),
            "iterations": sl.get("nit"), "evaluations": sizing.get("evaluations"),
            "message": sl.get("message"),
        },
        "structure_mass_kg": {"from": sizing.get("mass_structure_baseline"), "to": sizing.get("mass_structure")},
        "first_mode_hz": {"floor": sizing.get("f_min"), "from": sizing.get("f1_baseline"), "to": sizing.get("f1")},
        "failure_index": {"limit": sizing.get("ks_limit"), "worst": sizing.get("worst_ks"), "component": sizing.get("worst_component")},
        "frequencies_hz": sizing.get("frequencies"),
        "seconds": sizing.get("seconds"),
        "warnings": sizing.get("warnings") or [],
    }
    bounds = {}
    for g in (config or {}).get("sizing_groups") or []:
        bounds[g["group"]] = (g.get("min"), g.get("max"))
    if groups_file:
        for g, s in groups_file.items():
            bounds.setdefault(g, (s.get("min"), s.get("max")))
    rows, pinned = [], []
    start = sizing.get("thicknesses_job") or sizing.get("thicknesses_start") or {}
    for g, t in sorted((sizing.get("thicknesses") or {}).items()):
        lo, hi = bounds.get(g, (None, None))
        which = _on_bound(_f(t), lo, hi)
        row = {"group": g, "from_mm": round(1e3 * _f(start.get(g), float("nan")), 4) if _finite(_f(start.get(g), float("nan"))) else None,
               "to_mm": round(1e3 * _f(t), 4), "bounds_mm": [1e3 * _f(lo) if lo is not None else None, 1e3 * _f(hi) if hi is not None else None]}
        if which:
            row["on_bound"] = which
            pinned.append("%s on its %s" % (g, which))
        rows.append(row)
    out["thicknesses"] = rows
    out["groups_on_a_bound"] = pinned
    # the number of groups the sizing could still move is what it has to work with
    out["groups_free"] = len(rows) - len(pinned)
    return out


def _cases_manifest(result):
    """Each aero case's trim outcome, with the thing that most often goes
    unnoticed made explicit: a case with no control surface is trimmed on LIFT
    ALONE -- its pitching moment is whatever it is, the |C_m| tolerance never
    applies, and the structural load is therefore not an equilibrium load."""
    if not result:
        return None
    cases = []
    for c in list(result.get("cases") or []) + ([dict(result.get("cruise") or {}, name=(result.get("cruise") or {}).get("name") or "Cruise")] if result.get("cruise") else []):
        if not c:
            continue
        fea = c.get("fea") or {}
        row = {
            "name": c.get("name"), "speed_ms": c.get("speed"), "load_factor": c.get("load_factor"),
            "trimmed": bool(c.get("ok")), "within_tolerance": bool(c.get("converged")),
            "alpha_deg": c.get("alpha"), "control_deg": c.get("delta"),
            "cl": c.get("cl"), "cl_required": c.get("cl_required"), "cm": c.get("cm"),
            "lift_error_fraction": c.get("lift_error"), "solves": c.get("solves"),
            "note": c.get("note") or "",
        }
        if fea:
            row["fea"] = {"ok": bool(fea.get("ok")), "error": fea.get("error") or "",
                          "load_factor_at_cg": fea.get("load_factor_at_cg"),
                          "natural_frequencies_hz": fea.get("natural_frequencies") or []}
        d = _f(c.get("delta"))
        if _finite(d) and d == 0.0:
            row["observation"] = ("the control deflection is exactly zero: if the case names no control surface, "
                                  "the trim balanced LIFT ONLY and C_m was not driven to the tolerance")
        cases.append(row)
    return cases


def eval_manifest(run_dir, index, config=None, rows=None):
    """One evaluation: its design vector against the bounds, its measures, the
    trims, the sizing, and the passes it took."""
    pad = os.path.join(run_dir, "eval_%03d" % int(index))
    if not os.path.isdir(pad):
        return {"eval": int(index), "error": "no such evaluation folder: %s" % pad}
    passes = sorted(d for d in os.listdir(pad) if d.startswith("pass"))
    out = {"eval": int(index), "folder": pad, "passes": len(passes)}
    if rows:
        row = next((r for r in rows if int(_f(r.get("eval"), -1)) == int(index)), None)
        if row:
            out["J"] = _f(row.get("J"))
            out["penalty"] = _f(row.get("penalty"))
            out["sized_feasible"] = str(row.get("feasible", "")).strip() == "True"
            out["notes"] = [n.strip() for n in (row.get("notes") or "").split(";") if n.strip()]
            out["measures"] = {k: _f(row.get(k)) for k in
                               ("mass_trim", "mass", "l_over_d", "cl_cruise", "cd_induced", "cd_friction", "e_span", "f1", "worst_ks", "v_a")
                               if row.get(k) not in (None, "")}
            vals = []
            for v in (config or {}).get("simplex_variables") or []:
                if v["path"] in row:
                    x = _f(row.get(v["path"]))
                    item = {"label": v["label"], "value": x, "min": v.get("min"), "max": v.get("max")}
                    which = _on_bound(x, v.get("min"), v.get("max"))
                    if which:
                        item["on_bound"] = which
                    vals.append(item)
            if vals:
                out["simplex_variables"] = vals
    last = passes[-1] if passes else None
    if last:
        pdir = os.path.join(pad, last)
        out["pass_folder"] = pdir
        design = _read_json(os.path.join(pdir, "design.json"))
        if design:
            out["design_file"] = {k: design[k] for k in ("cruise", "cases", "tolerances") if k in design}
        result = _read_json(os.path.join(pdir, "result.json"))
        if result:
            air = result.get("airframe") or {}
            out["airframe"] = {k: air.get(k) for k in
                               ("mass_kg", "n_components", "mass_centre", "reference_area_si", "wing_span", "wing_area_si", "wing_mac_si", "wing_root_chord")
                               if k in air}
            out["tail_volumes"] = result.get("tail_volumes")
            out["vn"] = result.get("vn")
            out["cases"] = _cases_manifest(result)
            if not result.get("ok", True):
                out["result_error"] = result.get("error")
        sdir = os.path.join(pdir, "sizing")
        out["sizing"] = _sizing_manifest(_read_json(os.path.join(sdir, "sizing.json")),
                                         _read_json(os.path.join(sdir, "groups.json")), config)
        if out["sizing"] is None and os.path.isdir(sdir):
            out["sizing"] = {"error": "the sizing wrote no sizing.json", "log_tail": _tail(os.path.join(sdir, "log.txt"), 10)}
    # The AS-DRAWN structure is what pass 1's sizing started from. A second
    # pass (the sized weight moved the trims' weight) starts from pass 1's
    # thinned thicknesses, so its "baseline" is NOT the project as drawn --
    # reading the last pass for that gave "the unsized baseline is already
    # below the floor" on a run whose as-drawn mode was 7.1 Hz (2026-12-07).
    summary = []
    for p in passes:
        pdir_p = os.path.join(pad, p)
        s = _read_json(os.path.join(pdir_p, "sizing", "sizing.json")) or {}
        r = _read_json(os.path.join(pdir_p, "result.json")) or {}
        air = r.get("airframe") or {}
        summary.append({
            "pass": p, "mass_trimmed_kg": air.get("mass_kg"),
            "structure_kg": {"from": s.get("mass_structure_baseline"), "to": s.get("mass_structure")} if s else None,
            "first_mode_hz": {"from": s.get("f1_baseline"), "to": s.get("f1")} if s else None,
            "sizing_feasible": bool(s.get("feasible")) if s else None,
            "slsqp": SLSQP_STATUS.get((s.get("slsqp") or {}).get("status"), None) if s else None,
        })
    out["pass_summary"] = summary
    if summary and summary[0].get("first_mode_hz"):
        out["as_drawn"] = {
            "first_mode_hz": (summary[0]["first_mode_hz"] or {}).get("from"),
            "structure_kg": (summary[0]["structure_kg"] or {}).get("from"),
            "mass_trimmed_kg": summary[0].get("mass_trimmed_kg"),
            "source": "eval_%03d/%s/sizing/sizing.json (f1_baseline, mass_structure_baseline)" % (int(index), passes[0]),
        }
    return out


# ---------------------------------------------------------------------------
# the observations
# ---------------------------------------------------------------------------

def observations(config, progress, baseline_eval):
    """Statements of FACT about the run that a reader would otherwise have to
    infer from conventions. Not causes, not remedies -- the agent does that.
    Each is a sentence; order is most-structural first."""
    obs = []
    if not config:
        obs.append("the run folder has no optimization.yaml, so the configuration it ran with cannot be recovered "
                   "(runs before 2026-12-07 did not copy it in)")
        return obs
    if config.get("rewritten_after_start"):
        obs.append("the configuration copy in the run folder was REWRITTEN after the run started (%s, run started %s): "
                   "the driver re-copies the file on a relaunch into the same folder, so the settings shown here may "
                   "not be the ones the early evaluations ran with -- check the sizing's own iteration counts and "
                   "the driver log's launch lines against it" % (config.get("copied_at"), config.get("run_started")))
    run = config.get("run_settings") or {}
    limits = config.get("structural_limits") or {}
    n = (progress or {}).get("evaluations", 0)

    # --- the search ---
    best, best_f = (progress or {}).get("best") or {}, (progress or {}).get("best_feasible") or {}
    if n >= 3 and best.get("eval") == 1:
        obs.append("no evaluation has improved on the baseline: the best objective is still evaluation 1's, so the "
                   "simplex has found no descent direction and is contracting toward its starting point")
    if n >= 3 and not (progress or {}).get("feasible", {}).get("count"):
        obs.append("NO evaluation is feasible: every one carries a penalty, so the objective the simplex sees is "
                   "dominated by constraint violation rather than by range")
    elif best_f.get("eval") == 1 and n >= 5:
        obs.append("the only feasible design is the baseline (evaluation 1); every perturbation of it violates a "
                   "constraint, so the feasible region has no interior at this starting point")

    # --- the frequency floor ---
    f1 = (progress or {}).get("first_mode_hz")
    if f1 and f1.get("below_the_floor"):
        obs.append("the first-mode floor of %g Hz was missed in %d of %d evaluations (the modes ranged %g to %g Hz): "
                   "it is the dominant active constraint" % (f1["floor"], f1["below_the_floor"], f1["of"], f1["min"], f1["max"]))
    if baseline_eval:
        sz = baseline_eval.get("sizing") or {}
        fm = sz.get("first_mode_hz") or {}
        # as drawn = pass 1's start; the outcome = the last pass's end
        before = _f((baseline_eval.get("as_drawn") or {}).get("first_mode_hz"), _f(fm.get("from")))
        after, floor = _f(fm.get("to")), _f(fm.get("floor"))
        if _finite(before) and _finite(floor):
            if before < floor:
                obs.append("the UNSIZED baseline is already below the floor (%.3g Hz against %g Hz): no thickness "
                           "distribution can satisfy it without adding mass to the as-drawn structure" % (before, floor))
            elif _finite(after) and after < floor:
                obs.append("the baseline starts at %.3g Hz, above the %g Hz floor, but the sizing spent that margin "
                           "reaching %.3g Hz: the floor binds the moment any stiffness is removed" % (before, floor, after))
            elif _finite(after) and after <= floor * 1.05:
                obs.append("the sized baseline sits within 5%% of the first-mode floor (%.3g Hz against %g Hz), so "
                           "the floor is effectively active before the search even begins" % (after, floor))
            margin = (before / floor) if floor > 0 else float("inf")
            if _finite(margin) and margin < 1.5:
                obs.append("the as-drawn airframe has only %.0f%% margin on the first-mode floor before any sizing, "
                           "so the floor is a property of the structure, not of the thicknesses" % (100.0 * (margin - 1.0)))

    # --- the sizing ---
    if baseline_eval:
        sz = baseline_eval.get("sizing") or {}
        sl = sz.get("slsqp") or {}
        if sl.get("status") == 9:
            obs.append("the sizing stopped at its iteration limit (%s of %s allowed by sizing_max_iter) rather than "
                       "converging, so the thicknesses it reported are its last iterate, not an optimum"
                       % (sl.get("iterations"), run.get("sizing_max_iter")))
        pinned = sz.get("groups_on_a_bound") or []
        free = sz.get("groups_free")
        if pinned:
            obs.append("%d of %d thickness groups ended on a bound (%s), leaving %s free to move: the sizing is "
                       "limited by the bounds in the optimisation file, not by the physics"
                       % (len(pinned), len(pinned) + (free or 0), "; ".join(pinned[:6]), free))
    if not run.get("sizing", True):
        obs.append("sizing is OFF for this run, so the structural constraints (failure index, first mode) are never "
                   "computed and no design can be marked feasible -- the run is an aerodynamic study only")

    # --- the configuration ---
    clipped = [v for v in (config.get("simplex_variables") or []) if v.get("clipped")]
    if clipped:
        obs.append("%d variable(s) start clipped: the project's value is outside the bound given, so the search does "
                   "NOT start from the project as drawn (%s)"
                   % (len(clipped), "; ".join("%s %.4g -> %.4g" % (v["label"], v["project_value"], v["clipped"]["to"]) for v in clipped[:4])))
    if config.get("trim_tolerance_cm") is None:
        obs.append("the optimisation file sets no C_m tolerance, so each case is trimmed to the project's own trim "
                   "settings (Model > Load Cases)")

    # --- the trims ---
    if baseline_eval:
        cases = baseline_eval.get("cases") or []
        no_control = [c for c in cases if _finite(_f(c.get("control_deg"))) and _f(c.get("control_deg")) == 0.0]
        off = [c for c in cases if c.get("trimmed") and not c.get("within_tolerance")]
        big_cm = [c for c in cases if _finite(_f(c.get("cm"))) and abs(_f(c.get("cm"))) > 0.05]
        if len(no_control) == len(cases) and cases:
            obs.append("every case trimmed with the control surface at exactly zero: if the project's cases name no "
                       "control, the trim balances LIFT ONLY and the pitching moment is left wherever it falls")
        if big_cm:
            obs.append("the trimmed pitching moment is large in %d case(s) (|C_m| up to %.3g): the structural loads "
                       "are then not equilibrium loads -- inertia relief absorbs the residual moment as a pitch "
                       "acceleration -- and the cruise L/D carries no trim drag"
                       % (len(big_cm), max(abs(_f(c.get("cm"))) for c in big_cm)))
        if off:
            obs.append("%d case(s) trimmed but outside the tolerance (%s)"
                       % (len(off), "; ".join("%s: %s" % (c.get("name"), c.get("note") or "off target") for c in off[:3])))

    # --- budget ---
    if n and run.get("max_evals"):
        obs.append("%d of %d evaluations used (%.0f%% of the configured budget)"
                   % (n, run["max_evals"], _pct(n, run["max_evals"])))
    return obs


# ---------------------------------------------------------------------------
# the run manifest
# ---------------------------------------------------------------------------

def run_manifest(run_dir, with_baseline=True):
    """The whole manifest for one run folder."""
    run_dir = os.path.abspath(run_dir)
    if not os.path.isdir(run_dir):
        raise SystemExit("no such run folder: %s" % run_dir)
    spec = _read_yaml(os.path.join(run_dir, "optimization.yaml"))
    if spec is not None:
        spec["_file"] = os.path.join(run_dir, "optimization.yaml")
    state = _read_json(os.path.join(run_dir, "state.json")) or {}
    project_path = None
    if spec and spec.get("project"):
        p = spec["project"]
        project_path = p if os.path.isabs(p) else os.path.normpath(os.path.join(run_dir, p))
    # the per-evaluation project COPY is self-contained and always present;
    # prefer it for resolving baselines, since the live project may have moved on
    copy = os.path.join(run_dir, "eval_001", "pass1", "project.yaml")
    project = _read_yaml(copy) or (_read_yaml(project_path) if project_path else None)
    config = config_manifest(spec, project)
    # provenance of the copy: a relaunch into the same folder re-copies the
    # optimisation file, so a copy newer than the run's first evaluation does
    # not describe the whole run
    if config:
        yaml_path = os.path.join(run_dir, "optimization.yaml")
        first = os.path.join(run_dir, "eval_001")
        config["copied_at"] = _mtime(yaml_path)
        if os.path.isdir(first):
            started = os.path.getctime(first)
            config["run_started"] = datetime.datetime.fromtimestamp(started).strftime("%Y-%m-%d %H:%M:%S")
            config["rewritten_after_start"] = os.path.getmtime(yaml_path) > started + 120.0
    rows, _ = _read_history(run_dir)
    progress = progress_manifest(rows, config)
    evals = sorted(d for d in os.listdir(run_dir) if re.fullmatch(r"eval_\d+", d))
    baseline = eval_manifest(run_dir, 1, config, rows) if (with_baseline and "eval_001" in evals) else None
    man = {
        "manifest_version": 1,
        "run": {
            "folder": run_dir, "name": os.path.basename(run_dir),
            "project_file": project_path,
            "project_in_run": copy if os.path.isfile(copy) else None,
            "started": _mtime(os.path.join(run_dir, "driver_log.txt")) and _mtime(os.path.join(run_dir, "eval_001")),
            "last_written": _mtime(os.path.join(run_dir, "history.csv")) or _mtime(run_dir),
            "evaluation_folders": len(evals),
            "finished": os.path.isfile(os.path.join(run_dir, "report.md")),
        },
        "configuration": config,
        "progress": progress,
        "reference": state.get("reference"),
        "driver_log_tail": _tail(os.path.join(run_dir, "driver_log.txt"), 12),
        "sources": {
            "configuration": "optimization.yaml", "progress": "history.csv",
            "reference": "state.json", "baseline": "eval_001/pass1/{result,sizing/sizing}.json",
        },
    }
    if baseline:
        man["baseline_evaluation"] = baseline
    man["observations"] = observations(config, progress, baseline)
    return man


# ---------------------------------------------------------------------------
# the project summary (what the run was run ON)
# ---------------------------------------------------------------------------

def project_manifest(project_path):
    """The project in derived form: entities and their placement, the bodies
    with material and skin, the structure thicknesses, the point masses with
    the centre of gravity they imply, and the load cases with their controls.
    NO geometry (no poles, no sections, no meshes) -- this travels."""
    project = _read_yaml(project_path)
    if project is None:
        raise SystemExit("could not read the project: %s" % project_path)
    out = {"manifest_version": 1, "project_file": os.path.abspath(project_path), "entities": [], "masses": [], "booleans": []}
    for e in (project.get("entities") or []):
        pl = e.get("placement") or {}
        anchor = pl.get("anchor") or {}
        row = {
            "name": e.get("name"), "type": e.get("type"), "mirror": bool(e.get("mirror")),
            "translation": pl.get("translation"),
            "anchor": {k: anchor.get(k) for k in ("entity", "body", "u", "v") if k in anchor} or None,
        }
        model = e.get("model") or {}
        if "length" in model:
            row["length"] = model["length"]
        pf = model.get("planform") or {}
        if pf:
            row["planform"] = {k: pf.get(k) for k in ("type", "semi_span", "kink_fraction") if k in pf}
            row["symmetric"] = model.get("symmetric")
        st = model.get("structure") or {}
        if st:
            s = {}
            if st.get("ribs"):
                s["ribs"] = {"thickness": (st["ribs"] or {}).get("thickness"), "between": (st["ribs"] or {}).get("between")}
            if st.get("frames"):
                s["frames"] = {"thickness": (st["frames"] or {}).get("thickness"), "between": (st["frames"] or {}).get("between")}
            for key in ("spars", "stringers"):
                if st.get(key):
                    s[key] = [{"name": m.get("name"), "thickness": m.get("thickness")} for m in st[key]]
            row["structure"] = s
        bodies = []
        for b in (e.get("bodies") or []):
            mat = b.get("material") or {}
            bodies.append({"name": b.get("name"), "skin_thickness": b.get("skin_thickness"),
                           "material": mat.get("name"), "density": mat.get("density"),
                           "allowable_stress": mat.get("allowable_stress")})
        row["bodies"] = bodies or None
        if not bodies:
            row["observation"] = "no bodies entry: this entity carries no material or skin thickness, so it weighs nothing and the FEA leaves it out"
        out["entities"].append(row)
    total, mx, my, mz = 0.0, 0.0, 0.0, 0.0
    for m in (project.get("masses") or []):
        p = m.get("position") or [0, 0, 0]
        out["masses"].append({"name": m.get("name"), "mass_kg": m.get("mass"), "position": p,
                              "attached_to": (m.get("attach") or {}).get("entity")})
        w = _f(m.get("mass"), 0.0)
        total += w
        mx += w * _f(p[0], 0.0)
        my += w * _f(p[1], 0.0)
        mz += w * _f(p[2], 0.0)
    if total > 0:
        out["point_masses"] = {"total_kg": total, "centre": [mx / total, my / total, mz / total]}
    for b in (project.get("booleans") or []):
        out["booleans"].append({"name": b.get("name"), "operation": b.get("operation"), "operands": b.get("operands")})
    lc = project.get("load_cases") or {}
    out["vn_diagram"] = lc.get("vn_diagram")
    cases = []
    for a in (lc.get("aero") or []):
        row = {"name": a.get("name"), "speed_ms": a.get("speed"), "load_factor": a.get("load_factor"),
               "anchor": a.get("anchor"), "control_entity": a.get("control_entity"), "control_flap": a.get("control_flap"),
               "bodies": len(a.get("bodies") or [])}
        if not a.get("control_entity"):
            row["observation"] = ("this case names NO control surface: the trim drives the lift to the load factor and "
                                  "leaves the pitching moment free -- the |C_m| tolerance is not applied")
        cases.append(row)
    out["aero_load_cases"] = cases
    out["structural_load_cases"] = len(lc.get("structural") or [])
    return out


def list_runs(root):
    """Every optimisation run folder under `root`, newest first: one line each."""
    out = []
    for name in os.listdir(root):
        d = os.path.join(root, name)
        if not os.path.isdir(d) or not os.path.isfile(os.path.join(d, "history.csv")):
            continue
        rows, _ = _read_history(d)
        last = rows[-1] if rows else {}
        out.append({
            "name": name, "folder": d, "last_written": _mtime(os.path.join(d, "history.csv")),
            "evaluations": len(rows),
            "feasible": sum(1 for r in rows if str(r.get("feasible", "")).strip() == "True" and _f(r.get("penalty"), 1) == 0.0),
            "best_J": min((_f(r.get("J")) for r in rows if _finite(_f(r.get("J")))), default=None),
            "finished": os.path.isfile(os.path.join(d, "report.md")),
            "has_configuration": os.path.isfile(os.path.join(d, "optimization.yaml")),
            "last_J": _f(last.get("J")) if last else None,
        })
    return sorted(out, key=lambda r: r["last_written"] or "", reverse=True)


# ---------------------------------------------------------------------------
# CLI (for checking the extractor by hand; the agent calls the functions)
# ---------------------------------------------------------------------------

def _print(obj, as_json):
    if as_json:
        print(json.dumps(obj, indent=1, default=str))
        return
    print(yaml.safe_dump(json.loads(json.dumps(obj, default=str)), sort_keys=False, default_flow_style=False, width=120))


def main(argv):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("target", help="a run folder, or (with --list / --project) a directory / project file")
    ap.add_argument("--eval", type=int, default=None, help="the manifest of one evaluation instead of the run")
    ap.add_argument("--project", action="store_true", help="treat the target as a project YAML and summarise it")
    ap.add_argument("--list", action="store_true", help="treat the target as a directory and list the runs in it")
    ap.add_argument("--json", action="store_true", help="JSON instead of YAML")
    a = ap.parse_args(argv[1:])
    if a.list:
        _print(list_runs(a.target), a.json)
    elif a.project:
        _print(project_manifest(a.target), a.json)
    elif a.eval is not None:
        man = run_manifest(a.target, with_baseline=False)
        rows, _ = _read_history(a.target)
        _print(eval_manifest(a.target, a.eval, man.get("configuration"), rows), a.json)
    else:
        _print(run_manifest(a.target), a.json)
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(main(sys.argv))
