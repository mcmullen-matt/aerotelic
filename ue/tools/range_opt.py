"""Aerostructural range optimisation of an electric aircraft (2026-12-01).

    python range_opt.py <optimisation.yaml> [--out <dir>] [--max-evals N] [--budget-hours H]
                        [--plan] [--baseline-only] [--x0 v1,v2,...]
                        [--ue <UnrealEditor-Cmd.exe>] [--uproject <AerotelicUE.uproject>]

ONE FILE drives a run (2026-12-07, Matt): the optimisation YAML that Model >
Optimization writes (core/include/aerotelic/optimization_spec.hpp documents
the shape). It names the project, the design variables with their bounds,
the constraints (tail-volume bands, the failure-index limit, the first-mode
floor, the trim tolerance), which of the project's load cases run (and which
is the cruise, which carries the modes) and the run settings (output folder,
budget, passes, sizing on/off). Several such files may sit beside one
project: an optimisation set-up never changes the project itself. The file
is copied into the output folder as optimization.yaml, so a run records its
own set-up. The command-line options only override the file's run settings.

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

WHICH VARIABLES CHANGE: the file's design_variables, each a PATH into the
project YAML with absolute bounds. Which loop a variable belongs to is not a
choice (2026-12-07): a path ending in a shell thickness (skin_thickness, or
thickness under a structure's ribs / spars / frames / stringers) is a SIZING
variable -- TACS's adjoint has sensitivities for thicknesses and for nothing
else, and a thickness left to the simplex would be overwritten by the sizing
in the same evaluation. Every other path is a SIMPLEX variable. Thickness
variables sharing a `group` name share one sized value; one without a group
is its own. The sizing's component patterns (what TACS calls the shells) are
derived from the paths (derive_groups), the sized values are written back
into each evaluation's project copy by the same paths. With run.sizing false
the thicknesses stay at the project's values. A variable with active: false
is held at its baseline. The seven legacy knobs (span_scale, ...) are still
accepted as {"name": ...} entries. A changed active set or dimension needs a
FRESH output folder (the evaluations cache is keyed positionally on the
design vector); the driver refuses to resume otherwise.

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

import copy
import csv
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time

import yaml  # PyYAML (WingDesigner env): reads/writes the project for path overrides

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

# Predefined constraint functions the user may bound in Model > Optimization's
# Constraints tab. Each reads a scalar the commandlet emits in result.json's
# "tail_volumes" object (see AerotelicRangeEvalCommandlet). The value is not a
# design variable; it is a derived quantity held inside a [min, max] band by a
# penalty (measure()). To add a function: emit the raw value from the commandlet
# and register its key + extractor here AND in the dialog's list.
#   V_H = (x_ht - x_cg) * S_ht / (mac_wing * S_wing)   (horizontal, MAC-normalised)
#   V_V = (x_vt - x_cg) * S_vt / (b_wing  * S_wing)    (vertical, span-normalised)
def _tail_volume(ue, field):
    return _f((ue.get("tail_volumes") or {}).get(field))


CONSTRAINT_FUNCTIONS = {
    "ht_volume": {
        "label": "horizontal tail volume coefficient",
        "extract": lambda ue: _tail_volume(ue, "ht_volume_coefficient"),
        "fmt": "%.4f",
    },
    "vt_volume": {
        "label": "vertical tail volume coefficient",
        "extract": lambda ue: _tail_volume(ue, "vt_volume_coefficient"),
        "fmt": "%.4f",
    },
}


def log(msg):
    print(time.strftime("%H:%M:%S ") + msg, flush=True)


def _f(v):
    """A float or NaN (None/'' -> NaN), for plotting fields that may be absent."""
    try:
        return float(v)
    except (TypeError, ValueError):
        return float("nan")


# ---- project-YAML path variables (2026-12-03) ----
# A variable is addressed by a PATH into the project YAML, the same grammar the
# Model > Optimization dialog emits: dotted map keys, with list elements chosen
# by a name selector `[name=Wing]` (robust to reordering) or an index `[0]`;
# nested indices chain, e.g. `poles[1][1]`. Examples:
#   entities[name=Wing].model.planform.semi_span
#   entities[name=Wing].model.planform.twist_curve.poles[1][1]
#   entities[name=Wing].model.structure.spars[name=Front spar].thickness
#   entities[name=Wing].bodies[name=Main].skin_thickness
#   load_cases.vn_diagram.n_max
_PATH_TOKEN = re.compile(r"[^.\[\]]+|\[[^\]]*\]")


def _path_tokens(path):
    return _PATH_TOKEN.findall(path)


def path_get(root, path):
    """The value at `path` in the loaded YAML dict/list tree (raises on a bad path)."""
    node = root
    for tok in _path_tokens(path):
        if tok.startswith("["):
            sel = tok[1:-1]
            if sel.startswith("name="):
                name = sel[5:]
                node = next(e for e in node if isinstance(e, dict) and str(e.get("name")) == name)
            else:
                node = node[int(sel)]
        else:
            node = node[tok]
    return node


def path_set(root, path, value):
    """Set the scalar at `path` to `value` in place (raises on a bad path)."""
    toks = _path_tokens(path)
    parent, key = None, None
    node = root
    for tok in toks:
        parent = node
        if tok.startswith("["):
            sel = tok[1:-1]
            if sel.startswith("name="):
                name = sel[5:]
                key = next(i for i, e in enumerate(node) if isinstance(e, dict) and str(e.get("name")) == name)
            else:
                key = int(sel)
            node = node[key]
        else:
            key = tok
            node = node[tok]
    if parent is None:
        raise ValueError("empty path")
    parent[key] = value


def apply_overrides(project, overrides):
    """Apply [(path, value), ...] absolute overrides to a project dict, in place."""
    for path, value in overrides:
        path_set(project, path, value)


def _short_label(key):
    """A compact but distinguishing label for a path (figures/logs); a plain
    name is returned unchanged. Keeps the entity name plus the last two path
    components WITH their indices, so e.g. a wing's twist poles read
    'Wing twist_curve.poles[1][1]' rather than all collapsing to 'Wing:1'."""
    if "." not in key and "[" not in key:
        return key
    m = re.search(r"\[name=([^\]]+)\]", key)
    ent = m.group(1) if m else None
    tail = (key[m.end():] if m else key).lstrip(".")
    # path components (a key plus any trailing [..] index groups), split on the
    # dots that separate them (not the ones inside brackets).
    parts = re.findall(r"[^.\[\]]+(?:\[[^\]]*\])*", tail)
    short = ".".join(parts[-2:]) if len(parts) >= 2 else (parts[-1] if parts else tail)
    return ("%s %s" % (ent, short)) if ent else short


# ---- the optimisation file (2026-12-07) ----

def load_optimization_yaml(path):
    """The optimisation file as a dict, with the paths it names resolved against
    its own directory ('project', 'run.output') and the sections defaulted, so
    callers index it without guards. Raises SystemExit with the reason on a
    file that is not one."""
    with open(path, "r", encoding="utf-8-sig") as fh:
        try:
            spec = yaml.safe_load(fh)
        except yaml.YAMLError as e:
            raise SystemExit("%s: %s" % (path, e))
    if not isinstance(spec, dict) or "aerotelic_optimization" not in spec:
        raise SystemExit("%s is not an Aerotelic optimisation file (no 'aerotelic_optimization' key)" % path)
    base = os.path.dirname(os.path.abspath(path))

    def resolve(p):
        if not p:
            return p
        return os.path.normpath(p if os.path.isabs(p) else os.path.join(base, p))
    spec["_file"] = os.path.abspath(path)
    spec["project"] = resolve(spec.get("project"))
    if not spec["project"]:
        raise SystemExit("%s names no project" % path)
    spec["design_variables"] = spec.get("design_variables") or []
    con = spec.get("constraints") or {}
    con["functions"] = con.get("functions") or []
    con["structure"] = con.get("structure") or {}
    con["trim"] = con.get("trim") or {}
    spec["constraints"] = con
    lc = spec.get("load_cases") or {}
    lc["cases"] = lc.get("cases") or []
    spec["load_cases"] = lc
    run = spec.get("run") or {}
    run["output"] = resolve(run.get("output"))
    spec["run"] = run
    return spec


# The routing rule, mirrored from optimization_spec.cpp: a path whose last
# component is `skin_thickness`, or `thickness` below a `structure` key, is a
# shell thickness the inner TACS loop sizes.
def is_thickness_path(path):
    toks = _path_tokens(path)
    if not toks:
        return False
    if toks[-1] == "skin_thickness":
        return True
    return toks[-1] == "thickness" and "structure" in toks[:-1]


def component_pattern(path):
    """(kind, regex) matching the TACS components a thickness path owns, in
    the component strings structural_fea_tacs.py gives them:
        "<bool> / <body> / skin of <Entity>[ (mirror)][ / <Body>] skin"
        "<bool> / <body> / <Entity>[ (mirror)] / <Layer>[ (2)] ribs"
    (AerotelicFeaModelBuilder.cpp labels + the python " skin"/" ribs" suffix).
    The layer of a wing's ribs is "Ribs", of a fuselage's frames "Frames"; a
    spar or stringer is its own name. Raises ValueError on a path that is not
    a thickness."""
    toks = _path_tokens(path)
    if not is_thickness_path(path):
        raise ValueError("%s is not a thickness" % path)
    entity = None
    for t in toks:
        if t.startswith("[name="):
            entity = t[6:-1]
            break
    if entity is None:
        raise ValueError("%s names no entity" % path)
    ent = re.escape(entity) + r"(?: \(mirror\))?"
    if toks[-1] == "skin_thickness":
        body = None
        for i, t in enumerate(toks[:-1]):
            if t == "bodies" and i + 1 < len(toks) and toks[i + 1].startswith("[name="):
                body = toks[i + 1][6:-1]
        if body is None:
            raise ValueError("%s: a skin thickness must name its body" % path)
        # a single-body entity's skin carries no body suffix, a multi-body one does
        return "skin", r"/ skin of %s(?: / %s)? skin$" % (ent, re.escape(body))
    # a structure layer: ribs / frames by kind, spars / stringers by name
    i = toks.index("structure")
    rest = toks[i + 1:-1]   # e.g. ['ribs'] or ['spars', '[name=Rear spar]']
    if not rest:
        raise ValueError("%s: no structure layer" % path)
    if rest[0] == "ribs":
        layer = "Ribs"
    elif rest[0] == "frames":
        layer = "Frames"
    elif rest[0] in ("spars", "stringers"):
        if len(rest) < 2 or not rest[1].startswith("[name="):
            raise ValueError("%s: a %s thickness must name the member" % (path, rest[0][:-1]))
        layer = rest[1][6:-1]
    else:
        raise ValueError("%s: unknown structure layer %r" % (path, rest[0]))
    return "rib", r"/ %s / %s(?: \(\d+\))? ribs$" % (ent, re.escape(layer))


def derive_groups(thickness_vars):
    """The sizing groups from the thickness variables: one per distinct group
    name (a variable without a name is its own group, named by its label).
    {group: {kind, match: [regex...], min, max, paths: [...]}}; kind is None
    when a group mixes skins and layers (the sizing then matches either). The
    bounds of a shared group are the intersection of its members'."""
    groups = {}
    for v in thickness_vars:
        g = v.get("group") or v["label"]
        kind, pat = component_pattern(v["key"])
        spec = groups.setdefault(g, {"kind": kind, "match": [], "min": None, "max": None, "paths": []})
        if spec["kind"] != kind:
            spec["kind"] = None
        spec["match"].append(pat)
        spec["paths"].append(v["key"])
        if math.isfinite(v["lo"]):
            spec["min"] = v["lo"] if spec["min"] is None else max(spec["min"], v["lo"])
        if math.isfinite(v["hi"]):
            spec["max"] = v["hi"] if spec["max"] is None else min(spec["max"], v["hi"])
    for g, spec in groups.items():
        if spec["min"] is not None and spec["max"] is not None and spec["max"] <= spec["min"]:
            raise SystemExit("thickness group %s: its members' bounds do not intersect" % g)
    return groups


def resolve_variables(spec, base_project):
    """The design variables as entry dicts, in file order:
        {kind: 'name'|'path', key, label, lo, hi, step, baseline, active, thickness, group}
    A 'path' entry addresses an ABSOLUTE numeric leaf of the project YAML: its
    baseline is read from base_project at that path, its min/max are the
    file's (either may be absent -> +-inf) and the simplex step is derived.
    `thickness` marks a sizing variable (is_thickness_path); it never enters
    the simplex vector. A 'name' entry is a legacy semantic knob (span_scale,
    ...) with bounds from VARIABLES. active:false holds a variable at its
    baseline."""
    name_defaults = {n: (lo, hi, step, bl) for (n, lo, hi, step, bl) in VARIABLES}
    rows = spec["design_variables"]

    def bound(v, default):
        return default if v in (None, "") else float(v)

    entries = []
    for row in rows:
        active = bool(row.get("active", True))
        if row.get("path"):
            path = row["path"]
            try:
                bl = float(path_get(base_project, path))
            except Exception as e:  # noqa: BLE001
                raise SystemExit("optimisation config: cannot read the baseline of %r in the project (%s)" % (path, e))
            lo = bound(row.get("min"), -math.inf)
            hi = bound(row.get("max"), math.inf)
            if hi <= lo:
                raise SystemExit("optimisation config: %s has max <= min" % path)
            if bl < lo or bl > hi:
                blc = min(max(bl, lo), hi)
                log("  config: %s baseline %g outside its bounds, clipped to %g" % (path, bl, blc))
                bl = blc
            span = (hi - lo) if (math.isfinite(lo) and math.isfinite(hi)) else None
            step = float(row.get("step", 0.1 * span if span else max(abs(bl) * 0.15, 0.1)))
            entries.append({"kind": "path", "key": path, "label": _short_label(path), "lo": lo, "hi": hi, "step": step, "baseline": bl, "active": active,
                            "thickness": is_thickness_path(path), "group": str(row.get("group") or "")})
        else:
            name = row.get("name")
            if name not in name_defaults:
                log("  optimisation config: unknown variable %r ignored" % name)
                continue
            dlo, dhi, dstep, dbl = name_defaults[name]
            lo = float(row.get("min", dlo))
            hi = float(row.get("max", dhi))
            step = float(row.get("step", dstep))
            bl = float(row.get("baseline", dbl))
            if hi <= lo:
                raise SystemExit("optimisation config: %s has max %g <= min %g" % (name, hi, lo))
            if bl < lo or bl > hi:
                blc = min(max(bl, lo), hi)
                log("  config: %s baseline %g outside [%g, %g], clipped to %g" % (name, bl, lo, hi, blc))
                bl = blc
            entries.append({"kind": "name", "key": name, "label": name, "lo": lo, "hi": hi, "step": step, "baseline": bl, "active": active, "thickness": False, "group": ""})
    return entries


def resolve_constraints(spec):
    """The user's constraint functions from the file's constraints.functions:
        [{function, min, max}]  ->  [{key, label, lo, hi}]
    Each function must be a known CONSTRAINT_FUNCTIONS key; min/max are ABSOLUTE
    thresholds on the function's value (either may be absent -> unbounded). A
    design whose value leaves [lo, hi] is penalised in measure(), so it is never
    the feasible best. Unknown functions are skipped with a note; a spec with no
    bound at all is pointless and dropped."""
    rows = spec["constraints"]["functions"]
    if not rows:
        return []

    def bound(v, default):
        return default if v in (None, "") else float(v)

    specs = []
    for row in rows:
        key = row.get("function") or row.get("key")
        if key not in CONSTRAINT_FUNCTIONS:
            log("  optimisation config: unknown constraint function %r ignored" % key)
            continue
        lo = bound(row.get("min"), -math.inf)
        hi = bound(row.get("max"), math.inf)
        if hi <= lo:
            raise SystemExit("optimisation config: constraint %s has max <= min" % key)
        if not (math.isfinite(lo) or math.isfinite(hi)):
            log("  optimisation config: constraint %s has neither a min nor a max, ignored" % key)
            continue
        specs.append({"key": key, "label": CONSTRAINT_FUNCTIONS[key]["label"], "lo": lo, "hi": hi})
    return specs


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
    def __init__(self, args, spec, variables, base_project, project_path, constraints=None):
        # args: the run settings (a namespace: out, passes, weight_tol, f_min,
        # ks_limit, no_sizing, sizing_max_iter, sizing_ftol, ue, uproject,
        # ue_timeout, sizing_timeout), from the optimisation file + overrides.
        self.args = args
        # User constraint specs (function_key, lo, hi) evaluated in measure();
        # file-driven, so they only affect the penalty/reporting, not the cache
        # key or simplex dimension. A changed set is re-applied to NEW evaluations
        # (cached ones keep the penalty they were scored with, as every penalty
        # does), so it needs no cache invalidation -- only a soft note on resume.
        self.constraints = constraints or []
        # The resolved design variables (entry dicts). The SIMPLEX vector is the
        # active non-thickness entries, in file order; the active THICKNESS
        # entries are the sizing's (derive_groups), never the simplex's. 'name'
        # knobs go into design.json, 'path' leaves become absolute overrides on
        # the per-evaluation copy of the project YAML (sized thicknesses too).
        self.variables = variables
        self.base_project = base_project          # the baseline project as a dict
        self.project_path = project_path          # the baseline project on disk
        active = [e for e in variables if e["active"] and not e["thickness"]]
        self.active = active
        self.var_names = [e["key"] for e in active]       # vector order, full keys (CSV/cache)
        self.var_labels = [e["label"] for e in active]    # compact, for figures/logs
        self.name_all = {e["key"]: e["baseline"] for e in variables if e["kind"] == "name"}
        self.name_idx = [(i, e["key"]) for i, e in enumerate(active) if e["kind"] == "name"]
        self.path_idx = [(i, e["key"]) for i, e in enumerate(active) if e["kind"] == "path"]
        self.path_frozen = [(e["key"], e["baseline"]) for e in variables if e["kind"] == "path" and not e["active"]]
        self.thickness_vars = [e for e in variables if e["thickness"] and e["active"]]
        self.groups = derive_groups(self.thickness_vars) if not args.no_sizing else {}
        if self.thickness_vars and args.no_sizing:
            log("sizing is off: the %d thickness variable(s) stay at the project's values" % len(self.thickness_vars))
        # the project's load cases this run uses (by name), the cruise and the
        # modes case; checked against the project so a renamed case is caught
        # before the first evaluation, not inside it.
        lc = spec["load_cases"]
        self.case_names = [str(c) for c in lc["cases"]]
        self.cruise_case = str(lc.get("cruise") or "")
        self.modes_case = str(lc.get("modes") or "")
        project_cases = [str(a.get("name")) for a in ((base_project.get("load_cases") or {}).get("aero") or [])]
        if project_cases:
            for nm in self.case_names + [n for n in (self.cruise_case, self.modes_case) if n]:
                if nm not in project_cases:
                    raise SystemExit("the optimisation file names the load case %r, which the project does not have (it has %s)" % (nm, project_cases))
        elif self.case_names or self.cruise_case or self.modes_case:
            log("  note: the project has no aero load cases of its own; the commandlet's default set runs and the file's case names are ignored")
        self.cm_tolerance = spec["constraints"]["trim"].get("cm_tolerance")
        self.out = os.path.abspath(args.out)
        os.makedirs(self.out, exist_ok=True)
        self.cache_path = os.path.join(self.out, "evaluations.json")
        self.state_path = os.path.join(self.out, "state.json")
        self.cache = self._load(self.cache_path, {"evaluations": []})
        self.state = self._load(self.state_path, {"thicknesses": None, "trim_start": None, "reference": None})
        # A changed variable set invalidates the positional cache key and the
        # simplex dimension: refuse to resume rather than silently mis-map.
        if self.cache["evaluations"]:
            old_n = len(self.cache["evaluations"][0].get("x", []))
            if old_n != len(self.var_names):
                raise SystemExit("The evaluations cache in %s has %d design variables but this configuration "
                                 "has %d active. Use a fresh --out for a changed variable set." % (self.out, old_n, len(self.var_names)))
        prior = self.state.get("variable_names")
        if prior is not None and prior != self.var_names:
            raise SystemExit("The run in %s was configured for variables %s but this configuration has %s. "
                             "Use a fresh --out for a changed variable set." % (self.out, prior, self.var_names))
        self.state["variable_names"] = self.var_names
        con_keys = [c["key"] for c in self.constraints]
        prior_con = self.state.get("constraint_keys")
        if prior_con is not None and prior_con != con_keys:
            log("  note: this run was configured for constraints %s but the config now has %s; "
                "cached evaluations keep their earlier scoring, new ones use the current bands." % (prior_con, con_keys))
        self.state["constraint_keys"] = con_keys
        self.n_eval = len(self.cache["evaluations"])
        # The cached measures re-scored with the current penalty weights, so a
        # resumed run is consistent with itself.
        for e in self.cache["evaluations"]:
            if e.get("measure") is not None:
                e["J"] = self.objective(e["measure"])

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

    # ---- the per-evaluation project (path overrides) ----
    def write_project(self, x, pass_dir, thicknesses):
        """The project file this evaluation runs on, and its cruise ratio k: a
        per-evaluation copy of the baseline project with the simplex's values,
        the frozen path baselines and the sized thicknesses ({group: t} from
        the last sizing; absent = the project's own) set as ABSOLUTE overrides,
        and its aero load cases cut down to the ones the optimisation file
        names. k follows the project's own v_c_k when present (so a v_c_k
        override or a file-set cruise ratio reaches the aero cruise)."""
        def cruise_k(proj):
            try:
                return float(path_get(proj, "load_cases.vn_diagram.v_c_k"))
            except Exception:  # noqa: BLE001
                return None
        proj = copy.deepcopy(self.base_project)
        overrides = list(self.path_frozen) + [(key, float(x[i])) for i, key in self.path_idx]
        for g, t in (thicknesses or {}).items():
            for p in self.groups.get(g, {}).get("paths", []):
                overrides.append((p, float(t)))
        apply_overrides(proj, overrides)
        if self.case_names:
            lc = proj.get("load_cases") or {}
            if lc.get("aero"):
                lc["aero"] = [a for a in lc["aero"] if str(a.get("name")) in self.case_names]
        # If a variable drives the cruise ratio v_c_k, widen the project's band
        # (v_c_k_min/v_c_k_max) to the variable's bounds: the commandlet clamps
        # the cruise ratio to that band, so without this the picker's range is
        # silently truncated to the file's default band and the sweep collapses.
        for e in self.variables:
            if e["kind"] == "path" and e["key"].replace(" ", "").endswith("vn_diagram.v_c_k"):
                prefix = e["key"][: -len("v_c_k")]
                try:
                    if math.isfinite(e["lo"]):
                        path_set(proj, prefix + "v_c_k_min", float(e["lo"]))
                    if math.isfinite(e["hi"]):
                        path_set(proj, prefix + "v_c_k_max", float(e["hi"]))
                except Exception:  # noqa: BLE001
                    pass
        out = os.path.join(pass_dir, "project.yaml")
        with open(out, "w", encoding="utf-8") as f:
            yaml.safe_dump(proj, f, sort_keys=False, default_flow_style=False)
        return out, cruise_k(proj)

    # ---- the design file (orchestration + 'name' knobs) ----
    def design_json(self, x, trim_start, cruise_k=None):
        # The 'name' knobs: every one present (frozen at baseline, active from
        # the vector) so the blocks below never KeyError; the geometry blocks
        # are emitted only when such knobs exist (otherwise geometry comes from
        # the overridden project YAML and the commandlet leaves it be). The
        # thicknesses are NOT here any more (2026-12-07): sized values go into
        # the project copy by path (write_project), so the file's structure
        # blocks cannot silently override them.
        nv = dict(self.name_all)
        for i, key in self.name_idx:
            nv[key] = x[i]
        k = nv.get("v_c_k", cruise_k if cruise_k is not None else 1.0)
        d = {"cruise": {"k": k, "bins": 40}}
        if self.cm_tolerance is not None:
            d["tolerances"] = {"cm": float(self.cm_tolerance)}
        if self.cruise_case or self.modes_case:
            d["cases"] = {k2: v for k2, v in (("cruise", self.cruise_case), ("modes", self.modes_case)) if v}
        if any(n in nv for n in ("span_scale", "chord_scale_root", "chord_scale_tip", "twist_add_mid", "twist_add_tip")):
            d["wing"] = {"entity": "Wing", "span_scale": nv.get("span_scale", 1.0), "chord_scale_root": nv.get("chord_scale_root", 1.0),
                         "chord_scale_tip": nv.get("chord_scale_tip", 1.0), "twist_add_mid": nv.get("twist_add_mid", 0.0), "twist_add_tip": nv.get("twist_add_tip", 0.0)}
        if "ht_chord_scale" in nv:
            d["ht"] = {"entity": "HT", "chord_scale": nv["ht_chord_scale"]}
        # The last evaluation's trimmed states as this one's starting points.
        if trim_start:
            d["trim_start"] = dict(trim_start)
        return d

    # ---- the two external steps ----
    def run_ue(self, design_path, project_path, out_dir):
        cmd = [self.args.ue, self.args.uproject, "-run=AerotelicRangeEval", "-RangeProject=" + os.path.abspath(project_path),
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
        # the sizing's groups file: what tacs_range_sizing.py reads (kind, match,
        # min, max); the paths are this driver's own bookkeeping
        groups_path = os.path.join(size_dir, "groups.json")
        with open(groups_path, "w", encoding="utf-8") as f:
            json.dump({g: {k: v for k, v in spec.items() if k != "paths" and v is not None} for g, spec in self.groups.items()}, f, indent=1)
        parts = ["cd %s" % to_wsl(TOOLS), "%s -u tacs_range_sizing.py --jobs %s --groups %s --out %s --ks-limit %g --f-min %g --modes-job 0 --modes 3 --max-iter %d --ftol %g%s" % (
            TACS_PYTHON, " ".join(to_wsl(j) for j in jobs), to_wsl(groups_path), to_wsl(size_dir), self.args.ks_limit, self.args.f_min, self.args.sizing_max_iter, self.args.sizing_ftol,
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
        # How many disconnected pieces the fuse produced (the boolean splits a
        # result into shells). my_drone's airframe is normally several pieces, so
        # the gap is a design with MORE pieces than the baseline (a body pulled
        # clear of what it joins); the gate for that is in evaluate(), below.
        m["n_components"] = int(air.get("n_components") or 1)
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
        # The commandlet runs the project's own aero cases (or its default set);
        # the count is whatever the project defines, so compare to the baseline's
        # rather than a fixed number -- a design that returns fewer cases than the
        # baseline dropped one (a partial failure) and is penalised.
        m["n_cases"] = len(cases)
        ref_cases = (self.state.get("reference") or {}).get("n_cases")
        if ref_cases is not None and len(cases) < ref_cases:
            m["penalty"] += 3.0 * (ref_cases - len(cases))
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
            ks_limit = float(self.args.ks_limit)
            if ks > ks_limit * (1.0 + 1e-3):
                m["penalty"] += 5.0 * (ks - ks_limit) / ks_limit
                m["notes"].append("structure: worst KS %.3f above %.3g (%s)" % (ks, ks_limit, sizing.get("worst_component")))
            if f1 is not None and np.isfinite(f1) and f1 < self.args.f_min * (1 - 1e-3):
                m["penalty"] += 5.0 * (self.args.f_min - f1) / self.args.f_min
                m["notes"].append("structure: f1 %.2f Hz below %.1f" % (f1, self.args.f_min))
        else:
            m["mass"] = m["mass_trim"]
            m["feasible"] = False
            if not self.args.no_sizing:
                m["penalty"] += 3.0
                m["notes"].append("structure: sizing failed")
        # user constraint functions (tail volume coefficients, ...): a value
        # outside its [lo, hi] band is penalised like the KS/f1 constraints, so a
        # violating design is never the feasible best (feasible-best needs
        # penalty == 0). Normalised by the band width (or the value when a side is
        # open) to put an O(0.3) coefficient on the same ~5 scale. Tail volumes
        # are geometric, so present even with --no-sizing.
        m["constraints"] = []
        for spec in self.constraints:
            fn = CONSTRAINT_FUNCTIONS.get(spec["key"])
            value = _f(fn["extract"](ue)) if fn else float("nan")
            lo, hi = spec["lo"], spec["hi"]
            feasible = True
            if np.isfinite(value):
                over = max(0.0,
                           (lo - value) if math.isfinite(lo) else 0.0,
                           (value - hi) if math.isfinite(hi) else 0.0)
                if over > 0.0:
                    feasible = False
                    width = (hi - lo) if (math.isfinite(lo) and math.isfinite(hi)) else max(abs(value), 1.0)
                    m["penalty"] += 5.0 * over / max(width, 1e-9)
                    m["notes"].append("%s %.4f outside [%s, %s]" % (
                        spec["label"], value,
                        ("%.4f" % lo) if math.isfinite(lo) else "-inf",
                        ("%.4f" % hi) if math.isfinite(hi) else "+inf"))
            else:
                # the metric was not emitted (e.g. a tail entity could not be
                # resolved): flag it, but do not penalise a missing diagnostic.
                feasible = None
                m["notes"].append("%s: not evaluated" % spec["label"])
            m["constraints"].append({"key": spec["key"], "label": spec["label"], "value": value, "lo": lo, "hi": hi, "feasible": feasible})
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
        log("eval %d %s: %s" % (idx, label or "", ", ".join("%s %.4g" % (lbl, val) for lbl, val in zip(self.var_labels, x))))
        thicknesses = self.state.get("thicknesses")
        trim_start = self.state.get("trim_start")
        record = {"index": idx, "key": self.key(x), "x": [float(a) for a in x], "label": label, "passes": [], "out": out_dir, "time": time.strftime("%Y-%m-%d %H:%M:%S")}
        measure = None
        for p in range(self.args.passes):
            pass_dir = os.path.join(out_dir, "pass%d" % (p + 1))
            os.makedirs(pass_dir, exist_ok=True)
            project_path, cruise_k = self.write_project(x, pass_dir, thicknesses)
            design = self.design_json(x, trim_start, cruise_k)
            design_path = os.path.join(pass_dir, "design.json")
            with open(design_path, "w", encoding="utf-8") as f:
                json.dump(design, f, indent=1)
            ue, t_ue = self.run_ue(design_path, project_path, pass_dir)
            if ue is None or not ue.get("ok"):
                err = (ue or {}).get("error", "no result")
                log("  pass %d: the design could not be evaluated: %s (%.0f s)" % (p + 1, err, t_ue))
                record["passes"].append({"pass": p + 1, "ok": False, "error": err, "seconds_ue": t_ue})
                measure = {"penalty": 10.0, "notes": ["design not buildable: " + str(err)[:200]], "mass": float("nan"), "l_over_d": float("nan"), "feasible": False, "cases": [], "cruise": {}}
                break
            # A fuse that pulled a body clear of what it joins makes MORE
            # disconnected pieces than the baseline airframe. Treat that as
            # infeasible and ignore it -- skip the costly sizing, score it like a
            # not-buildable design. (The airframe is normally several pieces, so
            # the test is "more pieces than the baseline", not "more than one".)
            nc = int(((ue.get("airframe") or {}).get("n_components")) or 1)
            ref_nc = (self.state.get("reference") or {}).get("n_components")
            if ref_nc is not None and nc > ref_nc:
                log("  pass %d: the fuse made %d disconnected pieces vs %d at baseline -- a body pulled clear; ignoring (%.0f s)" % (p + 1, nc, ref_nc, t_ue))
                record["passes"].append({"pass": p + 1, "ok": True, "disjoint": True, "n_components": nc, "seconds_ue": t_ue})
                measure = {"penalty": 10.0, "notes": ["airframe fuse made %d disconnected pieces vs %d at baseline (a body pulled clear): infeasible" % (nc, ref_nc)],
                           "mass": float("nan"), "l_over_d": float("nan"), "feasible": False, "cases": [], "cruise": {}, "n_components": nc}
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
            self.state["reference"] = {"mass": measure["mass"], "l_over_d": measure["l_over_d"],
                                       "n_components": measure.get("n_components", 1), "n_cases": measure.get("n_cases", 0)}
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
        # one column per active constraint value (fixed position before 'notes',
        # so the header and every row stay aligned on self.constraints' order)
        cmap = {c.get("key"): c for c in (m.get("constraints") or [])}
        cvals = ["%.5g" % _f((cmap.get(c["key"]) or {}).get("value")) for c in self.constraints]
        with open(path, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["eval", "label", "J", "penalty", "feasible"] + self.var_names + ["mass_trim", "mass", "l_over_d", "l_over_d_panel", "cl_cruise", "cd_induced", "cd_friction", "e_span", "f1", "worst_ks", "v_a"] + [c["key"] for c in self.constraints] + ["notes"])
            w.writerow([r["index"], r.get("label"), "%.5f" % r["J"], "%.4f" % m.get("penalty", 0), m.get("feasible")] + ["%.5g" % v for v in r["x"]] +
                       ["%.4f" % m.get("mass_trim", float("nan")), "%.4f" % m.get("mass", float("nan")), "%.3f" % m.get("l_over_d", float("nan")), "%.3f" % (cr.get("l_over_d_panel") or float("nan")),
                        "%.4f" % (cr.get("cl") or float("nan")), "%.5f" % (cr.get("cd_induced_trefftz") or float("nan")), "%.5f" % (cr.get("cd_friction") or float("nan")),
                        "%.3f" % (cr.get("span_efficiency") or float("nan")), "%.3f" % (m.get("f1") or float("nan")), "%.3f" % (m.get("worst_ks") or float("nan")),
                        "%.3f" % (m.get("v_a") or float("nan"))] + cvals + ["; ".join(m.get("notes") or [])])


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


# ---- the figures (2026-12-03) ----

def write_figures(ev, best, baseline):
    """Matplotlib figures of the run's evolution and efficacy, written beside
    report.md and returned as (caption, filename) for embedding. Reads the whole
    eval history from ev.cache. Empty if matplotlib is unavailable or there is
    nothing to plot; every figure is guarded so a plotting fault never sinks the
    report. Colours: feasible green, built-but-penalised amber, not-buildable red.
      1. convergence   -- J per eval + best-so-far + feasibility
      2. drivers       -- the two Breguet factors, L/D and mass, per eval
      3. variables     -- each active variable's trajectory, with bounds/baseline
      4. design_space  -- the two most-varied variables, scattered, coloured by J
      5. penalty       -- the summed penalty per eval (0 = feasible)
    """
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.lines import Line2D
    except Exception as e:  # noqa: BLE001
        log("  figures skipped: matplotlib unavailable (%s)" % e)
        return []
    out = ev.out
    evals = sorted(ev.cache.get("evaluations", []), key=lambda e: e.get("index", 0))
    if not evals:
        return []

    def meas(e):
        return e.get("measure") or {}

    idx = [e.get("index") for e in evals]
    J = [_f(e.get("J")) for e in evals]
    mass = [_f(meas(e).get("mass")) for e in evals]
    ld = [_f(meas(e).get("l_over_d")) for e in evals]
    pen = [_f(meas(e).get("penalty")) if meas(e).get("penalty") is not None else 0.0 for e in evals]
    feasible = [bool(meas(e).get("feasible")) and (meas(e).get("penalty") or 0) == 0 for e in evals]
    buildable = [math.isfinite(mass[i]) for i in range(len(evals))]
    GREEN, AMBER, RED, BLUE = "#2a9d2a", "#e08a1e", "#c0392b", "#1f4e8c"

    def colour(i):
        return GREEN if feasible[i] else (AMBER if buildable[i] else RED)

    colours = [colour(i) for i in range(len(evals))]
    best_idx = best.get("index")
    base_idx = baseline.get("index")
    figs = []

    def save(fig, fname, caption):
        path = os.path.join(out, fname)
        fig.savefig(path, dpi=110, bbox_inches="tight")
        plt.close(fig)
        figs.append((caption, fname))

    # 1. convergence
    try:
        best_so_far, run = [], float("inf")
        for j in J:
            if math.isfinite(j):
                run = min(run, j)
            best_so_far.append(run if math.isfinite(run) else float("nan"))
        fig, ax = plt.subplots(figsize=(8.0, 4.5))
        ax.scatter(idx, J, c=colours, s=28, zorder=3, edgecolors="none")
        ax.step(idx, best_so_far, where="post", color=BLUE, lw=1.8, zorder=2)
        if best_idx in idx:
            k = idx.index(best_idx)
            ax.scatter([best_idx], [J[k]], marker="*", s=280, c=BLUE, edgecolors="white", linewidths=0.8, zorder=4)
        ax.set_xlabel("evaluation")
        ax.set_ylabel("objective J = (m / (L/D)) / baseline + penalty")
        ax.set_title("Convergence (lower is better)")
        if min((j for j in J if math.isfinite(j) and j > 0), default=1.0) > 0:
            ax.set_yscale("log")  # a few penalised outliers would otherwise flatten the useful band
        ax.grid(True, alpha=0.3, which="both")
        handles = [Line2D([0], [0], marker="o", ls="", mfc=c, mec="none", label=l)
                   for c, l in [(GREEN, "feasible"), (AMBER, "penalised"), (RED, "not buildable")]]
        handles += [Line2D([0], [0], color=BLUE, lw=1.8, label="best so far"),
                    Line2D([0], [0], marker="*", ls="", mfc=BLUE, mec="white", ms=12, label="best feasible")]
        ax.legend(handles=handles, fontsize=8, loc="upper right")
        save(fig, "fig_convergence.png", "Convergence: objective per evaluation, best-so-far trace, feasibility")
    except Exception as e:  # noqa: BLE001
        log("  convergence figure failed: %s" % e)

    # 2. Breguet drivers: L/D and mass
    try:
        fig, ax = plt.subplots(figsize=(8.0, 4.5))
        ax2 = ax.twinx()
        ax.scatter(idx, ld, c=BLUE, s=24, label="cruise L/D", zorder=3)
        ax2.scatter(idx, mass, c=RED, s=24, marker="^", label="mass, kg", zorder=3)
        if best_idx in idx:
            k = idx.index(best_idx)
            if math.isfinite(ld[k]):
                ax.scatter([best_idx], [ld[k]], marker="*", s=240, c=BLUE, edgecolors="white", zorder=5)
            if math.isfinite(mass[k]):
                ax2.scatter([best_idx], [mass[k]], marker="*", s=240, c=RED, edgecolors="white", zorder=5)
        ax.set_xlabel("evaluation")
        ax.set_ylabel("cruise L/D  (higher is better)", color=BLUE)
        ax2.set_ylabel("mass, kg  (lower is better)", color=RED)
        ax.tick_params(axis="y", colors=BLUE)
        ax2.tick_params(axis="y", colors=RED)
        ax.set_title("Breguet drivers: range ~ (L/D) / m")
        ax.grid(True, alpha=0.3)
        save(fig, "fig_drivers.png", "Breguet drivers: cruise L/D and mass per evaluation (stars = best)")
    except Exception as e:  # noqa: BLE001
        log("  drivers figure failed: %s" % e)

    # variable matrix shared by figs 3 and 4
    names = ev.var_labels
    try:
        var_arr = np.array([[_f(xi) for xi in (e.get("x") or [])] for e in evals], dtype=float)
    except Exception:  # noqa: BLE001
        var_arr = np.zeros((len(evals), len(names)))

    # 3. variable trajectories
    try:
        nvar = len(names)
        if nvar and var_arr.shape[1] == nvar:
            cols = min(3, nvar)
            rows = int(math.ceil(nvar / cols))
            fig, axes = plt.subplots(rows, cols, figsize=(4.2 * cols, 2.6 * rows), squeeze=False)
            active = [e for e in ev.variables if e["active"]]
            for vi, nm in enumerate(names):
                ax = axes[vi // cols][vi % cols]
                ax.plot(idx, var_arr[:, vi], "-o", ms=3, lw=1.0, color=BLUE)
                e = active[vi] if vi < len(active) else None
                if e:
                    if math.isfinite(e["lo"]):
                        ax.axhline(e["lo"], ls="--", color="#999", lw=0.8)
                    if math.isfinite(e["hi"]):
                        ax.axhline(e["hi"], ls="--", color="#999", lw=0.8)
                    ax.axhline(e["baseline"], ls=":", color=GREEN, lw=1.0)
                if best_idx in idx:
                    k = idx.index(best_idx)
                    ax.scatter([best_idx], [var_arr[k, vi]], marker="*", s=130, c=RED, edgecolors="white", zorder=5)
                ax.set_title(nm, fontsize=9)
                ax.grid(True, alpha=0.3)
                ax.tick_params(labelsize=7)
            for k in range(nvar, rows * cols):
                axes[k // cols][k % cols].axis("off")
            fig.suptitle("Design variables over the run  (dashed = bounds, dotted = baseline, star = best)", fontsize=10)
            save(fig, "fig_variables.png", "Design-variable trajectories (bounds dashed, baseline dotted, best starred)")
    except Exception as e:  # noqa: BLE001
        log("  variables figure failed: %s" % e)

    # 4. design space, the two most-varied variables, coloured by J
    try:
        nvar = len(names)
        Jarr = np.array(J)
        good = np.isfinite(Jarr) & np.all(np.isfinite(var_arr), axis=1) if var_arr.size else np.array([])
        if nvar >= 2 and var_arr.shape[1] == nvar and good.sum() >= 3:
            variances = np.nanvar(var_arr[good], axis=0)
            pair = list(np.argsort(variances)[::-1][:2])
            i0, i1 = int(pair[0]), int(pair[1])
            fig, ax = plt.subplots(figsize=(7.2, 5.6))
            Jg = Jarr[good]
            # cap the colour scale at a robust upper percentile so a couple of
            # penalised outliers do not wash the good region to one flat colour
            vmax = float(np.nanpercentile(Jg, 90)) if Jg.size else None
            vmin = float(np.nanmin(Jg)) if Jg.size else None
            if vmax is not None and vmax <= vmin:
                vmax = float(np.nanmax(Jg))
            sc = ax.scatter(var_arr[good, i0], var_arr[good, i1], c=Jg, cmap="viridis", vmin=vmin, vmax=vmax, s=48, edgecolors="k", linewidths=0.3, zorder=3)
            fig.colorbar(sc, ax=ax, label="J (lower is better; colour capped at 90th pct)", extend="max")
            if best_idx in idx:
                k = idx.index(best_idx)
                ax.scatter([var_arr[k, i0]], [var_arr[k, i1]], marker="*", s=320, c="white", edgecolors="k", linewidths=1.2, zorder=5, label="best")
            if base_idx in idx:
                k = idx.index(base_idx)
                ax.scatter([var_arr[k, i0]], [var_arr[k, i1]], marker="s", s=90, facecolors="none", edgecolors="k", linewidths=1.2, zorder=5, label="baseline")
            ax.set_xlabel(names[i0])
            ax.set_ylabel(names[i1])
            ax.set_title("Design space: the two most-varied variables, coloured by J")
            ax.legend(fontsize=8, loc="best")
            ax.grid(True, alpha=0.3)
            save(fig, "fig_design_space.png", "Design space: sampled points over the two most-varied variables, coloured by objective")
        elif nvar == 1 and var_arr.shape[1] == 1 and good.sum() >= 3:
            fig, ax = plt.subplots(figsize=(7.2, 4.8))
            ax.scatter(var_arr[good, 0], Jarr[good], c=colours and [colours[i] for i in range(len(evals)) if good[i]], s=40, edgecolors="none")
            ax.set_xlabel(names[0])
            ax.set_ylabel("J (lower is better)")
            ax.set_title("Objective against the single design variable")
            ax.grid(True, alpha=0.3)
            save(fig, "fig_design_space.png", "Objective against the single active design variable")
    except Exception as e:  # noqa: BLE001
        log("  design-space figure failed: %s" % e)

    # 5. penalty per eval (efficacy / feasibility)
    try:
        fig, ax = plt.subplots(figsize=(8.0, 3.6))
        ax.bar(idx, pen, color=colours, width=0.85)
        ax.set_xlabel("evaluation")
        ax.set_ylabel("summed penalty")
        ax.set_title("Penalty per evaluation (0 = feasible); amber built-but-penalised, red not buildable")
        ax.grid(True, alpha=0.3, axis="y")
        save(fig, "fig_penalty.png", "Penalty per evaluation: how often the simplex strayed into infeasible designs")
    except Exception as e:  # noqa: BLE001
        log("  penalty figure failed: %s" % e)

    # 6. constraint functions per eval, each against its user band
    if ev.constraints:
        try:
            ncon = len(ev.constraints)
            fig, axes = plt.subplots(ncon, 1, figsize=(8.0, 2.6 * ncon), squeeze=False)
            for r, spec in enumerate(ev.constraints):
                ax = axes[r][0]
                vals = []
                for e in evals:
                    v = None
                    for c in (meas(e).get("constraints") or []):
                        if c.get("key") == spec["key"]:
                            v = c.get("value")
                            break
                    vals.append(_f(v))
                ax.scatter(idx, vals, c=colours, s=24, zorder=3, edgecolors="none")
                if math.isfinite(spec["lo"]):
                    ax.axhline(spec["lo"], color=RED, ls="--", lw=1.0, label="min %.4g" % spec["lo"])
                if math.isfinite(spec["hi"]):
                    ax.axhline(spec["hi"], color=RED, ls="--", lw=1.0, label="max %.4g" % spec["hi"])
                ax.set_ylabel(spec["label"], fontsize=8)
                ax.grid(True, alpha=0.3)
                ax.legend(fontsize=7, loc="best")
            axes[-1][0].set_xlabel("evaluation")
            axes[0][0].set_title("Constraint functions per evaluation (dashed = user band)")
            save(fig, "fig_constraints.png", "Constraint functions per evaluation against their user bands")
        except Exception as e:  # noqa: BLE001
            log("  constraints figure failed: %s" % e)

    log("  %d figure(s) written to %s" % (len(figs), out))
    return figs


# ---- the report ----

def write_report(ev, best, baseline, n_evals, iterations, seconds):
    out = ev.out
    m0, mb = baseline["measure"], best["measure"]
    lines = ["# Range optimisation of %s (electric Breguet: range ~ (L/D) / m)" % os.path.splitext(os.path.basename(ev.project_path))[0], "",
             "Run of %s; %d evaluations, %d simplex iterations, %.1f h." % (time.strftime("%Y-%m-%d"), n_evals, iterations, seconds / 3600.0), "",
             "| | baseline | best | change |", "|---|---|---|---|"]

    def row(name, a, b, fmt="%.4f", pct=True):
        try:
            ch = ("%+.1f%%" % (100 * (b / a - 1))) if pct and a not in (0, None) and b is not None else ""
            lines.append("| %s | %s | %s | %s |" % (name, fmt % a if a is not None else "-", fmt % b if b is not None else "-", ch))
        except (TypeError, ValueError):
            lines.append("| %s | %s | %s | |" % (name, a, b))
    names = ev.var_names
    for i, nme in enumerate(names):
        row(nme, baseline["x"][i], best["x"][i], "%.4g", pct=False)
    frozen = [e for e in ev.variables if not e["active"]]
    for e in frozen:
        row(e["key"] + " (frozen)", e["baseline"], e["baseline"], "%.4g", pct=False)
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
    if ev.constraints:
        def con_val(m, key):
            for c in (m.get("constraints") or []):
                if c.get("key") == key:
                    return c.get("value")
            return None
        lines += ["", "## Constraints (values held in a user band; a violated band penalises the design)", "",
                  "| function | min | max | baseline | best | best in band |", "|---|---|---|---|---|---|"]
        for spec in ev.constraints:
            a, b = con_val(m0, spec["key"]), con_val(mb, spec["key"])
            lo = ("%.4f" % spec["lo"]) if math.isfinite(spec["lo"]) else "-inf"
            hi = ("%.4f" % spec["hi"]) if math.isfinite(spec["hi"]) else "+inf"
            ok = ""
            if b is not None and np.isfinite(_f(b)):
                ok = "yes" if (spec["lo"] <= _f(b) <= spec["hi"]) else "NO"
            lines.append("| %s | %s | %s | %s | %s | %s |" % (
                spec["label"], lo, hi,
                "%.4f" % _f(a) if a is not None else "-",
                "%.4f" % _f(b) if b is not None else "-", ok))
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
    figs = write_figures(ev, best, baseline)
    if figs:
        lines += ["", "## Figures", ""]
        for cap, fn in figs:
            lines += ["**%s**" % cap, "", "![%s](%s)" % (cap, fn), ""]
    lines += ["", "Files: best/design.yaml (the project), evaluations.json, history.csv, eval_NNN/pass*/ (UE result.json, FEA jobs, sizing/)."]
    with open(os.path.join(out, "report.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    log("report written to %s" % os.path.join(out, "report.md"))


def _fmt_bound(v):
    return ("%.4g" % v) if v is not None and math.isfinite(v) else ("-inf" if v is None or v < 0 else "+inf")


def main(argv):
    import argparse
    from types import SimpleNamespace
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("optimization", help="the optimisation YAML (Model > Optimization writes it)")
    ap.add_argument("--out", default=None, help="output folder (default: the file's run.output)")
    ap.add_argument("--max-evals", type=int, default=None, help="override the file's run.max_evals")
    ap.add_argument("--budget-hours", type=float, default=None, help="override the file's run.budget_hours")
    ap.add_argument("--ue", default=UE_CMD)
    ap.add_argument("--uproject", default=UPROJECT)
    ap.add_argument("--ue-timeout", type=float, default=3600.0)
    ap.add_argument("--sizing-timeout", type=float, default=3600.0)
    ap.add_argument("--plan", action="store_true", help="print the resolved variables, sizing groups, load cases and settings, then exit (nothing runs)")
    ap.add_argument("--baseline-only", action="store_true")
    ap.add_argument("--x0", default=None, help="comma-separated start vector over the ACTIVE simplex variables (default: their baselines)")
    a = ap.parse_args(argv[1:])

    spec = load_optimization_yaml(a.optimization)
    run = spec["run"]
    structure = spec["constraints"]["structure"]
    out = os.path.abspath(a.out) if a.out else run.get("output")
    if not out:
        raise SystemExit("no output folder: set run.output in %s or pass --out" % a.optimization)
    args = SimpleNamespace(
        out=out, passes=int(run.get("passes", 2)), weight_tol=float(run.get("weight_tolerance", 0.02)),
        f_min=float(structure.get("f_min_hz", 6.0)), ks_limit=float(structure.get("ks_limit", 1.0)),
        no_sizing=not bool(run.get("sizing", True)), sizing_max_iter=int(run.get("sizing_max_iter", 12)),
        sizing_ftol=float(run.get("sizing_ftol", 1e-4)),
        ue=a.ue, uproject=a.uproject, ue_timeout=a.ue_timeout, sizing_timeout=a.sizing_timeout)
    max_evals = a.max_evals if a.max_evals is not None else int(run.get("max_evals", 60))
    budget_hours = a.budget_hours if a.budget_hours is not None else float(run.get("budget_hours", 10.0))
    project_path = spec["project"]
    if not os.path.isfile(project_path):
        raise SystemExit("the project %s named by %s does not exist" % (project_path, a.optimization))
    with open(project_path, "r", encoding="utf-8-sig") as f:
        base_project = yaml.safe_load(f)
    log("optimisation file %s" % spec["_file"])
    log("  project %s; output %s" % (project_path, out))
    variables = resolve_variables(spec, base_project)
    active = [e for e in variables if e["active"] and not e["thickness"]]
    sizing_vars = [e for e in variables if e["active"] and e["thickness"]]
    frozen = [e for e in variables if not e["active"]]
    log("simplex variables: %s%s" % ([e["label"] for e in active], ("; frozen " + str([e["label"] for e in frozen])) if frozen else ""))
    for e in active:
        log("  %s: baseline %.4g in [%s, %s], step %.3g" % (e["label"], e["baseline"], _fmt_bound(e["lo"]), _fmt_bound(e["hi"]), e["step"]))
    groups = derive_groups(sizing_vars)
    log("sizing variables: %d thickness path(s) in %d group(s)%s" % (len(sizing_vars), len(groups), " -- sizing is OFF, they stay at the project's values" if args.no_sizing else ""))
    for g, s in groups.items():
        log("  group %s: %s, bounds [%s, %s]" % (g, s["kind"] or "skin+rib", _fmt_bound(s["min"]) if s["min"] is not None else "default", _fmt_bound(s["max"]) if s["max"] is not None else "default"))
        for p, pat in zip(s["paths"], s["match"]):
            log("    %s  ->  /%s/" % (p, pat))
    constraints = resolve_constraints(spec)
    if constraints:
        log("constraints: " + "; ".join("%s in [%s, %s]" % (c["label"], _fmt_bound(c["lo"]), _fmt_bound(c["hi"])) for c in constraints))
    log("structure: failure index <= %g, first mode >= %g Hz%s" % (args.ks_limit, args.f_min,
        ("; trim |C_m| <= %g" % spec["constraints"]["trim"]["cm_tolerance"]) if spec["constraints"]["trim"].get("cm_tolerance") is not None else "; trim tolerance = the project's"))
    lc = spec["load_cases"]
    log("load cases: %s; cruise %s; modes %s" % (lc["cases"] or "all of the project's", lc.get("cruise") or "(V_C anchor / 'Cruise')", lc.get("modes") or "(first structural case)"))
    log("run: up to %d evaluations in %.1f h, %d pass(es), weight tolerance %.3g, sizing %s (%d iterations, ftol %g)" % (
        max_evals, budget_hours, args.passes, args.weight_tol, "off" if args.no_sizing else "on", args.sizing_max_iter, args.sizing_ftol))
    if a.plan:
        # the Evaluator's own checks (load-case names, a resumable output folder) without running anything
        existed = os.path.isdir(out)
        Evaluator(args, spec, variables, base_project, project_path, constraints=constraints)
        if not existed and os.path.isdir(out) and not os.listdir(out):
            os.rmdir(out)   # the Evaluator makes its folder; a plan leaves nothing behind
        log("plan only: nothing was run")
        return 0

    os.makedirs(out, exist_ok=True)
    # the run records its own set-up
    shutil.copy(spec["_file"], os.path.join(out, "optimization.yaml"))
    ev = Evaluator(args, spec, variables, base_project, project_path, constraints=constraints)
    ev.state["optimization_file"] = spec["_file"]
    t_start = time.time()
    x0 = np.array([e["baseline"] for e in active], dtype=np.float64)
    if a.x0:
        x0 = np.array([float(s) for s in a.x0.split(",")], dtype=np.float64)
        if len(x0) != len(active):
            raise SystemExit("--x0 has %d values but %d simplex variables are active" % (len(x0), len(active)))
    lo = np.array([e["lo"] for e in active])
    hi = np.array([e["hi"] for e in active])
    step = np.array([e["step"] for e in active])
    baseline = ev.evaluate(x0, label="baseline")
    if a.baseline_only or len(active) == 0:
        if len(active) == 0:
            log("no active simplex variables; evaluated the baseline only")
            write_report(ev, baseline, baseline, 1, 0, time.time() - t_start)
        return 0
    xb, fb, n_evals, iterations = nelder_mead(ev.evaluate, x0, lo, hi, step, max_evals, budget_hours * 3600.0, t_start)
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
    log("best J %.4f (eval %d): %s" % (best["J"], best["index"], ", ".join("%s %.4g" % (lbl, v) for lbl, v in zip(ev.var_labels, best["x"]))))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
