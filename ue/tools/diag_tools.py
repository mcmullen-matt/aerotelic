"""The READ-ONLY tools a diagnostic agent may call over the optimisation runs
(2026-12-07): bounded, sandboxed, each answer naming the file it came from.

WHY TOOLS AND NOT A DUMP. The person who diagnosed opt5 did not read the run
folder; they read history.csv, formed a hypothesis, then pulled the baseline's
sizing summary, then the groups file, then the project's masses -- one file at
a time as the hypothesis sharpened. An agent works the same way and works
badly when handed a 20 MB evaluations.json. These tools let it ask for one
thing at a time, and every answer is bounded in size.

THE SANDBOX. Every path is resolved and must lie under the root the caller
sets (the Projects folder, by default the run's parent); anything else is
refused. Nothing here writes. The agent may diagnose, never change a run.

THE CONTRACT. Each tool returns a JSON-serialisable dict (or list) that
carries a `source` naming the file(s) it read, so the agent can cite them and
the user can check. Errors come back as {"error": "..."} rather than raising,
so the agent sees them and adapts.
"""

import json
import os

import diag_manifest as dm
import diag_store as ds

#: the most characters one text read may return (an agent asks again for more)
MAX_TEXT_CHARS = 12000


class Sandbox:
    """Paths the tools may read: anything under `root`."""

    def __init__(self, root):
        self.root = os.path.normcase(os.path.realpath(root))

    def resolve(self, path):
        """The real path, or raises ValueError when it leaves the root."""
        real = os.path.realpath(path)
        if not os.path.normcase(real).startswith(self.root + os.sep) and os.path.normcase(real) != self.root:
            raise ValueError("refused: %s is outside the diagnosis root %s" % (path, self.root))
        return real


class Tools:
    """The tool functions, bound to a sandbox and (optionally) an episode store.
    `definitions()` gives the API tool list; `call(name, args)` dispatches."""

    def __init__(self, root, store=None, current_run=None):
        self.box = Sandbox(root)
        self.store = store
        self.current_run = current_run
        self.calls = []   # the trace: (name, args, chars returned)

    # ---- the tools ----

    def list_runs(self, directory=None):
        """Every optimisation run folder under a directory (default: the root),
        newest first: name, evaluations, feasible count, best J, finished?"""
        d = self.box.resolve(directory or self.box.root)
        rows = dm.list_runs(d)
        return {"source": d, "runs": rows}

    def run_summary(self, run):
        """The manifest of one run: its configuration (variables with bounds,
        sizing groups, constraints, load cases, run settings), its progress
        (counts, best, constraint activity, penalty categories), the baseline
        evaluation's sizing and trims, and OBSERVATIONS -- statements of fact a
        reader would otherwise infer from conventions. ~20 kB. Start here."""
        d = self._run(run)
        return dm.run_manifest(d)

    def eval_detail(self, run, index):
        """One evaluation: its variables against their bounds, its measures,
        each case's trim (alpha, control, C_L, C_m, within tolerance?), the
        airframe (mass, cg, areas), the V-n speeds, the sizing outcome, the
        per-pass summary and the as-drawn structure."""
        d = self._run(run)
        man = dm.run_manifest(d, with_baseline=False)
        rows, _ = dm._read_history(d)
        return dm.eval_manifest(d, int(index), man.get("configuration"), rows)

    def sizing_detail(self, run, index):
        """The full sizing result of one evaluation's last pass: every group's
        thickness from->to with bounds, the per-job worst failure index and
        component, the frequencies, SLSQP's status and message, warnings, and
        the sizing log's tail."""
        d = self._run(run)
        pad = os.path.join(d, "eval_%03d" % int(index))
        passes = sorted(p for p in os.listdir(pad) if p.startswith("pass")) if os.path.isdir(pad) else []
        if not passes:
            return {"error": "no evaluation %d in %s" % (int(index), d)}
        sdir = os.path.join(pad, passes[-1], "sizing")
        sizing = dm._read_json(os.path.join(sdir, "sizing.json"))
        if sizing is None:
            return {"error": "no sizing.json (sizing off, or it failed)", "log_tail": dm._tail(os.path.join(sdir, "log.txt"), 25), "source": sdir}
        out = {k: sizing.get(k) for k in ("ok", "feasible", "ks_limit", "f_min", "mass", "mass_structure", "mass_structure_baseline",
                                           "worst_ks", "worst_component", "worst_job", "f1", "f1_baseline", "frequencies", "slsqp",
                                           "evaluations", "seconds", "warnings", "balanced")}
        out["slsqp_meaning"] = dm.SLSQP_STATUS.get((sizing.get("slsqp") or {}).get("status"))
        groups = dm._read_json(os.path.join(sdir, "groups.json")) or {}
        start = sizing.get("thicknesses_job") or sizing.get("thicknesses_start") or {}
        out["thicknesses_mm"] = []
        for g, t in sorted((sizing.get("thicknesses") or {}).items()):
            lo, hi = (groups.get(g) or {}).get("min"), (groups.get(g) or {}).get("max")
            row = {"group": g, "from": _mm(start.get(g)), "to": _mm(t), "min": _mm(lo), "max": _mm(hi)}
            which = dm._on_bound(dm._f(t), lo, hi)
            if which:
                row["on_bound"] = which
            out["thicknesses_mm"].append(row)
        out["per_job"] = sizing.get("per_job")
        ks = sorted((sizing.get("ks") or []), key=lambda r: -dm._f(r.get("value"), 0.0))
        out["highest_failure_indices"] = ks[:12]
        out["summary_txt"] = dm._tail(os.path.join(sdir, "summary.txt"), 30)
        out["source"] = os.path.join(sdir, "{sizing,groups}.json + summary.txt")
        return out

    def project_summary(self, run_or_project):
        """The project a run was run on, in derived form: entities with
        placement and anchors, bodies with material and skin thickness,
        structure thicknesses, the point masses and the cg they imply, the
        boolean, the V-n spec, and each load case with its control surface.
        Pass a run folder (its per-evaluation project copy is used -- what the
        run actually ran on) or a project YAML path."""
        p = self.box.resolve(run_or_project)
        if os.path.isdir(p):
            copy = os.path.join(p, "eval_001", "pass1", "project.yaml")
            if os.path.isfile(copy):
                return dm.project_manifest(copy)
            spec = dm._read_yaml(os.path.join(p, "optimization.yaml")) or {}
            proj = spec.get("project")
            if proj:
                return dm.project_manifest(proj if os.path.isabs(proj) else os.path.join(p, proj))
            return {"error": "no project copy and no optimization.yaml in %s" % p}
        return dm.project_manifest(p)

    def compare_runs(self, run_a, run_b):
        """Two runs side by side: configuration differences (settings, bounds,
        variables, groups), each one's progress and baseline (as-drawn mode,
        sized mode, feasibility, mass, L/D, cg) -- for 'what changed between
        the run that worked and this one'."""
        a, b = dm.run_manifest(self._run(run_a)), dm.run_manifest(self._run(run_b))
        def base(m):
            e = m.get("baseline_evaluation") or {}
            sz = e.get("sizing") or {}
            air = e.get("airframe") or {}
            return {"as_drawn": e.get("as_drawn"), "sized_first_mode_hz": (sz.get("first_mode_hz") or {}).get("to"),
                    "sizing_feasible": sz.get("feasible"), "slsqp": (sz.get("slsqp") or {}).get("meaning"),
                    "groups_on_a_bound": sz.get("groups_on_a_bound"), "mass_kg": air.get("mass_kg"), "cg": air.get("mass_centre"),
                    "measures": e.get("measures"), "cases": [{k: c.get(k) for k in ("name", "trimmed", "within_tolerance", "alpha_deg", "control_deg", "cm")} for c in (e.get("cases") or [])]}
        def cfg(m):
            c = m.get("configuration") or {}
            return {"run_settings": c.get("run_settings"), "structural_limits": c.get("structural_limits"),
                    "simplex": {v["label"]: [v.get("min"), v.get("max")] for v in (c.get("simplex_variables") or [])},
                    "groups": {g["group"]: [g.get("min"), g.get("max"), len(g["members"])] for g in (c.get("sizing_groups") or [])},
                    "constraints": c.get("constraint_functions"), "load_cases": c.get("load_cases")}
        ca, cb = cfg(a), cfg(b)
        diffs = _diff(ca, cb)
        return {"run_a": a["run"]["name"], "run_b": b["run"]["name"],
                "configuration_differences": diffs,
                "progress": {"a": a.get("progress"), "b": b.get("progress")},
                "baseline": {"a": base(a), "b": base(b)},
                "observations": {"a": a.get("observations"), "b": b.get("observations")},
                "source": "optimization.yaml, history.csv, eval_001/* of both runs"}

    def driver_log(self, run, lines=60):
        """The last N lines of the driver's console log (launch lines, each
        evaluation's pass results and penalty notes, errors)."""
        d = self._run(run)
        return {"source": os.path.join(d, "driver_log.txt"), "lines": dm._tail(os.path.join(d, "driver_log.txt"), int(lines))}

    def read_text(self, path, start_line=1, max_lines=200):
        """A bounded read of any text file under the root (a sizing log, a UE
        log, summary.txt, report.md, the optimisation YAML, a project copy):
        lines [start_line, start_line + max_lines). Answers are capped at
        ~12 kB; ask again with a later start_line for more."""
        p = self.box.resolve(path)
        if not os.path.isfile(p):
            return {"error": "no such file: %s" % path}
        out, n, total = [], 0, 0
        with open(p, "r", encoding="utf-8", errors="replace") as fh:
            for i, ln in enumerate(fh, 1):
                total = i
                if i < int(start_line) or len(out) >= int(max_lines):
                    continue
                ln = ln.rstrip("\n")
                if n + len(ln) > MAX_TEXT_CHARS:
                    out.append("... (truncated at %d characters; ask again from line %d)" % (MAX_TEXT_CHARS, i))
                    break
                out.append(ln)
                n += len(ln) + 1
        return {"source": p, "start_line": int(start_line), "lines_returned": len(out), "total_lines": total, "text": "\n".join(out)}

    def search_episodes(self, query, limit=5):
        """Past diagnoses whose words match the query (full-text, best first),
        each with the user's verdict and the outcome of the run that followed,
        when recorded. Use to find how a similar failure was explained before."""
        if self.store is None:
            return {"error": "no episode library is open"}
        hits = self.store.search(query, int(limit))
        return {"source": self.store.path, "episodes": [{"id": i, "rank": r, "text": self.store.describe(i)} for i, r, _ in hits]}

    def similar_episodes(self, run=None, limit=5):
        """Past diagnoses of runs that FAILED THE SAME WAY as this one (by run
        signature: dominant penalties, active constraints, feasibility, sizing
        behaviour), best first, with verdicts and outcomes. Default run: the one
        being diagnosed."""
        if self.store is None:
            return {"error": "no episode library is open"}
        d = self._run(run or self.current_run)
        man = dm.run_manifest(d, with_baseline=True)
        hits = self.store.similar(man, int(limit), exclude_run=d)
        return {"source": self.store.path, "signature": ds.signature(man),
                "episodes": [{"id": i, "score": round(s, 2), "why": w, "text": self.store.describe(i)} for i, s, w in hits]}

    def episode(self, episode_id):
        """One past diagnosis in full: findings, report, verdicts, outcomes."""
        if self.store is None:
            return {"error": "no episode library is open"}
        try:
            ep = self.store.get(int(episode_id))
        except KeyError as e:
            return {"error": str(e)}
        ep.pop("trace", None)
        return ep

    # ---- plumbing ----

    def _run(self, run):
        # a bare run name ("my_drone_opt6") is the folder of that name under
        # the root -- the first live diagnosis spent three calls learning that
        # the tool wanted a full path (2026-12-07)
        if run and not os.path.isabs(run) and not os.path.isdir(run):
            candidate = os.path.join(self.box.root, run)
            if os.path.isdir(candidate):
                run = candidate
        d = self.box.resolve(run)
        if not os.path.isdir(d):
            raise ValueError("no such run folder: %s (give a run name under %s or a full path)" % (run, self.box.root))
        return d

    #: name -> (method, description, parameters JSON schema)
    def definitions(self):
        S = {"type": "string"}
        I = {"type": "integer"}
        def tool(name, params, required):
            fn = getattr(self, name)
            return {"name": name, "description": " ".join(fn.__doc__.split()),
                    "input_schema": {"type": "object", "properties": params, "required": required, "additionalProperties": False}}
        return [
            tool("list_runs", {"directory": {**S, "description": "a directory under the root (default: the root)"}}, []),
            tool("run_summary", {"run": {**S, "description": "a run folder"}}, ["run"]),
            tool("eval_detail", {"run": S, "index": {**I, "description": "the evaluation number (1 = the baseline)"}}, ["run", "index"]),
            tool("sizing_detail", {"run": S, "index": I}, ["run", "index"]),
            tool("project_summary", {"run_or_project": {**S, "description": "a run folder or a project .yaml"}}, ["run_or_project"]),
            tool("compare_runs", {"run_a": S, "run_b": S}, ["run_a", "run_b"]),
            tool("driver_log", {"run": S, "lines": {**I, "description": "how many lines from the end (default 60)"}}, ["run"]),
            tool("read_text", {"path": S, "start_line": I, "max_lines": I}, ["path"]),
            tool("search_episodes", {"query": S, "limit": I}, ["query"]),
            tool("similar_episodes", {"run": S, "limit": I}, []),
            tool("episode", {"episode_id": I}, ["episode_id"]),
        ]

    def call(self, name, args):
        """Dispatch one tool call; returns (text, is_error). Never raises."""
        fn = getattr(self, name, None)
        if fn is None or name.startswith("_") or name in ("call", "definitions"):
            return json.dumps({"error": "unknown tool %s" % name}), True
        try:
            result = fn(**(args or {}))
            text = json.dumps(result, default=str, ensure_ascii=False)
            is_error = isinstance(result, dict) and "error" in result and len(result) <= 3
        except (ValueError, TypeError, OSError, KeyError) as e:
            text, is_error = json.dumps({"error": "%s: %s" % (type(e).__name__, e)}), True
        self.calls.append({"tool": name, "args": args, "chars": len(text), "error": is_error})
        return text, is_error


def _mm(v):
    x = dm._f(v)
    return round(1e3 * x, 4) if dm._finite(x) else None


def _diff(a, b, prefix=""):
    """The leaves where two nested dicts differ: [{path, a, b}]."""
    out = []
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            out += _diff(a.get(k), b.get(k), prefix + ("." if prefix else "") + str(k))
    elif a != b:
        out.append({"path": prefix, "a": a, "b": b})
    return out
