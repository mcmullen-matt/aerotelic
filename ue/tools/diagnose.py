"""Diagnose an optimisation run with Claude (2026-12-07).

    python diagnose.py <run folder> [--question "..."] [--model claude-opus-5] [--effort high]
                       [--root <dir>] [--db <file>] [--max-turns 25] [--no-store] [--dry-run]
    python diagnose.py tools <run folder>          the tools' answers, no model (checks the plumbing)
    python diagnose.py verdict <episode> correct|partial|wrong [--note "..."]
    python diagnose.py outcome <episode> --next <run folder> [--remedy "..."] [--note "..."]
    python diagnose.py episodes [--project NAME]   the library

WHAT IT IS. An agent: Claude with read-only TOOLS over the run folders
(diag_tools.py), a BRIEFING of the pipeline, its artefacts, their conventions
and the known failure patterns (diag_briefing.md), and an EPISODE LIBRARY of
past diagnoses with the user's verdicts and the outcomes of the runs that
followed (diag_store.py). It investigates the way a person would -- summary
first, then the file that would confirm the hypothesis -- and ends by
submitting a structured report (findings with evidence and remedies) which
is printed, written beside the run as diagnosis_<time>.md, and stored as a
new episode. The user then records a verdict, and later the outcome; both
feed the next diagnosis through retrieval. That is how it learns without a
model being trained.

WHY A MANUAL LOOP. The SDK's beta tool runner would drive the loop; a manual
loop (the documented alternative) keeps the full trace for the episode, lets
every tool result be bounded, caps the turns, and has no beta dependency.

COST. Opus 5 by default (the briefing is cached across turns; the tool
results dominate). A diagnosis is tens of thousands of input tokens and a few
thousand output -- about a dollar. --model claude-sonnet-5 for a fifth of
that once the evaluation set says it is good enough.

The API key: ANTHROPIC_API_KEY in the environment, else the first line of
%LOCALAPPDATA%\\MS2 Aerodynamics\\WingDesigner\\anthropic.key (the file is what
the application uses when it launches this tool, since a child process never
sees an interactive shell's variables). The SDK lives in its own venv over
the WingDesigner environment -- devel_1\\aerotelic_opt\\diag_venv -- so that
installing it never touches the environment a running optimisation uses;
ue\\tools\\diagnose.bat runs this file with that venv's python.
"""

import datetime
import hashlib
import json
import os
import sys
import time

import diag_manifest as dm
import diag_store as ds
import diag_tools as dt

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
BRIEFING_PATH = os.path.join(TOOLS_DIR, "diag_briefing.md")
DEFAULT_MODEL = "claude-opus-5"

#: list prices, USD per million tokens (Anthropic first-party, cached 2026-06):
#: input, output, cache write, cache read
PRICES = {
    "claude-opus-5": (5.0, 25.0, 6.25, 0.5),
    "claude-sonnet-5": (2.0, 10.0, 2.5, 0.2),
    "claude-haiku-4-5": (1.0, 5.0, 1.25, 0.1),
    "claude-fable-5-1": (10.0, 50.0, 12.5, 1.0),
}

REPORT_TOOL = {
    "name": "submit_report",
    "description": "Submit the final diagnosis. Call exactly once, when the investigation is complete. Ends the session.",
    "strict": True,
    "input_schema": {
        "type": "object",
        "properties": {
            "summary": {"type": "string", "description": "The diagnosis in prose, under 400 words, leading with the most consequential finding. Markdown."},
            "findings": {
                "type": "array",
                "items": {
                    "type": "object",
                    "properties": {
                        "title": {"type": "string"},
                        "category": {"type": "string", "enum": ["sizing", "constraints", "trim", "mass_model", "configuration", "search", "geometry", "other"]},
                        "finding": {"type": "string", "description": "what the files show"},
                        "inference": {"type": "string", "description": "what you conclude from it, marked as inference"},
                        "evidence": {"type": "array", "items": {"type": "string"}, "description": "file paths and the numbers read from them"},
                        "remedy": {"type": "string", "description": "the option, with the exact setting or project field and the expected effect"},
                        "confidence": {"type": "string", "enum": ["high", "medium", "low"]},
                    },
                    "required": ["title", "category", "finding", "inference", "evidence", "remedy", "confidence"],
                    "additionalProperties": False,
                },
            },
            "undetermined": {"type": "array", "items": {"type": "string"}, "description": "what could not be settled and which file would settle it"},
        },
        "required": ["summary", "findings", "undetermined"],
        "additionalProperties": False,
    },
}


def log(msg):
    print(time.strftime("%H:%M:%S ") + msg, flush=True)


def key_file_path():
    base = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
    return os.path.join(base, "MS2 Aerodynamics", "WingDesigner", "anthropic.key")


def api_key():
    """The API key: ANTHROPIC_API_KEY in the environment, else the first line of
    the per-user key file (%LOCALAPPDATA%\\MS2 Aerodynamics\\WingDesigner\\
    anthropic.key). The file exists because the application launches this
    tool from its own process, which never sees an interactive shell's
    variables; it is the same directory the material library lives in.
    Returns None when neither is set (the SDK then tries its own profile)."""
    env = os.environ.get("ANTHROPIC_API_KEY")
    if env:
        return env.strip()
    path = key_file_path()
    if os.path.isfile(path):
        with open(path, "r", encoding="utf-8-sig") as fh:
            for line in fh:
                line = line.strip()
                if line and not line.startswith("#"):
                    return line
    return None


def briefing():
    with open(BRIEFING_PATH, "r", encoding="utf-8") as fh:
        text = fh.read()
    version = text.splitlines()[0].split(":", 1)[1].strip() if text.startswith("briefing_version:") else "?"
    return text, version + "+" + hashlib.sha1(text.encode("utf-8")).hexdigest()[:8]


def cost_usd(model, usage):
    p = PRICES.get(model)
    if not p:
        return None
    inp = getattr(usage, "input_tokens", 0) or 0
    out = getattr(usage, "output_tokens", 0) or 0
    cw = getattr(usage, "cache_creation_input_tokens", 0) or 0
    cr = getattr(usage, "cache_read_input_tokens", 0) or 0
    return (inp * p[0] + out * p[1] + cw * p[2] + cr * p[3]) / 1e6


def default_question(run_dir):
    man = dm.run_manifest(run_dir, with_baseline=False)
    prog = man.get("progress") or {}
    if not prog.get("evaluations"):
        return "The run has produced no evaluations yet. Why not, and what should be checked?"
    if not (prog.get("feasible") or {}).get("count"):
        return "No evaluation of this run is feasible. What is limiting it, and what would change that?"
    if (prog.get("best") or {}).get("eval") == 1 and prog.get("evaluations", 0) >= 5:
        return "No evaluation has improved on the baseline. Why is the search not finding a better design, and what would change that?"
    return "What is limiting this run's progress toward better range, and what would change that?"


# ---------------------------------------------------------------------------
# the agent
# ---------------------------------------------------------------------------

def diagnose(run_dir, question, model, effort, root, store, max_turns, dry_run):
    run_dir = os.path.abspath(run_dir)
    tools = dt.Tools(root, store, current_run=run_dir)
    text, version = briefing()
    man = dm.run_manifest(run_dir)
    if dry_run:
        # the plumbing: what the model would be told, and what the tools answer
        print("--- briefing %s (%d chars) ---" % (version, len(text)))
        print("--- question ---\n" + question)
        print("--- tools ---")
        for d in tools.definitions() + [REPORT_TOOL]:
            print("  %-18s %s" % (d["name"], d["description"][:110]))
        print("--- run_summary observations ---")
        for o in man.get("observations") or []:
            print("  -", o)
        print("--- similar episodes ---")
        print(json.dumps(tools.similar_episodes(run_dir, 3), indent=1, default=str)[:3000])
        return None

    import anthropic   # only here: the plumbing above must work without the SDK
    client = anthropic.Anthropic(api_key=api_key())
    system = [{"type": "text", "text": text, "cache_control": {"type": "ephemeral"}}]
    tool_defs = tools.definitions() + [REPORT_TOOL]
    messages = [{"role": "user", "content":
                 "Diagnose the optimisation run at %s.\n\nQuestion: %s\n\nThe run folder's name is %s. Begin with run_summary." % (run_dir, question, os.path.basename(run_dir))}]
    kwargs = {"model": model, "max_tokens": 16000, "system": system, "tools": tool_defs, "messages": messages}
    if effort:
        kwargs["output_config"] = {"effort": effort}
    t0 = time.time()
    usage_total = {"input_tokens": 0, "output_tokens": 0, "cache_creation_input_tokens": 0, "cache_read_input_tokens": 0}
    cost = 0.0
    report = None
    turns = 0
    final_text = ""
    while turns < max_turns:
        turns += 1
        response = client.messages.create(**kwargs)
        u = response.usage
        for k in usage_total:
            usage_total[k] += getattr(u, k, 0) or 0
        c = cost_usd(model, u)
        if c is not None:
            cost += c
        if response.stop_reason == "refusal":
            log("the model declined (%s)" % getattr(getattr(response, "stop_details", None), "category", "?"))
            break
        messages.append({"role": "assistant", "content": response.content})
        tool_uses = [b for b in response.content if b.type == "tool_use"]
        texts = [b.text for b in response.content if b.type == "text"]
        if texts:
            final_text = "\n".join(texts)
        if not tool_uses:
            break   # end_turn without a report: keep its prose
        results = []
        for tu in tool_uses:
            if tu.name == "submit_report":
                report = tu.input
                results.append({"type": "tool_result", "tool_use_id": tu.id, "content": "report received"})
                continue
            out, is_err = tools.call(tu.name, tu.input)
            log("  %s(%s) -> %d chars%s" % (tu.name, ", ".join("%s=%s" % (k, str(v)[:40]) for k, v in (tu.input or {}).items()), len(out), " ERROR" if is_err else ""))
            results.append({"type": "tool_result", "tool_use_id": tu.id, "content": out, "is_error": is_err})
        messages.append({"role": "user", "content": results})
        if report is not None:
            break
    seconds = time.time() - t0
    if report is None:
        report = {"summary": final_text or "(the model ended without a report)", "findings": [], "undetermined": ["the model did not call submit_report"]}
    log("done in %.0f s, %d turn(s), %d tool call(s), tokens in %d (cache read %d) out %d, cost $%.3f" % (
        seconds, turns, len(tools.calls), usage_total["input_tokens"] + usage_total["cache_read_input_tokens"] + usage_total["cache_creation_input_tokens"],
        usage_total["cache_read_input_tokens"], usage_total["output_tokens"], cost))
    md = render(run_dir, question, report, model, version, tools.calls, usage_total, cost, seconds)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = os.path.join(run_dir, "diagnosis_%s.md" % stamp)
    with open(out_path, "w", encoding="utf-8") as fh:
        fh.write(md)
    print("\n" + md)
    print("written to %s" % out_path)
    if store is not None:
        eid = store.add_episode(run_dir, question, man, report.get("findings"), md, trace=tools.calls, model=model,
                                briefing_version=version, input_tokens=usage_total["input_tokens"] + usage_total["cache_read_input_tokens"] + usage_total["cache_creation_input_tokens"],
                                output_tokens=usage_total["output_tokens"], cost_usd=cost, seconds=seconds)
        print("stored as episode %d -- record your verdict:  python diagnose.py verdict %d correct|partial|wrong --note \"...\"" % (eid, eid))
    return report


def render(run_dir, question, report, model, version, calls, usage, cost, seconds):
    lines = ["# Diagnosis of %s" % os.path.basename(run_dir), "",
             "%s -- %s, briefing %s, %d tool call(s), %.0f s, $%.3f" % (datetime.datetime.now().strftime("%Y-%m-%d %H:%M"), model, version, len(calls), seconds, cost), "",
             "**Question.** %s" % question, "", report.get("summary") or "", ""]
    if report.get("findings"):
        lines += ["## Findings", ""]
        for i, f in enumerate(report["findings"], 1):
            lines += ["### %d. %s  (%s, confidence %s)" % (i, f.get("title"), f.get("category"), f.get("confidence")), "",
                      "**Shown by the files.** %s" % f.get("finding"), "",
                      "**Inferred.** %s" % f.get("inference"), ""]
            if f.get("evidence"):
                lines += ["Evidence:"] + ["- %s" % e for e in f["evidence"]] + [""]
            lines += ["**Option.** %s" % f.get("remedy"), ""]
    if report.get("undetermined"):
        lines += ["## Not determined", ""] + ["- %s" % u for u in report["undetermined"]] + [""]
    lines += ["## Investigation", ""] + ["- %s(%s) -> %d chars%s" % (c["tool"], json.dumps(c.get("args") or {}, default=str), c["chars"], " (error)" if c.get("error") else "") for c in calls]
    lines += ["", "tokens: input %d, cache read %d, cache write %d, output %d" % (usage["input_tokens"], usage["cache_read_input_tokens"], usage["cache_creation_input_tokens"], usage["output_tokens"])]
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main(argv):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("target", help="a run folder; or one of: tools, verdict, outcome, episodes")
    ap.add_argument("rest", nargs="*")
    ap.add_argument("--question", "-q", default=None)
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--effort", default="high", choices=("low", "medium", "high", "xhigh", "max"))
    ap.add_argument("--root", default=os.environ.get("AEROTELIC_DIAG_ROOT"), help="the folder the tools may read (default: the run's parent)")
    ap.add_argument("--db", default=None, help="the episode library (default: the per-user diagnostics.sqlite)")
    ap.add_argument("--max-turns", type=int, default=25)
    ap.add_argument("--no-store", action="store_true", help="do not record this diagnosis as an episode")
    ap.add_argument("--dry-run", action="store_true", help="show the briefing, tools and observations; call no model")
    ap.add_argument("--note", default=None)
    ap.add_argument("--next", dest="next_run", default=None)
    ap.add_argument("--remedy", default=None)
    ap.add_argument("--project", default=None)
    a = ap.parse_args(argv[1:])

    if a.target in ("verdict", "outcome", "episodes", "tools"):
        if a.target == "tools":
            if not a.rest:
                raise SystemExit("tools: give a run folder")
            run = os.path.abspath(a.rest[0])
            root = a.root or os.path.dirname(run)
            with ds.Store(a.db) as st:
                t = dt.Tools(root, st, current_run=run)
                for name, args in (("list_runs", {}), ("run_summary", {"run": run}), ("eval_detail", {"run": run, "index": 1}),
                                   ("sizing_detail", {"run": run, "index": 1}), ("project_summary", {"run_or_project": run}),
                                   ("driver_log", {"run": run, "lines": 8}), ("similar_episodes", {"run": run, "limit": 3}),
                                   ("read_text", {"path": os.path.join(run, "optimization.yaml"), "max_lines": 12}),
                                   ("read_text", {"path": r"C:\Windows\win.ini"}),):
                    out, err = t.call(name, args)
                    print("%-16s %6d chars%s  %s" % (name, len(out), " ERROR" if err else "      ", out[:160].replace("\n", " ")))
            return 0
        with ds.Store(a.db) as st:
            if a.target == "verdict":
                eid, verdict = int(a.rest[0]), a.rest[1]
                st.add_verdict(eid, verdict, a.note)
                print("verdict '%s' recorded on episode %d" % (verdict, eid))
            elif a.target == "outcome":
                eid = int(a.rest[0])
                if not a.next_run:
                    raise SystemExit("outcome: --next <run folder> is required")
                ep = st.get(eid, with_manifest=True)
                before = (ep.get("manifest") or {}).get("progress")
                after = dm.run_manifest(a.next_run, with_baseline=False).get("progress")
                st.add_outcome(eid, a.next_run, a.remedy, a.note, before, after)
                print("outcome recorded on episode %d: feasible %s -> %s, best J %s -> %s" % (
                    eid, (before or {}).get("feasible", {}).get("count"), (after or {}).get("feasible", {}).get("count"),
                    (before or {}).get("best", {}).get("J"), (after or {}).get("best", {}).get("J")))
            else:
                for r in st.list(a.project):
                    print("%4d  %s  %-16s verdict %-8s outcomes %d  $%s  %s" % (r["id"], r["created"], r.get("run_name") or "", r.get("verdict") or "-", r["outcomes"], r.get("cost_usd"), (r.get("question") or "")[:70]))
        return 0

    run = os.path.abspath(a.target)
    if not os.path.isdir(run):
        raise SystemExit("no such run folder: %s" % run)
    root = a.root or os.path.dirname(run)
    question = a.question or default_question(run)
    if a.no_store:
        diagnose(run, question, a.model, a.effort, root, None, a.max_turns, a.dry_run)
    else:
        with ds.Store(a.db) as st:
            diagnose(run, question, a.model, a.effort, root, st, a.max_turns, a.dry_run)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
