"""Author a wing from an English description with Claude (2026-12-08).

    python wing_author.py "<description>" [--out <wing project .yaml>] [--into <existing project .yaml>]
                          [--model claude-opus-5] [--effort high] [--max-turns 20] [--batch] [--session DIR]
    python wing_author.py --interactive        the description and follow-ups are typed at the prompt
    python wing_author.py --dry-run "<description>"   show the briefing and tools; call no model
    python wing_author.py tools                exercise the tools on a built-in intent (no model)

WHAT IT IS. An agent: Claude with a BRIEFING (wing_author_briefing.md) and
five tools -- author_wing (the core's wing_author_cli: a design-quantity
intent -> a project file with the wing, its bodies built, and the
measurement of what was built, wing_measure.hpp), find_airfoil (the Selig
library the application caches), panel_check (the application's
AerotelicMeasure commandlet with one panel-method solve), ask_user, and
submit_wing. It translates the description into the intent, reads the
measurement back, iterates when a number is off, and submits what it built
with every claim marked verified or not verifiable. The conversation
continues: a follow-up ("make it 12 m") re-enters the loop.

Each session keeps its files in one folder (intent_N.yaml, wing_N.yaml,
measure_N.json, planform_N.png, transcript.json) and appends a line to the
per-user wing_author_sessions.jsonl. The accepted wing is copied to --out,
or its entity appended to the project given by --into.

Runs with the diagnostic venv's python (wing_author.bat), where the
Anthropic SDK lives; the API key as diagnose.py finds it.
"""

import datetime
import json
import os
import shutil
import subprocess
import sys
import time

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TOOLS_DIR)

import diagnose  # api_key, cost_usd, PRICES  # noqa: E402
import wing_measure  # noqa: E402

BRIEFING_PATH = os.path.join(TOOLS_DIR, "wing_author_briefing.md")
DEFAULT_MODEL = "claude-opus-5"
CLI_DEFAULT = os.path.abspath(os.path.join(TOOLS_DIR, "..", "..", "core", "build", "Release", "wing_author_cli.exe"))
OCCT_BIN_DEFAULT = r"C:\Users\Matt\micromamba\envs\aerotelic\Library\bin"


def log(msg):
    print(time.strftime("%H:%M:%S ") + msg, flush=True)


def user_dir():
    base = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
    d = os.path.join(base, "MS2 Aerodynamics", "WingDesigner", "wing_author")
    os.makedirs(d, exist_ok=True)
    return d


def selig_dirs():
    base = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
    for d in (os.path.join(base, "WingDesigner", "selig_db"), os.path.join(base, "Aerotelic", "selig_db")):
        if os.path.isfile(os.path.join(d, "index.txt")):
            yield d


# ---------------------------------------------------------------------------
# the tools
# ---------------------------------------------------------------------------

class Tools:
    def __init__(self, session_dir, cli=CLI_DEFAULT, interactive=False, snapshot=False, occt_bin=None):
        self.session_dir = session_dir
        self.cli = cli
        self.interactive = interactive
        self.snapshot = snapshot
        self.iteration = 0
        self.iterations = {}   # n -> {"intent", "project", "measure", "plot", "summary"}
        self.calls = []
        self.submission = None
        env = dict(os.environ)
        occt = occt_bin or os.environ.get("AEROTELIC_OCCT_BIN") or OCCT_BIN_DEFAULT
        if os.path.isdir(occt):
            env["PATH"] = occt + os.pathsep + env.get("PATH", "")
        self.env = env

    # ---- author_wing ----
    def author_wing(self, intent):
        """Author the wing described by the intent form (see the briefing), build its bodies and measure
        what was built. Returns the measurement summary, the tool's assumptions, notes and errors, and
        the iteration number to refer to later."""
        import yaml
        if not isinstance(intent, dict):
            return {"error": "intent must be an object"}
        if not os.path.isfile(self.cli):
            return {"error": "wing_author_cli is not built: %s (cmake --build core/build --config Release --target wing_author_cli)" % self.cli}
        self.iteration += 1
        n = self.iteration
        intent_path = os.path.join(self.session_dir, "intent_%d.yaml" % n)
        project_path = os.path.join(self.session_dir, "wing_%d.yaml" % n)
        measure_path = os.path.join(self.session_dir, "measure_%d.json" % n)
        with open(intent_path, "w", encoding="utf-8") as f:
            yaml.safe_dump(intent, f, sort_keys=False, allow_unicode=True)
        cmd = [self.cli, "author", intent_path, "--project", project_path, "--measure", measure_path]
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=300, env=self.env)
        except subprocess.TimeoutExpired:
            return {"error": "the authoring tool timed out", "iteration": n}
        except OSError as e:
            return {"error": "could not run the authoring tool: %s" % e, "iteration": n}
        m = None
        if os.path.isfile(measure_path):
            with open(measure_path, "r", encoding="utf-8-sig") as f:
                try:
                    m = json.load(f)
                except ValueError:
                    m = None
        auth = (m or {}).get("authoring") or {}
        if proc.returncode != 0 or not auth.get("ok", False) or m is None or "span" not in m:
            errors = auth.get("errors") or [ln for ln in (proc.stderr or "").splitlines() if ln.strip()] or ["exit %d" % proc.returncode]
            return {"iteration": n, "ok": False, "errors": errors, "assumptions": auth.get("assumptions") or [], "notes": auth.get("notes") or [],
                    "advice": "change the intent and author again"}
        m["name"] = intent.get("name", m.get("name"))
        summary = wing_measure.summary(m)
        plot_path = None
        try:
            plot_path = wing_measure.plot(m, os.path.join(self.session_dir, "planform_%d.png" % n))
        except Exception as e:  # noqa: BLE001 -- the plot is for the designer, the numbers stand
            log("  (no plot: %s)" % e)
        self.iterations[n] = {"intent": intent_path, "project": project_path, "measure": measure_path, "plot": plot_path, "summary": summary,
                              "entity": intent.get("name", "Wing")}
        return {"iteration": n, "ok": True, "measurement": summary, "assumptions": auth.get("assumptions") or [], "notes": auth.get("notes") or [],
                "files": {"project": project_path, "measurement": measure_path, "plot": plot_path},
                "key_numbers": {k: m.get(k) for k in ("span", "area", "aspect_ratio", "root_chord", "tip_chord", "taper_ratio", "mac", "le_sweep_deg",
                                                      "qc_sweep_deg", "te_sweep_deg", "kink_fraction", "kink_chord", "washout_deg", "dihedral_deg",
                                                      "max_thickness_ratio", "min_thickness_ratio", "elliptic_rms_deviation")}}

    # ---- find_airfoil ----
    def find_airfoil(self, query, limit=15):
        """Search the Selig airfoil library the application caches (UIUC coordinates; 1600+ sections) by
        name fragment, e.g. 'sc2', 'naca 64', 'rae 2822', 'clark'. Returns stems, display names and the
        .dat path to give a section as {dat: path}."""
        q = (query or "").strip().lower().replace(" ", "")
        out = []
        seen = set()
        for d in selig_dirs():
            with open(os.path.join(d, "index.txt"), "r", encoding="utf-8", errors="replace") as f:
                for line in f:
                    parts = line.rstrip("\n").split("\t")
                    stem = parts[0].strip()
                    disp = parts[1].strip() if len(parts) > 1 else stem
                    if not stem or stem in seen:
                        continue
                    hay = (stem + " " + disp).lower().replace(" ", "")
                    if q in hay:
                        path = os.path.join(d, "coord_seligFmt", stem + ".dat")
                        if os.path.isfile(path):
                            seen.add(stem)
                            out.append({"stem": stem, "name": disp, "dat": path})
                    if len(out) >= limit:
                        break
            if out:
                break
        if not list(selig_dirs()):
            return {"error": "the Selig library is not downloaded (Airfoil browser > Download in the application)"}
        return {"query": query, "matches": out, "count": len(out)}

    # ---- panel_check ----
    def panel_check(self, iteration, alpha=4.0):
        """Run the application's panel method on the built wing of that iteration, alone, at alpha and alpha + 2
        degrees (incompressible potential flow, symmetry plane): C_L, lift slope, zero-lift angle, Trefftz span
        efficiency. One to two minutes. Use once, at the end, for a low-speed claim."""
        it = self.iterations.get(int(iteration))
        if not it:
            return {"error": "no iteration %s" % iteration}
        out_dir = os.path.join(self.session_dir, "panel_%d" % int(iteration))
        try:
            m = wing_measure.measure(it["project"], it["entity"], out_dir=out_dir, panel=True, alpha=float(alpha), snapshot=self.snapshot, timeout=900)
        except RuntimeError as e:
            return {"error": str(e)}
        p = m.get("panel") or {}
        if "error" in p:
            return {"error": "the panel solve failed: %s" % p["error"]}
        a = p.get("at_alpha", {})
        t = p.get("trefftz", {})
        return {"iteration": int(iteration), "alpha_deg": a.get("alpha_deg"), "CL": a.get("CL"), "CL_wake": a.get("CL_wake"),
                "Cm_about_origin": a.get("Cm_origin"), "CL_alpha_per_rad": p.get("CL_alpha_per_rad"), "CL_alpha_wake_per_rad": p.get("CL_alpha_wake_per_rad"),
                "alpha_zero_lift_deg": p.get("alpha_zero_lift_deg"), "trefftz_CL": t.get("CL"), "trefftz_CDi": t.get("CDi"), "span_efficiency_e": t.get("e"),
                "reference_area": p.get("reference_area"), "seconds": p.get("seconds"), "notes": a.get("notes", [])[:5],
                "caveat": "potential flow: no viscosity, no stall, no compressibility"}

    # ---- ask_user ----
    def ask_user(self, question):
        """Ask the designer one concrete question with a default, when a choice materially changes the wing.
        With no user present the answer tells you to proceed with the default and record it."""
        if not self.interactive:
            return {"answer": None, "instruction": "no user is present: proceed with the default you proposed and record it as an assumption"}
        print("\n? " + question)
        try:
            ans = input("> ").strip()
        except EOFError:
            ans = ""
        return {"answer": ans or None, "instruction": None if ans else "no answer: proceed with your default and record it"}

    # ---- submit_wing ----
    def submit_wing(self, iteration, summary, verified, unverified, assumptions):
        """Submit the wing: the iteration to keep, a short summary, the verified claims with their measured
        numbers, the claims that could not be verified and why, and every assumption. Call once."""
        it = self.iterations.get(int(iteration))
        if not it:
            return {"error": "no iteration %s" % iteration}
        self.submission = {"iteration": int(iteration), "summary": summary, "verified": verified, "unverified": unverified, "assumptions": assumptions,
                           "project": it["project"], "measurement": it["measure"], "plot": it["plot"], "entity": it["entity"]}
        return {"accepted": True, "project": it["project"]}

    # ---- plumbing ----
    def definitions(self):
        S = {"type": "string"}
        N = {"type": "number"}
        I = {"type": "integer"}
        A = {"type": "array", "items": {"type": "string"}}

        def tool(name, params, required, extra=None):
            fn = getattr(self, name)
            schema = {"type": "object", "properties": params, "required": required, "additionalProperties": False}
            if extra:
                schema.update(extra)
            return {"name": name, "description": " ".join(fn.__doc__.split()), "input_schema": schema}
        return [
            tool("author_wing", {"intent": {"type": "object", "description": "the intent form (see the briefing)", "additionalProperties": True}}, ["intent"]),
            tool("find_airfoil", {"query": {**S, "description": "a name fragment"}, "limit": I}, ["query"]),
            tool("panel_check", {"iteration": I, "alpha": {**N, "description": "angle of attack, degrees (default 4)"}}, ["iteration"]),
            tool("ask_user", {"question": S}, ["question"]),
            tool("submit_wing", {"iteration": I, "summary": S, "verified": A, "unverified": A, "assumptions": A}, ["iteration", "summary", "verified", "unverified", "assumptions"]),
        ]

    def call(self, name, args):
        fn = getattr(self, name, None)
        if fn is None or name.startswith("_") or name in ("call", "definitions"):
            return json.dumps({"error": "unknown tool %s" % name}), True
        try:
            result = fn(**(args or {}))
            text = json.dumps(result, default=str, ensure_ascii=False)
            is_error = isinstance(result, dict) and "error" in result
        except (ValueError, TypeError, OSError, KeyError) as e:
            text, is_error = json.dumps({"error": "%s: %s" % (type(e).__name__, e)}), True
        self.calls.append({"tool": name, "args": args, "chars": len(text), "error": is_error})
        return text, is_error


# ---------------------------------------------------------------------------
# the agent
# ---------------------------------------------------------------------------

def briefing():
    with open(BRIEFING_PATH, "r", encoding="utf-8") as fh:
        text = fh.read()
    version = text.splitlines()[0].split(":", 1)[1].strip() if text.startswith("briefing_version:") else "?"
    return text, version


class Session:
    def __init__(self, session_dir, model, effort, interactive, max_turns, snapshot=False):
        self.session_dir = session_dir
        self.model = model
        self.effort = effort
        self.max_turns = max_turns
        self.tools = Tools(session_dir, interactive=interactive, snapshot=snapshot)
        self.text, self.version = briefing()
        self.messages = []
        self.usage = {"input_tokens": 0, "output_tokens": 0, "cache_creation_input_tokens": 0, "cache_read_input_tokens": 0}
        self.cost = 0.0
        self.client = None
        # An embedding host (agent_server.py, the application's Agent tab) sets
        # this to receive events instead of console prints: on_event(kind, payload)
        # with kinds "assistant" (text), "tool" (name, brief, error), "authored"
        # (the author_wing result dict), "turn" (usage/cost).
        self.on_event = None

    def emit(self, kind, payload):
        if self.on_event is not None:
            self.on_event(kind, payload)
            return True
        return False

    def run(self, user_text):
        """One request from the user (the description, or a follow-up) to one submission."""
        if self.client is None:
            import anthropic
            self.client = anthropic.Anthropic(api_key=diagnose.api_key())
        self.tools.submission = None
        self.messages.append({"role": "user", "content": user_text})
        system = [{"type": "text", "text": self.text, "cache_control": {"type": "ephemeral"}}]
        kwargs = {"model": self.model, "max_tokens": 16000, "system": system, "tools": self.tools.definitions(), "messages": self.messages}
        if self.effort:
            kwargs["output_config"] = {"effort": self.effort}
        t0 = time.time()
        turns = 0
        final_text = ""
        while turns < self.max_turns:
            turns += 1
            response = self.client.messages.create(**kwargs)
            u = response.usage
            for k in self.usage:
                self.usage[k] += getattr(u, k, 0) or 0
            c = diagnose.cost_usd(self.model, u)
            if c is not None:
                self.cost += c
            if response.stop_reason == "refusal":
                log("the model declined (%s)" % getattr(getattr(response, "stop_details", None), "category", "?"))
                break
            self.messages.append({"role": "assistant", "content": response.content})
            tool_uses = [b for b in response.content if b.type == "tool_use"]
            texts = [b.text for b in response.content if b.type == "text"]
            if texts:
                final_text = "\n".join(texts)
                if not self.emit("assistant", {"text": final_text}):
                    print("\n" + final_text, flush=True)
            if not tool_uses:
                break
            results = []
            for tu in tool_uses:
                out, is_err = self.tools.call(tu.name, tu.input)
                brief = ", ".join("%s=%s" % (k, (str(v)[:60] + "...") if len(str(v)) > 60 else str(v)) for k, v in (tu.input or {}).items() if k != "intent")
                if not self.emit("tool", {"name": tu.name, "brief": brief, "chars": len(out), "error": is_err}):
                    log("  %s(%s) -> %d chars%s" % (tu.name, brief, len(out), " ERROR" if is_err else ""))
                if tu.name == "author_wing" and not is_err:
                    try:
                        r = json.loads(out)
                    except ValueError:
                        r = None
                    if r is not None and not self.emit("authored", r):
                        if r.get("ok"):
                            print(r["measurement"], flush=True)
                            for s in r.get("assumptions") or []:
                                print("  assumed: " + s, flush=True)
                            for s in r.get("notes") or []:
                                print("  note: " + s, flush=True)
                        else:
                            for s in r.get("errors") or []:
                                print("  error: " + s, flush=True)
                results.append({"type": "tool_result", "tool_use_id": tu.id, "content": out, "is_error": is_err})
            self.messages.append({"role": "user", "content": results})
            if self.tools.submission is not None:
                # let the model close with a sentence, then stop
                break
        seconds = time.time() - t0
        turn = {"seconds": seconds, "turns": turns, "cost_usd": self.cost,
                "tokens_in": self.usage["input_tokens"] + self.usage["cache_read_input_tokens"] + self.usage["cache_creation_input_tokens"],
                "tokens_out": self.usage["output_tokens"]}
        if not self.emit("turn", turn):
            log("%.0f s, %d turn(s), tokens in %d (cache read %d) out %d, cost so far $%.3f" % (
                seconds, turns, turn["tokens_in"], self.usage["cache_read_input_tokens"], self.usage["output_tokens"], self.cost))
        self.save_transcript()
        return self.tools.submission, final_text

    def save_transcript(self):
        def plain(content):
            if isinstance(content, str):
                return content
            out = []
            for b in content:
                if isinstance(b, dict):
                    out.append(b)
                else:
                    d = {"type": b.type}
                    if b.type == "text":
                        d["text"] = b.text
                    elif b.type == "tool_use":
                        d["name"] = b.name
                        d["input"] = b.input
                    out.append(d)
            return out
        with open(os.path.join(self.session_dir, "transcript.json"), "w", encoding="utf-8") as f:
            json.dump({"model": self.model, "briefing": self.version, "usage": self.usage, "cost_usd": self.cost,
                       "messages": [{"role": m["role"], "content": plain(m["content"])} for m in self.messages],
                       "calls": self.tools.calls, "submission": self.tools.submission}, f, indent=1, default=str)


def render_submission(sub):
    lines = ["", "=== Wing submitted (iteration %d) ===" % sub["iteration"], sub.get("summary") or ""]
    if sub.get("verified"):
        lines += ["", "Verified:"] + ["  - " + s for s in sub["verified"]]
    if sub.get("unverified"):
        lines += ["", "Not verifiable here:"] + ["  - " + s for s in sub["unverified"]]
    if sub.get("assumptions"):
        lines += ["", "Assumed:"] + ["  - " + s for s in sub["assumptions"]]
    lines += ["", "project: %s" % sub["project"], "measurement: %s" % sub["measurement"]]
    if sub.get("plot"):
        lines.append("plot: %s" % sub["plot"])
    return "\n".join(lines)


def deliver(sub, out_path=None, into_path=None):
    """Copy the submitted wing project to out_path and/or append its entity to an existing project."""
    done = []
    if out_path:
        shutil.copyfile(sub["project"], out_path)
        done.append("written to %s" % out_path)
    if into_path:
        import yaml
        with open(sub["project"], "r", encoding="utf-8-sig") as f:
            wing = yaml.safe_load(f)
        with open(into_path, "r", encoding="utf-8-sig") as f:
            proj = yaml.safe_load(f) or {}
        ents = proj.setdefault("entities", [])
        new = wing["entities"][0]
        names = {e.get("name") for e in ents}
        base = new["name"]
        k = 2
        while new["name"] in names:
            new["name"] = "%s %d" % (base, k)
            k += 1
        if "model" in new and isinstance(new["model"], dict):
            new["model"]["name"] = new["name"]
        ents.append(new)
        backup = into_path + ".bak"
        shutil.copyfile(into_path, backup)
        with open(into_path, "w", encoding="utf-8") as f:
            yaml.safe_dump(proj, f, sort_keys=False, allow_unicode=True)
        done.append("entity '%s' appended to %s (backup %s)" % (new["name"], into_path, backup))
    return done


def record_session(session_dir, description, sub, model, cost):
    path = os.path.join(user_dir(), "wing_author_sessions.jsonl")
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps({"when": datetime.datetime.now().isoformat(timespec="seconds"), "session": session_dir, "description": description,
                            "model": model, "cost_usd": round(cost, 4), "submitted": bool(sub),
                            "project": (sub or {}).get("project"), "summary": (sub or {}).get("summary")}, ensure_ascii=False) + "\n")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

SAMPLE_INTENT = {"name": "Sample", "kind": "double_trap", "span": 10, "aspect_ratio": 10, "kink_fraction": 0.25, "le_sweep_deg": 20,
                 "te_sweep_inboard_deg": 0, "tip_chord": 0.487, "sections": [{"thickness": 0.10, "design_cl": 0.4}]}


def main(argv):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("description", nargs="?", default=None, help="the wing in English; or 'tools' to exercise the tools without a model")
    ap.add_argument("--out", default=None, help="where to write the accepted wing's project file")
    ap.add_argument("--into", default=None, help="an existing project to append the wing entity to")
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--effort", default="high", choices=("low", "medium", "high", "xhigh", "max"))
    ap.add_argument("--max-turns", type=int, default=20)
    ap.add_argument("--interactive", "-i", action="store_true", help="type the description and follow-ups at the prompt; the agent may ask questions")
    ap.add_argument("--batch", action="store_true", help="no questions, no follow-ups (default when the description is given on the command line)")
    ap.add_argument("--session", default=None, help="the session folder (default: a timestamped one under the per-user wing_author folder)")
    ap.add_argument("--snapshot", action="store_true", help="run the panel check with the snapshot copy's binaries")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args(argv[1:])

    session_dir = a.session or os.path.join(user_dir(), datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(session_dir, exist_ok=True)

    if a.description == "tools":
        t = Tools(session_dir, interactive=False, snapshot=a.snapshot)
        for name, args in (("find_airfoil", {"query": "sc2"}), ("author_wing", {"intent": SAMPLE_INTENT}), ("ask_user", {"question": "size?"}),
                           ("submit_wing", {"iteration": 1, "summary": "s", "verified": [], "unverified": [], "assumptions": []})):
            out, err = t.call(name, args)
            print("%-14s %6d chars%s  %s" % (name, len(out), " ERROR" if err else "      ", out[:300].replace("\n", " ")))
        print("session folder: " + session_dir)
        return 0

    interactive = a.interactive and not a.batch
    description = a.description
    if description is None:
        if not interactive:
            ap.error("give a description, or --interactive")
        print("Describe the wing (one paragraph; end with an empty line):")
        lines = []
        while True:
            try:
                ln = input()
            except EOFError:
                break
            if not ln.strip():
                break
            lines.append(ln)
        description = " ".join(lines).strip()
        if not description:
            return 1

    if a.dry_run:
        text, version = briefing()
        print("--- briefing %s (%d chars) ---" % (version, len(text)))
        print("--- description ---\n" + description)
        print("--- tools ---")
        for d in Tools(session_dir).definitions():
            print("  %-14s %s" % (d["name"], d["description"][:110]))
        print("session folder: " + session_dir)
        return 0

    s = Session(session_dir, a.model, a.effort, interactive, a.max_turns, snapshot=a.snapshot)
    log("session %s" % session_dir)
    request = "Author this wing.\n\nDescription: %s\n\n%s" % (
        description, "A user is present and can answer one question." if interactive else "No user is present: assume and record.")
    sub, _ = s.run(request)
    while True:
        if sub:
            print(render_submission(sub), flush=True)
            for line in deliver(sub, a.out, a.into):
                print(line, flush=True)
        else:
            print("\n(no wing was submitted; the files so far are in %s)" % session_dir, flush=True)
        record_session(session_dir, description, sub, a.model, s.cost)
        if not interactive:
            break
        print("\nChange anything? (describe it; empty to finish)")
        try:
            follow = input("> ").strip()
        except EOFError:
            follow = ""
        if not follow or follow.lower() in ("quit", "done", "exit", "no"):
            break
        sub, _ = s.run(follow)
    return 0 if sub else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
