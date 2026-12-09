"""The agents as a child process of the application (2026-12-08): the Agent
tab launches this with pipes and talks JSON lines.

    python -u agent_server.py --mode author  [--session DIR] [--model ...] [--effort ...]
    python -u agent_server.py --mode diagnose --run <run folder> [--root DIR] [--model ...]

stdin, one JSON object per line:
    {"type": "user", "text": "..."}      a request (the description, a follow-up, a question for the diagnostician)
    {"type": "answer", "text": "..."}    the reply to a "question" event
    {"type": "stop"}                     end the process

stdout, one JSON object per line:
    {"type": "ready", "mode", "session", "model"}
    {"type": "assistant", "text"}        what the model said
    {"type": "tool", "name", "brief", "error"}
    {"type": "log", "text"}              console output of the tools (the measurement summary, progress)
    {"type": "authored", ...}            an author_wing result (ok, iteration, measurement, assumptions, notes, errors, files)
    {"type": "question", "text"}         the agent asks; reply with an "answer" line
    {"type": "submission", "project", "entity", "summary", "verified", "unverified", "assumptions", "plot"}
    {"type": "report", "run", "summary", "findings", "undetermined", "path"}   a diagnosis
    {"type": "turn", "seconds", "turns", "cost_usd", "tokens_in", "tokens_out"}
    {"type": "error", "text"}
    {"type": "bye"}

Every print the agents make while serving is captured and forwarded as a
"log" event, so the stream stays parseable. Runs with the diagnostic venv's
python (the Anthropic SDK); the key as diagnose.py finds it.
"""

import argparse
import datetime
import io
import json
import os
import queue
import sys
import threading
import traceback

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TOOLS_DIR)

REAL_STDOUT = sys.stdout


def emit(kind, **payload):
    payload["type"] = kind
    REAL_STDOUT.write(json.dumps(payload, ensure_ascii=False, default=str) + "\n")
    REAL_STDOUT.flush()


class LogCapture(io.TextIOBase):
    """sys.stdout while serving: each completed line becomes a log event."""

    def __init__(self):
        self.buf = ""

    def write(self, s):
        self.buf += s
        while "\n" in self.buf:
            line, self.buf = self.buf.split("\n", 1)
            if line.strip():
                emit("log", text=line)
        return len(s)

    def flush(self):
        if self.buf.strip():
            emit("log", text=self.buf)
        self.buf = ""


class Inbox:
    """stdin on a thread, lines parsed into a queue."""

    def __init__(self):
        self.q = queue.Queue()
        self.closed = False
        t = threading.Thread(target=self._pump, daemon=True)
        t.start()

    def _pump(self):
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                self.q.put(json.loads(line))
            except ValueError:
                self.q.put({"type": "user", "text": line})
        self.closed = True
        self.q.put({"type": "stop"})

    def get(self):
        return self.q.get()

    def answer(self):
        """Blocks for an answer; a user line meanwhile counts as the answer; stop raises."""
        while True:
            m = self.get()
            if m.get("type") == "stop":
                raise KeyboardInterrupt()
            if m.get("type") in ("answer", "user"):
                return m.get("text") or ""


def serve_author(a, inbox):
    import wing_author
    session_dir = a.session or os.path.join(wing_author.user_dir(), datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(session_dir, exist_ok=True)
    s = wing_author.Session(session_dir, a.model, a.effort, interactive=True, max_turns=a.max_turns, snapshot=a.snapshot)

    def on_event(kind, payload):
        if kind == "assistant":
            emit("assistant", text=payload["text"])
        elif kind == "tool":
            emit("tool", **payload)
        elif kind == "authored":
            emit("authored", **payload)
        elif kind == "turn":
            emit("turn", **payload)
    s.on_event = on_event

    def ask_user(question):
        emit("question", text=question)
        ans = inbox.answer().strip()
        return {"answer": ans or None, "instruction": None if ans else "no answer: proceed with your default and record it"}
    ask_user.__doc__ = wing_author.Tools.ask_user.__doc__   # the tool definition is built from the docstring
    s.tools.ask_user = ask_user

    emit("ready", mode="author", session=session_dir, model=a.model)
    first = True
    while True:
        m = inbox.get()
        t = m.get("type")
        if t == "stop":
            break
        if t != "user":
            continue
        text = (m.get("text") or "").strip()
        if not text:
            continue
        request = text
        if first:
            request = "Author this wing.\n\nDescription: %s\n\nA user is present and can answer one question." % text
            first = False
        try:
            sub, _ = s.run(request)
        except KeyboardInterrupt:
            break
        except Exception as e:  # noqa: BLE001 -- the tab shows it; the process stays up for a retry
            emit("error", text="%s: %s" % (type(e).__name__, e))
            emit("log", text=traceback.format_exc())
            continue
        if sub:
            emit("submission", project=sub["project"], entity=sub["entity"], summary=sub.get("summary"), verified=sub.get("verified") or [],
                 unverified=sub.get("unverified") or [], assumptions=sub.get("assumptions") or [], plot=sub.get("plot"), iteration=sub.get("iteration"))
            wing_author.record_session(session_dir, text, sub, a.model, s.cost)
        else:
            emit("error", text="no wing was submitted; the files so far are in %s" % session_dir)


def serve_diagnose(a, inbox):
    import diagnose
    import diag_store as ds
    run = os.path.abspath(a.run) if a.run else None
    root = a.root or (os.path.dirname(run) if run else None)
    emit("ready", mode="diagnose", session=run or "", model=a.model)
    while True:
        m = inbox.get()
        t = m.get("type")
        if t == "stop":
            break
        if t != "user":
            continue
        text = (m.get("text") or "").strip()
        if not run:
            emit("error", text="no run folder: start the diagnostician from the Optimization dialog, or give --run")
            continue
        question = text or diagnose.default_question(run)
        try:
            with ds.Store(None) as st:
                report = diagnose.diagnose(run, question, a.model, a.effort, root, st, a.max_turns, False)
        except KeyboardInterrupt:
            break
        except Exception as e:  # noqa: BLE001
            emit("error", text="%s: %s" % (type(e).__name__, e))
            emit("log", text=traceback.format_exc())
            continue
        if report is None:
            emit("error", text="no report")
            continue
        latest = None
        try:
            mds = sorted(f for f in os.listdir(run) if f.startswith("diagnosis_") and f.endswith(".md"))
            latest = os.path.join(run, mds[-1]) if mds else None
        except OSError:
            pass
        emit("assistant", text=report.get("summary") or "")
        emit("report", run=run, summary=report.get("summary"), findings=report.get("findings") or [], undetermined=report.get("undetermined") or [], path=latest)


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=("general", "author", "diagnose"), default="general")
    ap.add_argument("--run", default=None)
    ap.add_argument("--root", default=None)
    ap.add_argument("--session", default=None)
    ap.add_argument("--model", default="claude-opus-5")
    ap.add_argument("--effort", default="high")
    ap.add_argument("--max-turns", type=int, default=25)
    ap.add_argument("--max-budget", default=None, help="general mode: the session's spending cap in USD")
    ap.add_argument("--hosted", action="store_true", help="the application hosts this session (questions can be asked, live-scene tools exist)")
    ap.add_argument("--snapshot", action="store_true")
    a = ap.parse_args(argv[1:])
    # AEROTELIC_AGENT_STACKS=<seconds>: dump every thread's stack to stderr
    # that often (where a stall sits).
    if os.environ.get("AEROTELIC_AGENT_STACKS"):
        import faulthandler
        faulthandler.dump_traceback_later(float(os.environ["AEROTELIC_AGENT_STACKS"]), repeat=True, file=sys.stderr)
    # numpy and matplotlib are imported HERE, on the main thread, before the
    # stdin reader thread exists: with that thread blocked in a pipe read,
    # loading numpy's native library (OpenBLAS starts its thread pool at
    # load) deadlocked at zero CPU inside `import matplotlib` (2026-12-08,
    # seen in the first pipe test). One BLAS thread is plenty for a plot.
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    try:
        import numpy  # noqa: F401
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot  # noqa: F401
    except Exception as e:  # noqa: BLE001 -- the plot is optional; the numbers still flow
        sys.stderr.write("plotting unavailable: %s\n" % e)
    sys.stdout = LogCapture()
    try:
        if a.mode == "general":
            try:
                import claude_agent_sdk  # noqa: F401
            except ImportError:
                emit("error", text="the Claude Agent SDK is not installed for this python (%s): pip install claude-agent-sdk in the diagnostic venv" % sys.executable)
                emit("bye")
                return 1
            import asyncio
            import agent_general
            asyncio.run(agent_general.serve(a, emit, a.hosted))
            emit("bye")
            return 0
        try:
            import anthropic  # noqa: F401
        except ImportError:
            emit("error", text="the Anthropic SDK is not installed for this python (%s): run with the diagnostic venv (pip install anthropic)" % sys.executable)
            emit("bye")
            return 1
        inbox = Inbox()
        if a.mode == "author":
            serve_author(a, inbox)
        else:
            serve_diagnose(a, inbox)
    except KeyboardInterrupt:
        pass
    except Exception as e:  # noqa: BLE001
        emit("error", text="%s: %s" % (type(e).__name__, e))
        emit("log", text=traceback.format_exc())
    emit("bye")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
