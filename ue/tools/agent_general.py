"""The general-purpose Aerotelic assistant (2026-12-09): the Claude Agent SDK
(the Claude Code harness as a library: file tools, shell, sessions) over the
repository, with the briefing (agent_briefing.md), the domain tools as an
in-process MCP server, and -- when the application hosts it -- live-scene
tools answered by the Agent window over the pipe.

Driven by agent_server.py (--mode general), same JSON-line protocol:
    in : {"type": "user", "text"} | {"type": "answer", "text"} | {"type": "app_response", "id", "result"|"error"} | {"type": "stop"}
    out: ready, assistant, tool, log, question (a permission or a question; reply with answer),
         app_request {"id", "name", "args"} (the window answers), turn, error, bye

Permissions: reads, searches and the domain read tools run freely; a shell
command runs freely when it is one of the project's own tools, else it asks;
file edits, scene edits and saves always ask. With no user present (batch)
anything that would ask is refused.
"""

import asyncio
import datetime
import json
import os
import re
import sys
import threading
import traceback

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
UE_DIR = os.path.abspath(os.path.join(TOOLS_DIR, ".."))
REPO_DIR = os.path.abspath(os.path.join(UE_DIR, ".."))
PROJECTS_DIR = os.path.join(UE_DIR, "Projects")
BRIEFING_PATH = os.path.join(TOOLS_DIR, "agent_briefing.md")
sys.path.insert(0, TOOLS_DIR)

import diagnose  # noqa: E402

# ---------------------------------------------------------------------------
# the bridge to the host (stdin/stdout JSON lines)
# ---------------------------------------------------------------------------

class Bridge:
    """stdout events and stdin messages, asyncio-aware. `emit` is the
    server's writer; stdin is read on a thread and routed: app_response to
    the waiting future, everything else to the queue."""

    def __init__(self, emit, hosted):
        self.emit = emit
        self.hosted = hosted
        self.loop = None
        self.queue = None            # asyncio.Queue of inbound messages
        self.pending = {}            # app request id -> Future
        self.next_id = 0
        self.stopped = False

    def start(self, loop):
        self.loop = loop
        self.queue = asyncio.Queue()
        threading.Thread(target=self._pump, daemon=True).start()

    def _pump(self):
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                m = json.loads(line)
            except ValueError:
                m = {"type": "user", "text": line}
            self.loop.call_soon_threadsafe(self._route, m)
        self.loop.call_soon_threadsafe(self._route, {"type": "stop"})

    def _route(self, m):
        t = m.get("type")
        if t == "app_response":
            fut = self.pending.pop(m.get("id"), None)
            if fut is not None and not fut.done():
                fut.set_result(m)
            return
        if t == "stop":
            self.stopped = True
        self.queue.put_nowait(m)

    async def next_message(self):
        return await self.queue.get()

    async def ask(self, text):
        """A question to the user; the next user/answer line is the reply. Stop raises."""
        if not self.hosted:
            return None
        self.emit("question", text=text)
        while True:
            m = await self.queue.get()
            if m.get("type") == "stop":
                raise KeyboardInterrupt()
            if m.get("type") in ("answer", "user"):
                return (m.get("text") or "").strip()

    async def app_call(self, name, args, timeout=600.0):
        """A live-scene request to the window; returns its result or raises RuntimeError."""
        if not self.hosted:
            raise RuntimeError("no application is hosting this session: the live-scene tools are unavailable; read the project file instead")
        self.next_id += 1
        rid = "r%d" % self.next_id
        fut = self.loop.create_future()
        self.pending[rid] = fut
        self.emit("app_request", id=rid, name=name, args=args or {})
        try:
            m = await asyncio.wait_for(fut, timeout)
        except asyncio.TimeoutError:
            self.pending.pop(rid, None)
            raise RuntimeError("the application did not answer %s within %.0f s" % (name, timeout))
        if m.get("error"):
            raise RuntimeError(str(m["error"]))
        return m.get("result")


# ---------------------------------------------------------------------------
# the domain tools (an in-process MCP server)
# ---------------------------------------------------------------------------

def text_result(text):
    return {"content": [{"type": "text", "text": text if isinstance(text, str) else json.dumps(text, indent=1, default=str)}]}


def error_result(msg):
    return {"content": [{"type": "text", "text": "error: " + msg}], "is_error": True}


def schema(props, required=()):
    """A JSON schema for a tool: props = {name: (json type, description)}."""
    return {"type": "object",
            "properties": {k: ({"type": t, "description": d} if t != "object" else {"type": "object", "description": d, "additionalProperties": True}) for k, (t, d) in props.items()},
            "required": list(required), "additionalProperties": False}


def build_tools(bridge, session_dir):
    from claude_agent_sdk import tool
    import diag_tools as dt
    import diag_store as ds
    import diag_manifest as dm
    import wing_author
    import wing_measure

    tools = []
    author_tools = wing_author.Tools(session_dir, interactive=False)

    # ---- file-based ----
    @tool("list_runs", "Every optimisation run folder under a directory (default ue/Projects), newest first: name, evaluations, feasible count, best J, finished?", schema({"directory": ("string", "a directory (default ue/Projects)")}))
    async def list_runs(args):
        d = args.get("directory") or PROJECTS_DIR
        try:
            return text_result(dt.Tools(d).list_runs())
        except (ValueError, OSError) as e:
            return error_result(str(e))
    tools.append(list_runs)

    @tool("run_summary", "A run folder's MANIFEST: configuration, progress, best design, constraint status, sizing outcomes in words, and observations (the diagnostician's first look). Give the run folder path.", schema({"run": ("string", "the run folder")}, ["run"]))
    async def run_summary(args):
        run = os.path.abspath(args["run"])
        try:
            return text_result(dm.run_manifest(run))
        except Exception as e:  # noqa: BLE001
            return error_result("%s: %s" % (type(e).__name__, e))
    tools.append(run_summary)

    @tool("diagnose_run", "Run the full optimisation diagnostician (its own agent, read-only tools over the run folders, the episode library) on a run folder with a question; about a minute and a dollar. Returns the report.", schema({"run": ("string", "the run folder"), "question": ("string", "the question (default: what limits the run)")}, ["run"]))
    async def diagnose_run(args):
        run = os.path.abspath(args["run"])
        question = args.get("question") or diagnose.default_question(run)
        root = os.path.dirname(run)
        def go():
            with ds.Store(None) as st:
                return diagnose.diagnose(run, question, "claude-opus-5", "high", root, st, 25, False)
        try:
            report = await asyncio.get_running_loop().run_in_executor(None, go)
        except Exception as e:  # noqa: BLE001
            return error_result("%s: %s" % (type(e).__name__, e))
        return text_result(report or {"error": "no report"})
    tools.append(diagnose_run)

    @tool("author_wing", "Author a wing from an intent form of design quantities (see ue/tools/wing_author_briefing.md: kind trapezoid|double_trap|elliptic, span/area/aspect_ratio/root_chord, sweeps, kink, twist, dihedral, sections, controls). Builds it, measures it, writes a one-entity project file; returns the measurement, assumptions and notes.", schema({"intent": ("object", "the intent form")}, ["intent"]))
    async def author_wing(args):
        r = author_tools.author_wing(args.get("intent") or {})
        return text_result(r) if r.get("ok") or "iteration" in r else error_result(json.dumps(r))
    tools.append(author_wing)

    @tool("measure_wing_file", "Measure a wing entity of a project file without the application (span, area, AR, chords, MAC, panel sweeps, kink, twist, dihedral, sections, flaps, bodies). Fast.", schema({"project": ("string", "the project .yaml"), "entity": ("string", "the wing's name")}, ["project", "entity"]))
    async def measure_wing_file(args):
        import subprocess
        out = os.path.join(session_dir, "measure_file.json")
        cmd = [author_tools.cli, "measure", os.path.abspath(args["project"]), args["entity"], "--measure", out]
        try:
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=300, env=author_tools.env)
        except (OSError, subprocess.TimeoutExpired) as e:
            return error_result(str(e))
        if p.returncode != 0 or not os.path.isfile(out):
            return error_result((p.stderr or p.stdout or "exit %d" % p.returncode).strip())
        with open(out, "r", encoding="utf-8-sig") as f:
            m = json.load(f)
        return text_result(wing_measure.summary(m))
    tools.append(measure_wing_file)

    @tool("panel_check", "One panel-method solve of a wing entity of a project file through the application (headless): C_L at alpha and alpha+2, lift slope, zero-lift angle, Trefftz span efficiency. One to two minutes.", schema({"project": ("string", "the project .yaml"), "entity": ("string", "the wing's name"), "alpha": ("number", "angle of attack, degrees (default 4)")}, ["project", "entity"]))
    async def panel_check(args):
        def go():
            return wing_measure.measure(os.path.abspath(args["project"]), args["entity"], out_dir=os.path.join(session_dir, "panel"), panel=True, alpha=float(args.get("alpha") or 4.0))
        try:
            m = await asyncio.get_running_loop().run_in_executor(None, go)
        except RuntimeError as e:
            return error_result(str(e))
        return text_result(wing_measure.summary(m))
    tools.append(panel_check)

    @tool("airfoil_library", "Search and rank the Selig airfoil library the application caches (1,600+ UIUC sections, each measured: max thickness ratio and its chord station, max camber, trailing-edge gap -- 'sharp' means the file closes, which the loft needs). Filter by a name fragment, a thickness range (fractions, e.g. 0.15 to 0.25), sharp only; sort by thickness (default), camber or name. Returns the matching count and the top rows with the .dat path stems.",
          schema({"query": ("string", "a name fragment, e.g. 'naca 64', 'goe', 'sc2'"), "min_tc": ("number", "minimum t/c as a fraction"), "max_tc": ("number", "maximum t/c as a fraction"),
                  "sharp_only": ("boolean", "only sections whose trailing edge closes exactly"), "sort": ("string", "thickness | camber | name"), "limit": ("integer", "rows to return (default 20)")}))
    async def airfoil_library(args):
        import airfoil_library as al
        def go():
            secs = al.scan()
            if not secs:
                return None
            total, rows = al.select(secs, args.get("query"), args.get("min_tc"), args.get("max_tc"), bool(args.get("sharp_only")), args.get("sort") or "thickness", args.get("limit") or 20)
            return "%d of %d sections match; showing %d\n%s" % (total, len(secs), len(rows), al.format_rows(rows))
        try:
            text = await asyncio.get_running_loop().run_in_executor(None, go)
        except Exception as e:  # noqa: BLE001
            return error_result("%s: %s" % (type(e).__name__, e))
        if text is None:
            return error_result("the Selig library is not downloaded (Airfoil browser > Download in the application)")
        return text_result(text)
    tools.append(airfoil_library)

    # ---- live scene (answered by the window) ----
    def app_tool(name, description, props=None, required=(), write=False):
        @tool(name, description + ("" if not write else " CHANGES THE SCENE: confirm with the designer first."), schema(props or {}, required))
        async def handler(args):
            try:
                r = await bridge.app_call(name, args)
            except RuntimeError as e:
                return error_result(str(e))
            return text_result(r)
        tools.append(handler)
        return handler

    name_arg = {"name": ("string", "the entity's scene name")}
    app_tool("scene_summary", "The live scene: units, scale, project path, every entity (type, hidden, mirror, placement, anchor, bodies with material and skin thickness, build error), boolean results, the selection, the mass items, the load cases, the optimisation's state.")
    app_tool("scene_yaml", "The open document exactly as it would be saved (project YAML text).")
    app_tool("entity_detail", "One entity's project-file entry (its full model spec) as YAML.", name_arg, ["name"])
    app_tool("measure_entity", "Measure a wing entity as it stands in the scene (the same figures as measure_wing_file, on the live model and its built bodies).", name_arg, ["name"])
    app_tool("mass_report", "The mass report of every visible body in the scene with the project's mass items: masses, centre of mass, inertia.")
    app_tool("load_cases", "The project's load cases (V-n diagram, aero cases, structural cases) as YAML.")
    app_tool("aero_results", "The aero load cases trimmed in this session: name, dynamic pressure, alpha, control deflection, C_L, C_m, stored pressure samples.")
    app_tool("optimization_status", "Whether an optimisation is running from this application and its output folder.")
    app_tool("select_entity", "Select an entity in the scene (the Design panel shows it).", name_arg, ["name"])
    app_tool("add_entity_from_project", "Add the first entity of a project file (e.g. an authored wing) to the open scene.", {"project": ("string", "the project .yaml whose first entity is added")}, ["project"], write=True)
    app_tool("save_project", "Save the open document to a path (empty = its current path).", {"path": ("string", "where to save (empty = the current path)")}, [], write=True)
    return tools


WRITE_TOOLS = {"add_entity_from_project", "save_project"}
FREE_BUILTINS = {"Read", "Glob", "Grep", "LS", "TodoWrite", "TodoRead", "WebFetch", "WebSearch", "Task", "NotebookRead"}
ASK_BUILTINS = {"Edit", "Write", "MultiEdit", "NotebookEdit"}
# shell commands that run without asking: the project's own tools, read-only git, listings
_P = r"^\s*(&\s*)?\"?"   # an optional PowerShell call operator and quote before the executable
FREE_COMMAND_PATTERNS = [
    _P + r"C:\\Users\\Matt\\micromamba\\envs\\WingDesigner\\python\.exe\"?\s",
    _P + r"C:\\Users\\Matt\\devel_1\\aerotelic_opt\\diag_venv\\Scripts\\python\.exe\"?\s",
    _P + r"python(\.exe)?\"?\s",
    _P + r"C:\\Program Files\\Epic Games\\UE_5\.8\\Engine\\Binaries\\Win64\\UnrealEditor-Cmd\.exe\"?\s",
    r"wing_author_cli\.exe",
    r"_check\.exe",
    r"git(\.exe)?\"?\s+(-C\s+\S+\s+)?(log|status|diff|show|blame|grep)\b",
    r"^\s*(dir|ls|type|cat|head|tail|findstr|grep|wc|find|Get-Content|Get-ChildItem|Select-String)\b",
]
SHELL_TOOLS = {"Bash", "PowerShell"}   # the harness names its shell tool by the platform


def brief_of(name, inp):
    if not isinstance(inp, dict):
        return ""
    if name in SHELL_TOOLS:
        return (inp.get("command") or "")[:160]
    keys = [k for k in ("file_path", "path", "pattern", "query", "run", "project", "entity", "name", "command", "prompt", "description") if k in inp]
    return ", ".join("%s=%s" % (k, str(inp[k])[:80]) for k in keys)


def short_name(tool_name):
    return tool_name.split("__")[-1] if tool_name.startswith("mcp__") else tool_name


# ---------------------------------------------------------------------------
# the session
# ---------------------------------------------------------------------------

def readme_index():
    """The README's section headings with line numbers, appended to the briefing."""
    path = os.path.join(UE_DIR, "README.md")
    lines = []
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            for i, ln in enumerate(f, 1):
                if ln.startswith("## "):
                    lines.append("- line %d: %s" % (i, ln[3:].strip()))
    except OSError:
        return ""
    return "\n\n## ue/README.md section index (line numbers)\n\n" + "\n".join(lines) + "\n"


def briefing_text():
    with open(BRIEFING_PATH, "r", encoding="utf-8") as f:
        text = f.read()
    return text + readme_index()


async def serve(a, emit, hosted):
    from claude_agent_sdk import (ClaudeSDKClient, ClaudeAgentOptions, create_sdk_mcp_server, AssistantMessage, UserMessage, ResultMessage,
                                  SystemMessage, TextBlock, ToolUseBlock, ToolResultBlock, PermissionResultAllow, PermissionResultDeny)
    key = diagnose.api_key()
    if key:
        os.environ.setdefault("ANTHROPIC_API_KEY", key)
    session_dir = a.session or os.path.join(os.environ.get("LOCALAPPDATA") or os.path.expanduser("~"), "MS2 Aerodynamics", "WingDesigner", "agent",
                                            datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(session_dir, exist_ok=True)
    bridge = Bridge(emit, hosted)
    bridge.start(asyncio.get_running_loop())
    tools = build_tools(bridge, session_dir)
    server = create_sdk_mcp_server(name="aerotelic", version="1.0.0", tools=tools)
    tool_names = ["mcp__aerotelic__" + t.name for t in tools]
    hosted_only = {"scene_summary", "scene_yaml", "entity_detail", "measure_entity", "mass_report", "load_cases", "aero_results",
                   "optimization_status", "select_entity", "add_entity_from_project", "save_project"}
    if not hosted:
        tool_names = [n for n in tool_names if short_name(n) not in hosted_only]

    async def can_use_tool(tool_name, input_data, context):
        name = short_name(tool_name)
        if tool_name in FREE_BUILTINS or (tool_name.startswith("mcp__aerotelic__") and name not in WRITE_TOOLS):
            return PermissionResultAllow()
        if tool_name in SHELL_TOOLS:
            cmd = (input_data or {}).get("command") or ""
            if any(re.search(p, cmd, re.IGNORECASE) for p in FREE_COMMAND_PATTERNS) and not re.search(r"\b(rm|del|rmdir|Remove-Item|git\s+(reset|checkout|push|commit|clean)|format)\b", cmd, re.IGNORECASE):
                return PermissionResultAllow()
            what = "run this command?\n  " + cmd[:400]
        elif tool_name in ASK_BUILTINS:
            what = "%s %s?" % (tool_name.lower(), (input_data or {}).get("file_path") or (input_data or {}).get("path") or "")
        elif name in WRITE_TOOLS:
            what = "%s with %s?" % (name, json.dumps(input_data or {})[:200])
        else:
            what = "use %s with %s?" % (tool_name, json.dumps(input_data or {})[:200])
        if not hosted:
            return PermissionResultDeny(message="no user is present to approve: " + what)
        ans = await bridge.ask("May I " + what + "  (yes / no)")
        if ans is not None and ans.lower() in ("y", "yes", "ok", "okay", "sure", "go", "do it"):
            return PermissionResultAllow()
        return PermissionResultDeny(message="the designer declined: " + (ans or "no answer"))

    # allowed_tools are PRE-APPROVED and never reach can_use_tool (the SDK
    # warns "shadowed"): list only what runs freely; Bash, Edit, Write and
    # the scene-writing tools stay unlisted so every use goes through the
    # callback, which allows the project's own commands and asks for the rest.
    free_tools = [n for n in tool_names if short_name(n) not in WRITE_TOOLS]
    options = ClaudeAgentOptions(
        cwd=REPO_DIR,
        model=a.model,
        effort=a.effort if a.effort in ("low", "medium", "high", "xhigh", "max") else None,
        system_prompt={"type": "preset", "preset": "claude_code", "append": briefing_text()},
        allowed_tools=["Read", "Glob", "Grep", "LS", "WebFetch", "WebSearch", "TodoWrite"] + free_tools,
        permission_mode="default",
        can_use_tool=can_use_tool,
        mcp_servers={"aerotelic": server},
        setting_sources=[],
        max_budget_usd=float(a.max_budget) if a.max_budget else None,
    )
    cost = 0.0
    async with ClaudeSDKClient(options=options) as client:
        emit("ready", mode="general", session=session_dir, model=a.model, hosted=hosted)
        while True:
            m = await bridge.next_message()
            t = m.get("type")
            if t == "stop":
                break
            if t not in ("user", "answer"):
                continue
            text = (m.get("text") or "").strip()
            if not text:
                continue
            try:
                await client.query(text)
                async for msg in client.receive_response():
                    if isinstance(msg, AssistantMessage):
                        for b in msg.content:
                            if isinstance(b, TextBlock) and b.text.strip():
                                emit("assistant", text=b.text)
                            elif isinstance(b, ToolUseBlock):
                                emit("tool", name=short_name(b.name), brief=brief_of(b.name, b.input), error=False)
                    elif isinstance(msg, UserMessage) and isinstance(msg.content, list):
                        for b in msg.content:
                            if isinstance(b, ToolResultBlock):
                                c = b.content if isinstance(b.content, str) else json.dumps(b.content, default=str)
                                if c:
                                    emit("log", text=c[:600] + ("..." if len(c) > 600 else ""))
                    elif isinstance(msg, ResultMessage):
                        cost = msg.total_cost_usd if msg.total_cost_usd is not None else cost
                        emit("turn", seconds=msg.duration_ms / 1000.0, turns=msg.num_turns, cost_usd=cost, session_id=msg.session_id,
                             error=bool(msg.is_error), result=(msg.result or "")[:400] if msg.is_error else "")
                        if msg.is_error:
                            emit("error", text="the agent ended the turn with an error: %s" % (msg.result or msg.subtype))
            except KeyboardInterrupt:
                break
            except Exception as e:  # noqa: BLE001
                emit("error", text="%s: %s" % (type(e).__name__, e))
                emit("log", text=traceback.format_exc())
    return 0
