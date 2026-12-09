"""The EPISODE LIBRARY: every diagnosis of an optimisation run, what the user
made of it, and what happened next -- in one local SQLite file (2026-12-07).

    python diag_store.py stats
    python diag_store.py list [--project NAME] [--limit N]
    python diag_store.py show <episode id>
    python diag_store.py search "<words>" [--limit N]
    python diag_store.py verdict <episode id> correct|partial|wrong [--note "..."]
    python diag_store.py outcome <episode id> --next <run folder> [--remedy "..."] [--note "..."]
    python diag_store.py export <episode id> > episode.json

WHY A LIBRARY. A diagnosis is worth more than the run it was made on. The next
run that fails the same way -- on this project, another project, another
user's machine once the libraries are pooled -- should start from "a run with
this signature was infeasible because the sizing hit its iteration cap; raising
it fixed it", not from scratch. That is the mechanism by which the diagnostic
agent learns without anyone training a model: the agent retrieves similar past
episodes and reasons from them, every new episode improves the next retrieval,
and nothing is a black box -- you can read why it said what it said, and delete
an episode that turned out wrong.

THREE TABLES. `episodes` (the run's manifest, the question, the structured
findings, the report, the tool trace, cost); `verdicts` (the user's judgement
of an episode: correct / partial / wrong, with a note); `outcomes` (the run
that followed, what remedy was applied, and the before/after progress). The
verdict and the outcome are the SIGNAL: without them the library is a pile of
transcripts; with them it knows which diagnoses held up and which remedies
worked, and retrieval can weight accordingly.

RETRIEVAL. Full-text search over the episode's words (SQLite's built-in FTS5,
BM25-ranked; a LIKE fallback when the build lacks FTS5) plus a structured
match on the run's signature (project, dominant penalty categories, which
constraint was active, whether the baseline was feasible). No embedding
service is needed for a first cut; the schema leaves room for one later.

The file lives in the per-user data directory the application uses for its
material library (%LOCALAPPDATA%\\MS2 Aerodynamics\\WingDesigner), as
diagnostics.sqlite; AEROTELIC_DIAG_DB overrides the path.
"""

import datetime
import json
import os
import sqlite3

SCHEMA_VERSION = 1


def default_path():
    env = os.environ.get("AEROTELIC_DIAG_DB")
    if env:
        return env
    base = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
    return os.path.join(base, "MS2 Aerodynamics", "WingDesigner", "diagnostics.sqlite")


def _now():
    return datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def _dumps(obj):
    return json.dumps(obj, default=str, ensure_ascii=False) if obj is not None else None


def _loads(text):
    if text is None:
        return None
    try:
        return json.loads(text)
    except ValueError:
        return text


class Store:
    """One open library. Use as a context manager or call close()."""

    def __init__(self, path=None):
        self.path = path or default_path()
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        self.db = sqlite3.connect(self.path)
        self.db.row_factory = sqlite3.Row
        self.db.execute("pragma journal_mode=wal")
        self.fts = self._has_fts5()
        self._create()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        self.db.commit()
        self.db.close()

    def _has_fts5(self):
        try:
            return any("FTS5" in r[0] for r in self.db.execute("pragma compile_options"))
        except sqlite3.Error:
            return False

    def _create(self):
        c = self.db
        c.executescript("""
            create table if not exists meta (key text primary key, value text);
            create table if not exists episodes (
                id integer primary key,
                created text not null,
                run_folder text not null,
                run_name text,
                project text,
                question text,
                manifest_json text,
                signature_json text,
                observations_json text,
                briefing_version text,
                model text,
                findings_json text,
                report_md text,
                trace_json text,
                input_tokens integer,
                output_tokens integer,
                cost_usd real,
                seconds real
            );
            create table if not exists verdicts (
                id integer primary key,
                episode_id integer not null references episodes(id) on delete cascade,
                created text not null,
                verdict text not null check (verdict in ('correct', 'partial', 'wrong')),
                note text
            );
            create table if not exists outcomes (
                id integer primary key,
                episode_id integer not null references episodes(id) on delete cascade,
                created text not null,
                next_run_folder text,
                remedy_applied text,
                note text,
                before_json text,
                after_json text
            );
            create index if not exists episodes_project on episodes(project);
            create index if not exists episodes_run on episodes(run_folder);
        """)
        if self.fts:
            c.execute("create virtual table if not exists episodes_fts using fts5(episode_id unindexed, body)")
        c.execute("insert or replace into meta(key, value) values ('schema_version', ?)", (str(SCHEMA_VERSION),))
        c.commit()

    # ---- writing ----

    def add_episode(self, run_folder, question, manifest, findings, report_md, trace=None, model=None,
                    briefing_version=None, input_tokens=None, output_tokens=None, cost_usd=None, seconds=None):
        """Store one diagnosis. `manifest` is diag_manifest.run_manifest's dict,
        `findings` the agent's structured list, `report_md` its prose. Returns the id."""
        run = (manifest or {}).get("run") or {}
        project = run.get("project_file")
        sig = signature(manifest)
        obs = (manifest or {}).get("observations") or []
        cur = self.db.execute(
            """insert into episodes(created, run_folder, run_name, project, question, manifest_json, signature_json,
               observations_json, briefing_version, model, findings_json, report_md, trace_json,
               input_tokens, output_tokens, cost_usd, seconds)
               values (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)""",
            (_now(), os.path.abspath(run_folder), run.get("name") or os.path.basename(run_folder),
             os.path.basename(project) if project else None, question, _dumps(manifest), _dumps(sig), _dumps(obs),
             briefing_version, model, _dumps(findings), report_md, _dumps(trace), input_tokens, output_tokens, cost_usd, seconds))
        eid = cur.lastrowid
        self._index(eid)
        self.db.commit()
        return eid

    def add_verdict(self, episode_id, verdict, note=None):
        if verdict not in ("correct", "partial", "wrong"):
            raise ValueError("verdict must be correct, partial or wrong")
        self._require(episode_id)
        self.db.execute("insert into verdicts(episode_id, created, verdict, note) values (?,?,?,?)", (episode_id, _now(), verdict, note))
        self._index(episode_id)
        self.db.commit()

    def add_outcome(self, episode_id, next_run_folder=None, remedy_applied=None, note=None, before=None, after=None):
        """What happened after the diagnosis: the run that followed and its
        progress against this episode's. `before`/`after` are progress dicts
        (diag_manifest.run_manifest()['progress'])."""
        self._require(episode_id)
        self.db.execute("insert into outcomes(episode_id, created, next_run_folder, remedy_applied, note, before_json, after_json) values (?,?,?,?,?,?,?)",
                        (episode_id, _now(), os.path.abspath(next_run_folder) if next_run_folder else None, remedy_applied, note, _dumps(before), _dumps(after)))
        self._index(episode_id)
        self.db.commit()

    def delete(self, episode_id):
        self._require(episode_id)
        self.db.execute("delete from verdicts where episode_id = ?", (episode_id,))
        self.db.execute("delete from outcomes where episode_id = ?", (episode_id,))
        self.db.execute("delete from episodes where id = ?", (episode_id,))
        if self.fts:
            self.db.execute("delete from episodes_fts where episode_id = ?", (episode_id,))
        self.db.commit()

    def _require(self, episode_id):
        if self.db.execute("select 1 from episodes where id = ?", (episode_id,)).fetchone() is None:
            raise KeyError("no episode %s" % episode_id)

    def _index(self, episode_id):
        """(Re)build the full-text body of one episode: question, observations,
        findings, verdicts, outcomes -- everything a later search should hit."""
        if not self.fts:
            return
        ep = self.get(episode_id)
        parts = [ep.get("run_name") or "", ep.get("project") or "", ep.get("question") or ""]
        parts += ep.get("observations") or []
        for f in ep.get("findings") or []:
            if isinstance(f, dict):
                parts += [str(f.get(k, "")) for k in ("title", "finding", "cause", "evidence", "remedy", "category")]
            else:
                parts.append(str(f))
        parts.append(ep.get("report_md") or "")
        for v in ep.get("verdicts") or []:
            parts += [v.get("verdict") or "", v.get("note") or ""]
        for o in ep.get("outcomes") or []:
            parts += [o.get("remedy_applied") or "", o.get("note") or ""]
        self.db.execute("delete from episodes_fts where episode_id = ?", (episode_id,))
        self.db.execute("insert into episodes_fts(episode_id, body) values (?, ?)", (episode_id, "\n".join(p for p in parts if p)))

    # ---- reading ----

    def get(self, episode_id, with_manifest=False):
        row = self.db.execute("select * from episodes where id = ?", (episode_id,)).fetchone()
        if row is None:
            raise KeyError("no episode %s" % episode_id)
        ep = dict(row)
        for key in ("signature_json", "observations_json", "findings_json", "trace_json"):
            ep[key[:-5]] = _loads(ep.pop(key))
        if with_manifest:
            ep["manifest"] = _loads(ep.pop("manifest_json"))
        else:
            ep.pop("manifest_json", None)
        ep["verdicts"] = [dict(v) for v in self.db.execute("select verdict, note, created from verdicts where episode_id = ? order by id", (episode_id,))]
        ep["outcomes"] = []
        for o in self.db.execute("select * from outcomes where episode_id = ? order by id", (episode_id,)):
            d = dict(o)
            d["before"] = _loads(d.pop("before_json"))
            d["after"] = _loads(d.pop("after_json"))
            ep["outcomes"].append(d)
        return ep

    def list(self, project=None, limit=50):
        q = "select id, created, run_name, project, question, model, cost_usd from episodes"
        args = []
        if project:
            q += " where project = ?"
            args.append(project)
        q += " order by id desc limit ?"
        args.append(limit)
        out = []
        for r in self.db.execute(q, args):
            d = dict(r)
            d["verdict"] = self._last_verdict(d["id"])
            d["outcomes"] = self.db.execute("select count(*) from outcomes where episode_id = ?", (d["id"],)).fetchone()[0]
            out.append(d)
        return out

    def _last_verdict(self, episode_id):
        r = self.db.execute("select verdict from verdicts where episode_id = ? order by id desc limit 1", (episode_id,)).fetchone()
        return r[0] if r else None

    def search(self, query, limit=5):
        """Episodes whose words match `query`, best first: [(id, rank, snippet)]."""
        if self.fts:
            try:
                rows = self.db.execute(
                    "select episode_id, bm25(episodes_fts) as rank, snippet(episodes_fts, 1, '[', ']', ' ... ', 24) as snip "
                    "from episodes_fts where episodes_fts match ? order by rank limit ?", (_fts_query(query), limit)).fetchall()
                return [(r[0], r[1], r[2]) for r in rows]
            except sqlite3.OperationalError:
                pass   # a query FTS5 cannot parse: fall through to LIKE
        words = [w for w in query.split() if w]
        if not words:
            return []
        cond = " and ".join("(coalesce(question,'') || coalesce(observations_json,'') || coalesce(findings_json,'') || coalesce(report_md,'')) like ?" for _ in words)
        rows = self.db.execute("select id from episodes where %s order by id desc limit ?" % cond, ["%%%s%%" % w for w in words] + [limit]).fetchall()
        return [(r[0], 0.0, "") for r in rows]

    def similar(self, manifest, limit=5, exclude_run=None):
        """Episodes whose run SIGNATURE resembles this manifest's, best first:
        [(id, score, why)]. The signature is structural -- which penalty
        categories dominated, which constraint was active, whether the baseline
        was feasible -- so a run that fails the same WAY is found even when the
        words differ."""
        target = signature(manifest)
        out = []
        for r in self.db.execute("select id, run_folder, signature_json from episodes"):
            if exclude_run and os.path.normcase(r["run_folder"]) == os.path.normcase(os.path.abspath(exclude_run)):
                continue
            sig = _loads(r["signature_json"]) or {}
            score, why = _similarity(target, sig)
            if score > 0:
                out.append((r["id"], score, why))
        out.sort(key=lambda t: -t[1])
        return out[:limit]

    def stats(self):
        n = self.db.execute("select count(*) from episodes").fetchone()[0]
        v = dict(self.db.execute("select verdict, count(*) from verdicts group by verdict").fetchall())
        o = self.db.execute("select count(*) from outcomes").fetchone()[0]
        cost = self.db.execute("select coalesce(sum(cost_usd), 0) from episodes").fetchone()[0]
        return {"path": self.path, "schema_version": SCHEMA_VERSION, "fts5": self.fts, "episodes": n, "verdicts": v, "outcomes": o, "total_cost_usd": round(cost, 3)}

    def describe(self, episode_id, max_chars=1800):
        """A compact text of one episode for an agent's context: the signature,
        the findings, the verdict and the outcome. Bounded."""
        ep = self.get(episode_id)
        lines = ["episode %d (%s) -- run %s, project %s" % (ep["id"], ep["created"], ep.get("run_name"), ep.get("project"))]
        if ep.get("question"):
            lines.append("question: %s" % ep["question"])
        sig = ep.get("signature") or {}
        if sig:
            lines.append("signature: %s" % json.dumps(sig, ensure_ascii=False))
        for f in (ep.get("findings") or [])[:6]:
            if isinstance(f, dict):
                lines.append("finding: %s -- %s" % (f.get("title") or f.get("category") or "", f.get("finding") or f.get("cause") or ""))
                if f.get("remedy"):
                    lines.append("  remedy: %s" % f["remedy"])
            else:
                lines.append("finding: %s" % f)
        for v in ep.get("verdicts") or []:
            lines.append("USER VERDICT: %s%s" % (v["verdict"], (" -- " + v["note"]) if v.get("note") else ""))
        for o in ep.get("outcomes") or []:
            b, a = o.get("before") or {}, o.get("after") or {}
            lines.append("OUTCOME: next run %s; remedy applied: %s; feasible %s -> %s, best J %s -> %s%s" % (
                os.path.basename(o.get("next_run_folder") or "?"), o.get("remedy_applied") or "?",
                (b.get("feasible") or {}).get("count"), (a.get("feasible") or {}).get("count"),
                (b.get("best") or {}).get("J"), (a.get("best") or {}).get("J"),
                (" -- " + o["note"]) if o.get("note") else ""))
        text = "\n".join(lines)
        return text if len(text) <= max_chars else text[:max_chars - 4] + " ..."


# ---------------------------------------------------------------------------
# the run signature and its similarity
# ---------------------------------------------------------------------------

def signature(manifest):
    """The structural fingerprint of a run, for finding runs that fail the
    same way: project, the dominant penalty categories, which structural
    limit was active, whether anything was feasible, whether the baseline
    was, sizing on/off, and the counts."""
    if not manifest:
        return {}
    run = manifest.get("run") or {}
    prog = manifest.get("progress") or {}
    cfg = manifest.get("configuration") or {}
    cats = list((prog.get("penalty_categories") or {}).keys())[:3]
    f1 = prog.get("first_mode_hz") or {}
    ks = prog.get("failure_index") or {}
    base = manifest.get("baseline_evaluation") or {}
    bsz = base.get("sizing") or {}
    return {
        "project": os.path.basename(run.get("project_file") or "") or None,
        "evaluations": prog.get("evaluations", 0),
        "any_feasible": bool((prog.get("feasible") or {}).get("count")),
        "baseline_feasible": bool(bsz.get("feasible")) if bsz else None,
        "best_is_baseline": (prog.get("best") or {}).get("eval") == 1,
        "dominant_penalties": cats,
        "first_mode_active": bool(f1.get("below_the_floor")),
        "failure_index_active": bool(ks.get("above_the_limit")),
        "sizing": ((cfg.get("run_settings") or {}).get("sizing", True)) if cfg else None,
        "sizing_iteration_cap_hit": ((bsz.get("slsqp") or {}).get("status") == 9) if bsz else None,
        "groups_on_a_bound": len(bsz.get("groups_on_a_bound") or []) if bsz else None,
        "lift_only_trims": any("LIFT ONLY" in o for o in (manifest.get("observations") or [])),
    }


def _similarity(a, b):
    """A score in [0, 1] and the reasons, over the signature fields."""
    score, why, weight = 0.0, [], 0.0
    def add(w, hit, label):
        nonlocal score, weight
        weight += w
        if hit:
            score += w
            why.append(label)
    add(1.0, a.get("project") and a.get("project") == b.get("project"), "same project")
    shared = set(a.get("dominant_penalties") or []) & set(b.get("dominant_penalties") or [])
    add(3.0, bool(shared), "shared penalty categories: %s" % ", ".join(sorted(shared)) if shared else "")
    add(2.0, a.get("first_mode_active") and b.get("first_mode_active"), "first-mode floor active in both")
    add(1.5, a.get("failure_index_active") and b.get("failure_index_active"), "failure index active in both")
    add(1.5, a.get("any_feasible") == b.get("any_feasible"), "same feasibility outcome")
    add(1.0, a.get("baseline_feasible") is not None and a.get("baseline_feasible") == b.get("baseline_feasible"), "same baseline feasibility")
    add(1.0, a.get("sizing_iteration_cap_hit") and b.get("sizing_iteration_cap_hit"), "sizing hit its cap in both")
    add(1.0, a.get("lift_only_trims") and b.get("lift_only_trims"), "lift-only trims in both")
    add(0.5, a.get("best_is_baseline") and b.get("best_is_baseline"), "best still the baseline in both")
    return (score / weight if weight else 0.0), [w for w in why if w]


def _fts_query(text):
    """A safe FTS5 query: each word quoted, OR'd, so punctuation cannot break it."""
    words = [w.strip('"') for w in text.split() if w.strip('"')]
    return " OR ".join('"%s"' % w.replace('"', '""') for w in words) if words else '""'


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main(argv):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--db", default=None, help="the library file (default: the per-user diagnostics.sqlite)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("stats")
    p = sub.add_parser("list"); p.add_argument("--project"); p.add_argument("--limit", type=int, default=50)
    p = sub.add_parser("show"); p.add_argument("id", type=int); p.add_argument("--manifest", action="store_true")
    p = sub.add_parser("search"); p.add_argument("query"); p.add_argument("--limit", type=int, default=5)
    p = sub.add_parser("verdict"); p.add_argument("id", type=int); p.add_argument("verdict", choices=("correct", "partial", "wrong")); p.add_argument("--note")
    p = sub.add_parser("outcome"); p.add_argument("id", type=int); p.add_argument("--next", required=True); p.add_argument("--remedy"); p.add_argument("--note")
    p = sub.add_parser("export"); p.add_argument("id", type=int)
    p = sub.add_parser("delete"); p.add_argument("id", type=int)
    a = ap.parse_args(argv[1:])
    with Store(a.db) as st:
        if a.cmd == "stats":
            print(json.dumps(st.stats(), indent=1))
        elif a.cmd == "list":
            for r in st.list(a.project, a.limit):
                print("%4d  %s  %-16s %-16s verdict %-8s outcomes %d  %s" % (r["id"], r["created"], r.get("run_name") or "", r.get("project") or "", r.get("verdict") or "-", r["outcomes"], (r.get("question") or "")[:60]))
        elif a.cmd == "show":
            print(json.dumps(st.get(a.id, with_manifest=a.manifest), indent=1, ensure_ascii=False))
        elif a.cmd == "search":
            for eid, rank, snip in st.search(a.query, a.limit):
                print("%4d  rank %.3f  %s" % (eid, rank, snip.replace("\n", " ")))
        elif a.cmd == "verdict":
            st.add_verdict(a.id, a.verdict, a.note)
            print("verdict recorded on episode %d" % a.id)
        elif a.cmd == "outcome":
            import diag_manifest as dm
            ep = st.get(a.id, with_manifest=True)
            before = ((ep.get("manifest") or {}).get("progress"))
            after = dm.run_manifest(a.next, with_baseline=False).get("progress")
            st.add_outcome(a.id, a.next, a.remedy, a.note, before, after)
            print("outcome recorded on episode %d: feasible %s -> %s" % (a.id, (before or {}).get("feasible", {}).get("count"), (after or {}).get("feasible", {}).get("count")))
        elif a.cmd == "export":
            print(json.dumps(st.get(a.id, with_manifest=True), indent=1, ensure_ascii=False, default=str))
        elif a.cmd == "delete":
            st.delete(a.id)
            print("episode %d deleted" % a.id)
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(main(sys.argv))
