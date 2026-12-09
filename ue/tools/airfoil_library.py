"""The Selig airfoil library the application caches, measured (2026-12-09).

    python airfoil_library.py [--min 0.15] [--max 0.25] [--sharp] [--query naca] [--sort thickness|name] [--limit 20]

The application downloads the UIUC coordinate database (Selig format, one
file per section) to %LOCALAPPDATA%\\WingDesigner\\selig_db (index.txt: stem
TAB display name; coord_seligFmt\\<stem>.dat). This scans every file once
and caches the figures beside the index (library_measured.json, keyed by
the file count and newest mtime): the maximum thickness ratio t/c and its
chord station, the maximum camber ratio, the trailing-edge gap as a
fraction of chord (0 = sharp: the first and last points coincide, which the
application's loft needs), and the point count. Thickness is the vertical
gap between the upper and lower surfaces interpolated on 400 chord
stations of the raw points -- the same quantity the application's
Airfoil::MaxThickness reports from the fitted curve, within a few tenths of
a percent. Files whose surfaces are not monotone in x (multi-element,
odd ordering) are measured after sorting and flagged `irregular`.

Used by the general agent's `airfoil_library` tool and on its own.
"""

import argparse
import json
import os
import sys


def library_dirs():
    base = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
    for d in (os.path.join(base, "WingDesigner", "selig_db"), os.path.join(base, "Aerotelic", "selig_db")):
        if os.path.isfile(os.path.join(d, "index.txt")):
            yield d


def measure_file(path):
    import numpy as np
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        lines = f.read().splitlines()
    pts = []
    for ln in lines[1:]:
        s = ln.split()
        if len(s) >= 2:
            try:
                x, y = float(s[0]), float(s[1])
            except ValueError:
                continue
            if abs(x) <= 1.5 and abs(y) <= 1.5:
                pts.append((x, y))
    pts = np.array(pts)
    if len(pts) < 10:
        raise ValueError("too few points")
    i_le = int(np.argmin(pts[:, 0]))
    up, lo = pts[:i_le + 1], pts[i_le:]
    if len(up) < 3 or len(lo) < 3:
        raise ValueError("no leading edge split")
    chord = float(pts[:, 0].max() - pts[:, 0].min())
    if chord <= 0.5:
        raise ValueError("chord not normalised")
    ux, uy = up[::-1, 0], up[::-1, 1]
    lx, ly = lo[:, 0], lo[:, 1]
    irregular = not (np.all(np.diff(ux) >= -1e-9) and np.all(np.diff(lx) >= -1e-9))
    if irregular:
        ou, ol = np.argsort(ux), np.argsort(lx)
        ux, uy, lx, ly = ux[ou], uy[ou], lx[ol], ly[ol]
    xg = np.linspace(pts[:, 0].min() + 0.005 * chord, pts[:, 0].max() - 0.005 * chord, 400)
    yu, yl = np.interp(xg, ux, uy), np.interp(xg, lx, ly)
    t = (yu - yl) / chord
    k = int(np.argmax(t))
    camber = 0.5 * (yu + yl) / chord
    kc = int(np.argmax(np.abs(camber)))
    te_gap = float(np.hypot(pts[0, 0] - pts[-1, 0], pts[0, 1] - pts[-1, 1]) / chord)
    return {"t_over_c": round(float(t[k]), 4), "x_t_max": round(float((xg[k] - pts[:, 0].min()) / chord), 3),
            "camber": round(float(camber[kc]), 4), "x_camber_max": round(float((xg[kc] - pts[:, 0].min()) / chord), 3),
            "te_gap": round(te_gap, 5), "sharp": te_gap <= 1e-6, "points": int(len(pts)), "irregular": bool(irregular)}


def scan(force=False):
    """Every section of the library, measured; cached beside the index."""
    out = []
    for d in library_dirs():
        dat_dir = os.path.join(d, "coord_seligFmt")
        names = {}
        with open(os.path.join(d, "index.txt"), "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                p = line.rstrip("\n").split("\t")
                if p[0].strip():
                    names[p[0].strip()] = p[1].strip() if len(p) > 1 else p[0].strip()
        files = sorted(fn for fn in os.listdir(dat_dir) if fn.endswith(".dat"))
        newest = max((os.path.getmtime(os.path.join(dat_dir, fn)) for fn in files), default=0.0)
        key = "%d:%.0f" % (len(files), newest)
        cache_path = os.path.join(d, "library_measured.json")
        if not force and os.path.isfile(cache_path):
            try:
                with open(cache_path, "r", encoding="utf-8") as f:
                    cached = json.load(f)
                if cached.get("key") == key:
                    return cached["sections"]
            except (OSError, ValueError):
                pass
        for fn in files:
            stem = fn[:-4]
            rec = {"stem": stem, "name": names.get(stem, stem), "dat": os.path.join(dat_dir, fn)}
            try:
                rec.update(measure_file(rec["dat"]))
            except Exception as e:  # noqa: BLE001 -- an unreadable file is listed as such
                rec["error"] = str(e)
            out.append(rec)
        with open(cache_path, "w", encoding="utf-8") as f:
            json.dump({"key": key, "sections": out}, f)
        break
    return out


def select(sections, query=None, min_tc=None, max_tc=None, sharp_only=False, sort="thickness", limit=20):
    q = (query or "").lower().replace(" ", "")
    rows = [r for r in sections if "error" not in r]
    if q:
        rows = [r for r in rows if q in (r["stem"] + " " + r["name"]).lower().replace(" ", "")]
    if min_tc is not None:
        rows = [r for r in rows if r["t_over_c"] >= min_tc]
    if max_tc is not None:
        rows = [r for r in rows if r["t_over_c"] <= max_tc]
    if sharp_only:
        rows = [r for r in rows if r["sharp"]]
    if sort == "name":
        rows.sort(key=lambda r: r["stem"])
    elif sort == "camber":
        rows.sort(key=lambda r: -abs(r["camber"]))
    else:
        rows.sort(key=lambda r: -r["t_over_c"])
    total = len(rows)
    return total, rows[: max(1, int(limit or 20))]


def format_rows(rows):
    lines = ["t/c     x/c   camber  TE gap   file               name"]
    for r in rows:
        lines.append("%5.1f%%  %.2f  %5.1f%%  %s  %-18s %s" % (100 * r["t_over_c"], r["x_t_max"], 100 * r["camber"],
                     "sharp " if r["sharp"] else "%.2f%% " % (100 * r["te_gap"]), r["stem"], r["name"][:60] + (" [irregular]" if r.get("irregular") else "")))
    return "\n".join(lines)


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--min", type=float, default=None, help="minimum t/c (e.g. 0.15)")
    ap.add_argument("--max", type=float, default=None, help="maximum t/c")
    ap.add_argument("--sharp", action="store_true", help="only sections whose trailing edge closes")
    ap.add_argument("--query", default=None, help="a name fragment")
    ap.add_argument("--sort", default="thickness", choices=("thickness", "name", "camber"))
    ap.add_argument("--limit", type=int, default=20)
    ap.add_argument("--rescan", action="store_true")
    a = ap.parse_args(argv[1:])
    secs = scan(force=a.rescan)
    if not secs:
        print("the Selig library is not downloaded (Airfoil browser > Download in the application)")
        return 1
    total, rows = select(secs, a.query, a.min, a.max, a.sharp, a.sort, a.limit)
    print("%d of %d sections match; showing %d" % (total, len(secs), len(rows)))
    print(format_rows(rows))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
