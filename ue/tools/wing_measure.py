"""Build and measure one wing of a project, headless -- the eyes of the
wing-authoring agent (wing_author.py), usable on its own.

    python wing_measure.py <project.yaml> <wing entity> [--out DIR] [--panel]
                           [--alpha 4] [--plot] [--snapshot] [--summary]

Runs the application's AerotelicMeasure commandlet (the app's own project
open: anchors, booleans, rebuilds), which writes measure.json -- the core's
MeasureWing figures (span, area, aspect ratio, chords, MAC, panel sweeps,
kink, twist, dihedral, sections, flaps, bodies, the outline arrays) and,
with --panel, a panel-method solve at alpha and alpha + 2 with the span
loading. This script then fits Glauert's series to that loading for the
Trefftz-plane span efficiency (the same fit range_opt.py uses), writes the
augmented file back, draws planform.png with --plot (plan view both halves
with flaps and the MAC, the chord law against an ellipse and a trapezoid,
twist and dihedral along the span) and prints a one-screen summary.

Importable: measure(project, entity, ...) -> dict; summary(m) -> str;
plot(m, path).
"""

import argparse
import json
import math
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
UE_CMD_DEFAULT = r"C:\Program Files\Epic Games\UE_5.8\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"


def default_uproject(snapshot=False):
    ue_dir = os.path.abspath(os.path.join(HERE, ".."))
    if snapshot:
        ue_dir = os.path.abspath(os.path.join(HERE, "..", "..", "..", "aerotelic_snapshot", "ue"))
    return os.path.join(ue_dir, "AerotelicUE.uproject")


# ---- the Trefftz-plane fit (as range_opt.trefftz) ----

def trefftz(y, l_over_q, span, area, n_terms=8):
    """Glauert's series fitted to l/q(y): (l/q)(theta) = 4 b sum A_n sin(n theta),
    y = -(b/2) cos theta; C_L = pi AR A_1, C_Di = pi AR sum n A_n^2 (odd n).
    Returns (C_L, C_Di, e = A_1^2 / sum n A_n^2, A)."""
    import numpy as np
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
    s = float(np.sum(ns * A * A))
    cdi = math.pi * ar * s
    e = A[0] ** 2 / s if s > 0 else float("nan")
    return cl, cdi, e, [float(a) for a in A]


# ---- running the commandlet ----

def measure(project, entity, out_dir=None, panel=False, alpha=4.0, bins=40, ue=UE_CMD_DEFAULT, uproject=None,
            snapshot=False, timeout=900, keep_log=True):
    """Runs AerotelicMeasure on <project>/<entity>; returns the measurement dict
    (measure.json, augmented with panel.trefftz when a span loading is there).
    Raises RuntimeError with the tail of the UE log when nothing was written."""
    project = os.path.abspath(project)
    if out_dir is None:
        out_dir = os.path.join(os.path.dirname(project), "measure_" + "".join(c if c.isalnum() else "_" for c in entity))
    os.makedirs(out_dir, exist_ok=True)
    if uproject is None:
        uproject = default_uproject(snapshot)
    cmd = [ue, uproject, "-run=AerotelicMeasure", "-MeasureProject=" + project, "-Entity=" + entity, "-Out=" + out_dir,
           "-Alpha=%g" % alpha, "-Bins=%d" % bins, "-unattended", "-nullrhi", "-nosplash", "-stdout", "-FullStdOutLogOutput"]
    if panel:
        cmd.append("-Panel")
    result_path = os.path.join(out_dir, "measure.json")
    if os.path.isfile(result_path):
        os.remove(result_path)
    log_path = os.path.join(out_dir, "ue_log.txt")
    t0 = time.time()
    with open(log_path, "w", encoding="utf-8", errors="replace") as logf:
        try:
            rc = subprocess.run(cmd, stdout=logf, stderr=subprocess.STDOUT, timeout=timeout).returncode
        except subprocess.TimeoutExpired:
            raise RuntimeError("the measurement timed out after %.0f s" % (time.time() - t0))
    if not os.path.isfile(result_path):
        raise RuntimeError("the measurement wrote nothing (exit %s):\n%s" % (rc, log_tail(log_path)))
    with open(result_path, "r", encoding="utf-8-sig") as f:
        m = json.load(f)
    m.setdefault("run", {})["wall_seconds"] = time.time() - t0
    m["run"]["log"] = log_path
    m["run"]["out_dir"] = out_dir
    # The span efficiency from the span loading.
    p = m.get("panel")
    if isinstance(p, dict) and isinstance(p.get("span_loading"), dict):
        sl = p["span_loading"]
        cl, cdi, e, A = trefftz(sl.get("y", []), sl.get("l_over_q", []), m.get("span", 0.0), m.get("area", 0.0))
        p["trefftz"] = {"CL": cl, "CDi": cdi, "e": e, "A": A}
    with open(result_path, "w", encoding="utf-8") as f:
        json.dump(m, f, indent=1)
    return m


def log_tail(path, n=25):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            lines = [ln.rstrip() for ln in f if "LogAerotelic" in ln or "Error" in ln or "error" in ln]
        return "\n".join(lines[-n:])
    except OSError:
        return ""


# ---- reading it back ----

def _f(x, fmt="%.4g"):
    try:
        if x is None or (isinstance(x, float) and math.isnan(x)):
            return "-"
        return fmt % x
    except (TypeError, ValueError):
        return str(x)


def summary(m):
    """A one-screen reading of a measurement, for a person or the agent."""
    out = []
    unit = ""
    out.append("%s: %s planform%s" % (m.get("name", "?"), m.get("planform_type", "?"), ", symmetric (tip to tip, one body)" if m.get("symmetric") else ""))
    out.append("  span %s  area %s (both halves)  aspect ratio %s  taper %s" % (_f(m.get("span")), _f(m.get("area")), _f(m.get("aspect_ratio"), "%.3f"), _f(m.get("taper_ratio"), "%.3f")))
    out.append("  chords: root %s  tip %s%s" % (_f(m.get("root_chord")), _f(m.get("tip_chord")),
               ("  kink %s at eta %s" % (_f(m.get("kink_chord")), _f(m.get("kink_fraction"), "%.3f"))) if m.get("kink_fraction") is not None else ""))
    out.append("  MAC %s at y %s (leading edge x %s); quarter-chord point x %s" % (_f(m.get("mac")), _f(m.get("y_mac")), _f(m.get("x_mac_le")), _f(m.get("qc_x"))))
    out.append("  sweep root to tip: LE %s  c/4 %s  TE %s deg; dihedral %s deg; twist root %s tip %s (washout %s deg)" % (
        _f(m.get("le_sweep_deg"), "%.2f"), _f(m.get("qc_sweep_deg"), "%.2f"), _f(m.get("te_sweep_deg"), "%.2f"), _f(m.get("dihedral_deg"), "%.2f"),
        _f(m.get("twist_root_deg"), "%.2f"), _f(m.get("twist_tip_deg"), "%.2f"), _f(m.get("washout_deg"), "%.2f")))
    out.append("  chord law: rms from an ellipse %s, from a trapezoid %s (of the root chord)" % (_f(m.get("elliptic_rms_deviation"), "%.4f"), _f(m.get("trapezoid_rms_deviation"), "%.4f")))
    panels = m.get("panels") or []
    if len(panels) > 1:
        for i, p in enumerate(panels):
            out.append("  panel %d: eta %.3f-%.3f, chords %s -> %s, sweep LE %.2f c/4 %.2f TE %.2f deg, dihedral %.2f, area %s" % (
                i + 1, p["eta_root"], p["eta_tip"], _f(p["root_chord"]), _f(p["tip_chord"]), p["le_sweep_deg"], p["qc_sweep_deg"], p["te_sweep_deg"], p["dihedral_deg"], _f(p["area"])))
    secs = m.get("sections") or []
    if secs:
        out.append("  sections: " + "; ".join("eta %.3f %s t/c %.3f at %.2f, camber %.3f at %.2f" % (
            s["eta"], s.get("name", ""), s["thickness_ratio"], s["x_max_thickness"], s["camber_ratio"], s["x_max_camber"]) for s in secs))
    flaps = m.get("flaps") or []
    for f in flaps:
        out.append("  flap '%s': eta %.3f-%.3f (span %s), hinge %.3f/%.3f, %.1f%% of the local chord, area %s%s" % (
            f["name"], f["eta_root"], f["eta_tip"], _f(f["span"]), f["hinge_root"], f["hinge_tip"], 100.0 * f["mean_chord_fraction"], _f(f["area"]),
            (", deflected %.1f deg" % f["deflection_deg"]) if abs(f.get("deflection_deg", 0.0)) > 1e-9 else ""))
    bodies = m.get("bodies") or []
    if bodies:
        out.append("  bodies: " + "; ".join("%s %d tris%s vol %s" % (b["name"], b["triangles"], "" if b["closed"] else " NOT CLOSED", _f(b["volume"])) for b in bodies))
    p = m.get("panel")
    if isinstance(p, dict):
        if "error" in p:
            out.append("  panel method: FAILED: %s" % p["error"])
        else:
            a = p.get("at_alpha", {})
            t = p.get("trefftz", {})
            out.append("  panel method (wing alone, S_ref %s, symmetry plane %s): alpha %s deg C_L %s (wake %s), C_m(origin) %s, Cp min %s" % (
                _f(p.get("reference_area")), "on" if p.get("symmetry_plane") else "off", _f(a.get("alpha_deg")), _f(a.get("CL")), _f(a.get("CL_wake")), _f(a.get("Cm_origin")), _f(a.get("Cp_min"))))
            out.append("    lift slope %s /rad (wake %s /rad), zero-lift alpha %s deg; Trefftz: C_L %s, C_Di %s, span efficiency e %s" % (
                _f(p.get("CL_alpha_per_rad"), "%.3f"), _f(p.get("CL_alpha_wake_per_rad"), "%.3f"), _f(p.get("alpha_zero_lift_deg"), "%.2f"),
                _f(t.get("CL")), _f(t.get("CDi")), _f(t.get("e"), "%.4f")))
            for n in a.get("notes", [])[:6]:
                out.append("    note: %s" % n)
    for n in m.get("notes") or []:
        out.append("  NOTE: %s" % n)
    r = m.get("run") or {}
    if r:
        out.append("  (measured in %.1f s)" % r.get("wall_seconds", r.get("seconds", 0.0)))
    return "\n".join(out)


def plot(m, path):
    """planform.png: plan view (both halves, flaps, MAC), chord law, twist and dihedral."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    st = m.get("stations") or {}
    y = st.get("y", [])
    xle = st.get("x_le", [])
    xte = st.get("x_te", [])
    eta = st.get("eta", [])
    chord = st.get("chord", [])
    if not y:
        return None
    fig, axes = plt.subplots(1, 3, figsize=(16, 5.5), gridspec_kw={"width_ratios": [2.2, 1, 1]})
    ax = axes[0]
    ys = [-v for v in reversed(y)] + y
    les = list(reversed(xle)) + xle
    tes = list(reversed(xte)) + xte
    ax.plot(ys, les, "k-", lw=1.5)
    ax.plot(ys, tes, "k-", lw=1.5)
    ax.plot([ys[0], ys[0]], [les[0], tes[0]], "k-", lw=1.5)
    ax.plot([ys[-1], ys[-1]], [les[-1], tes[-1]], "k-", lw=1.5)
    semi = m.get("semi_span", 1.0)
    for f in m.get("flaps") or []:
        # hinge line between the flap's ends, each side
        def interp(e, arr):
            for i in range(len(eta) - 1):
                if eta[i] <= e <= eta[i + 1]:
                    w = (e - eta[i]) / (eta[i + 1] - eta[i]) if eta[i + 1] > eta[i] else 0.0
                    return arr[i] * (1 - w) + arr[i + 1] * w
            return arr[-1]
        for sgn in (1, -1):
            yr, yt = sgn * f["eta_root"] * semi, sgn * f["eta_tip"] * semi
            xr = interp(f["eta_root"], xle) + f["hinge_root"] * interp(f["eta_root"], chord)
            xt = interp(f["eta_tip"], xle) + f["hinge_tip"] * interp(f["eta_tip"], chord)
            ter, tet = interp(f["eta_root"], xte), interp(f["eta_tip"], xte)
            ax.fill([yr, yt, yt, yr], [xr, xt, tet, ter], color="tab:orange", alpha=0.35, lw=0)
            ax.plot([yr, yt], [xr, xt], color="tab:orange", lw=1.2)
            if sgn == 1:
                ax.text(0.5 * (yr + yt), 0.5 * (xr + xt), f["name"], fontsize=8, ha="center", va="bottom", color="tab:orange")
    for s in m.get("sections") or []:
        ys_ = s["eta"] * semi
        for sgn in (1, -1):
            e = s["eta"]
            ax.plot([sgn * ys_, sgn * ys_], [min(xle) - 0.02 * semi, max(xte) + 0.02 * semi], color="tab:blue", lw=0.6, ls=":")
        ax.text(ys_, min(xle) - 0.03 * semi, "%s %.0f%%" % (s.get("name", ""), 100 * s["thickness_ratio"]), fontsize=7, ha="center", va="top", color="tab:blue")
    mac, ym, xm = m.get("mac"), m.get("y_mac"), m.get("x_mac_le")
    if mac and ym is not None and xm is not None:
        ax.plot([ym, ym], [xm, xm + mac], color="tab:red", lw=2.0)
        ax.plot([ym], [xm + 0.25 * mac], "o", color="tab:red", ms=4)
        ax.text(ym, xm + mac, " MAC %.3g" % mac, color="tab:red", fontsize=8, va="bottom")
    ax.set_aspect("equal")
    ax.invert_yaxis()
    ax.set_xlabel("y (span)")
    ax.set_ylabel("x (chordwise, aft down)")
    ax.set_title("%s: b %.3g, S %.3g, AR %.2f, taper %.2f, LE sweep %.1f deg" % (
        m.get("name", ""), m.get("span", 0), m.get("area", 0), m.get("aspect_ratio", 0), m.get("taper_ratio", 0), m.get("le_sweep_deg", 0)), fontsize=9)
    ax.grid(True, alpha=0.3)

    ax = axes[1]
    cr, ct = m.get("root_chord", 1.0) or 1.0, m.get("tip_chord", 0.0)
    ax.plot(eta, chord, "k-", lw=1.5, label="chord")
    ax.plot(eta, [cr * math.sqrt(max(0.0, 1 - e * e)) for e in eta], "--", color="tab:green", lw=1, label="ellipse, same root")
    ax.plot(eta, [cr + (ct - cr) * e for e in eta], ":", color="tab:gray", lw=1, label="trapezoid root-tip")
    ax.set_xlabel("eta")
    ax.set_ylabel("chord")
    ax.set_title("chord law", fontsize=9)
    ax.legend(fontsize=7)
    ax.grid(True, alpha=0.3)

    ax = axes[2]
    ax.plot(eta, st.get("twist_deg", []), "-", color="tab:purple", label="twist (deg)")
    ax.set_xlabel("eta")
    ax.set_ylabel("twist (deg)", color="tab:purple")
    ax2 = ax.twinx()
    ax2.plot(eta, st.get("z", []), "-", color="tab:brown", label="z (dihedral height)")
    ax2.set_ylabel("z", color="tab:brown")
    ax.set_title("twist and dihedral: washout %.2f deg, dihedral %.2f deg" % (m.get("washout_deg", 0), m.get("dihedral_deg", 0)), fontsize=9)
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("project")
    ap.add_argument("entity")
    ap.add_argument("--out", default=None)
    ap.add_argument("--panel", action="store_true", help="also one panel-method solve at --alpha and alpha + 2")
    ap.add_argument("--alpha", type=float, default=4.0)
    ap.add_argument("--bins", type=int, default=40)
    ap.add_argument("--plot", action="store_true", help="write planform.png next to measure.json")
    ap.add_argument("--snapshot", action="store_true", help="run the snapshot copy's binaries (aerotelic_snapshot)")
    ap.add_argument("--ue", default=UE_CMD_DEFAULT)
    ap.add_argument("--uproject", default=None)
    ap.add_argument("--timeout", type=float, default=900.0)
    ap.add_argument("--json", action="store_true", help="print the whole measurement as JSON instead of the summary")
    a = ap.parse_args(argv)
    try:
        m = measure(a.project, a.entity, out_dir=a.out, panel=a.panel, alpha=a.alpha, bins=a.bins, ue=a.ue, uproject=a.uproject,
                    snapshot=a.snapshot, timeout=a.timeout)
    except RuntimeError as e:
        print("FAILED: %s" % e)
        return 1
    if a.plot:
        try:
            p = plot(m, os.path.join(m["run"]["out_dir"], "planform.png"))
            if p:
                m["run"]["plot"] = p
                with open(os.path.join(m["run"]["out_dir"], "measure.json"), "w", encoding="utf-8") as f:
                    json.dump(m, f, indent=1)
        except Exception as e:  # matplotlib missing or a bad array: the numbers still stand
            print("(no plot: %s)" % e)
    if a.json:
        print(json.dumps(m, indent=1))
    else:
        print(summary(m))
        print("  measure.json: %s" % os.path.join(m["run"]["out_dir"], "measure.json"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
