"""Adjoint dCFz/d(vertex) against central differences, vertex by vertex, on
the welded wing of the chain check: an interior upper-surface vertex, a
trailing-edge vertex, a tip-rim vertex, a root (welded rim) vertex, and a
leading-edge vertex, each moved in x, y and z."""
import json, os, subprocess, sys
import numpy as np

exe = r"C:\Users\Matt\devel_1\machline_spike\MachLine_adjoint\machline_adj.exe"
os.environ["PATH"] = r"C:\Users\Matt\micromamba\envs\Kratos\Library\bin;" + os.environ["PATH"]

def read_vtk_points_and_vectors(path, name):
    lines = open(path).read().split("\n")
    i = 0; pts = None; vec = None; n_pts = 0
    while i < len(lines):
        t = lines[i].split()
        if t and t[0] == "POINTS":
            n = int(t[1]); vals = []; i += 1
            while len(vals) < 3 * n: vals += lines[i].split(); i += 1
            pts = np.array(vals, float).reshape(n, 3); continue
        if t and t[0] == "POINT_DATA":
            n_pts = int(t[1])
        if t and t[0] == "VECTORS" and t[1] == name:
            vals = []; i += 1
            while len(vals) < 3 * n_pts: vals += lines[i].split(); i += 1
            vec = np.array(vals, float).reshape(n_pts, 3); continue
        i += 1
    return pts, vec

def read_input_mesh(path):
    lines = open(path).read().split("\n")
    j = 0
    while not lines[j].startswith("POINTS"): j += 1
    n = int(lines[j].split()[1])
    pts = np.array([list(map(float, lines[j + 1 + k].split())) for k in range(n)])
    k = j + 1 + n
    while not lines[k].startswith("POLYGONS"): k += 1
    m = int(lines[k].split()[1])
    tris = np.array([list(map(int, lines[k + 1 + q].split()[1:4])) for q in range(m)])
    return lines, j, pts, tris

result_vtk = sys.argv[1] if len(sys.argv) > 1 else "result_adjoint.vtk"
template_json = sys.argv[2] if len(sys.argv) > 2 else "input_base.json"
template_report = "report_base_cp.json" if "cp" in template_json else "report_base.json"
lines, j, P, T = read_input_mesh("wing.vtk")
res_pts, dCz = read_vtk_points_and_vectors(result_vtk, "CFz_sensitivity_adjoint")
print("input vertices", len(P), "result points", len(res_pts), "vectors", len(dCz))
print("result points beyond the input (clones): first", len(P), "coincide with the input to",
      np.abs(res_pts[:len(P)] - P).max())
print("clone vectors (should be zero if the design variables are the originals):", np.abs(dCz[len(P):]).max() if len(dCz) > len(P) else "none")

# Edge use counts -> rims; TE = vertices on the max-x side of a chord... use geometry: TE vertices have x close to local max.
# Pick candidates by geometry.
y = P[:, 1]; x = P[:, 0]; z = P[:, 2]
mid = np.abs(y - 1.5) < 0.2
chord_lo, chord_hi = x[mid].min(), x[mid].max()
def pick(cond, label):
    idx = np.where(cond)[0]
    if len(idx) == 0: print("no vertex for", label); return None
    k = idx[0]
    print(f"{label}: vertex {k} at {P[k]}")
    return k

cands = {
    "interior upper": pick(mid & (x > chord_lo + 0.4 * (chord_hi - chord_lo)) & (x < chord_lo + 0.6 * (chord_hi - chord_lo)) & (z > 0.02), "interior upper"),
    "trailing edge": pick(mid & (x > chord_hi - 1e-6), "trailing edge"),
    "leading edge": pick(mid & (x < chord_lo + 1e-6), "leading edge"),
    "tip rim": pick(np.abs(y - y.max()) < 1e-9, "tip rim"),
    "root rim": pick(np.abs(y) < 1e-9, "root rim"),
}
base = json.load(open(template_report))["total_forces"]["Cz"]
h = float(sys.argv[3]) if len(sys.argv) > 3 else 1e-4
tmpl = open(template_json).read().replace("result_base_cp.vtk", "result_base.vtk").replace("report_base_cp.json", "report_base.json")
for label, k in cands.items():
    if k is None: continue
    for c, cname in enumerate("xyz"):
        vals = []
        for sgn, nm in ((+1, "plus"), (-1, "minus")):
            out = list(lines)
            p = P[k].copy(); p[c] += sgn * h
            out[j + 1 + k] = f"{p[0]:.12g} {p[1]:.12g} {p[2]:.12g}"
            open(f"vfd_{nm}.vtk", "w").write("\n".join(out))
            inp = tmpl.replace("wing.vtk", f"vfd_{nm}.vtk").replace("result_base.vtk", f"vfd_{nm}.vtk.out.vtk").replace("report_base.json", f"vfd_{nm}.json")
            open(f"input_vfd_{nm}.json", "w").write(inp)
            r = subprocess.run([exe, f"input_vfd_{nm}.json"], capture_output=True, text=True)
            if "MachLine exited successfully" not in r.stdout: print("   FAILED", label, cname, nm); vals.append(np.nan); continue
            vals.append(json.load(open(f"vfd_{nm}.json"))["total_forces"]["Cz"])
        fd = (vals[0] - vals[1]) / (2 * h)
        print(f"   {label} d{cname}: adjoint {dCz[k][c]: .6e}  difference {fd: .6e}  ratio {dCz[k][c] / fd if fd else float('nan'): .4f}")

