"""The TACS node-coordinate derivatives (structural_fea_tacs.py, xpt_sens)
against central differences of complete jobs (2026-12-12).

    python tacs_xpt_check.py <job directory> [n_nodes_to_test] [h]

Copies the job, runs it once with AEROTELIC_XPT_SENS=1 (the derivatives of
the mass, every KS failure index and the natural frequencies with respect
to every structural node's position), then for a few nodes -- a loaded skin
node, a rib-interior node, a node on a mass item's attachment -- moves one
coordinate by +-h in nodes.bin, reruns the job, and compares the difference
of each function with the derivative. Runs in the TACS environment (WSL).
"""
import json
import os
import shutil
import struct
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import structural_fea as sf  # noqa: E402

NODES_MAGIC = sf.NODES_MAGIC


def write_nodes(path, nodes):
    with open(path, "wb") as f:
        f.write(NODES_MAGIC)
        f.write(struct.pack("<I", len(nodes)))
        f.write(np.ascontiguousarray(nodes, dtype="<f8").tobytes())


def run(job_dir, xpt):
    env = dict(os.environ)
    if xpt:
        env["AEROTELIC_XPT_SENS"] = "1"
    else:
        env.pop("AEROTELIC_XPT_SENS", None)
    t0 = time.time()
    r = subprocess.run([sys.executable, os.path.join(HERE, "structural_fea_tacs.py"), job_dir], capture_output=True, text=True, env=env)
    if r.returncode != 0:
        print(r.stdout[-3000:])
        print(r.stderr[-3000:])
        raise SystemExit("the job failed in %s" % job_dir)
    with open(os.path.join(job_dir, "job.json"), encoding="utf-8-sig") as f:
        out = json.load(f)["outputs"]["result"]
    with open(os.path.join(job_dir, out), encoding="utf-8") as f:
        return json.load(f), time.time() - t0


def values_of(result):
    """{function name: value} as the derivative rows are named."""
    v = {}
    for fn in (result.get("sensitivities") or {}).get("functions") or []:
        name = fn["name"] if fn["name"] != "ks_failure" else None
        if name is None:
            # the KS rows are named ks_<prop>; recover the prop from the component list
            comp = fn.get("component")
            for c in result.get("components") or []:
                if c["label"] == comp:
                    name = "ks_%d" % int(c["prop"])
                    break
        if name:
            v[name] = float(fn["value"])
    for k, f in enumerate(result.get("natural_frequencies") or []):
        v["frequency_%d" % (k + 1)] = float(f)
    return v


def main(argv):
    src = argv[1]
    n_test = int(argv[2]) if len(argv) > 2 else 3
    h = float(argv[3]) if len(argv) > 3 else 2e-5
    work = src.rstrip("/\\") + "_xpt"
    if os.path.isdir(work):
        shutil.rmtree(work)
    shutil.copytree(src, work)
    with open(os.path.join(work, "job.json"), encoding="utf-8-sig") as f:
        job = json.load(f)
    # the VTK goes beside the job, not where the original pointed
    job["outputs"]["vtk"] = os.path.join(work, "xpt_check.vtk").replace("\\", "/")
    with open(os.path.join(work, "job.json"), "w", encoding="utf-8") as f:
        json.dump(job, f, indent=1)
    nodes = sf.read_nodes(os.path.join(work, job["nodes"]))
    faces, _ = sf.read_faces(os.path.join(work, job["faces"]))
    rib_faces, _ = sf.read_faces(os.path.join(work, job["rib_faces"])) if job.get("rib_faces") else (np.zeros((0, 3), dtype=np.int64), None)

    base, seconds = run(work, True)
    xs = base.get("xpt_sensitivities")
    if not xs:
        raise SystemExit("the job wrote no node-coordinate derivatives")
    names = xs["functions"]
    n_nodes = xs["n_nodes"]
    d = np.fromfile(os.path.join(work, xs["file"]), dtype="<f8").reshape(len(names), n_nodes, 3)
    v0 = values_of(base)
    print("base job in %.1f s: %d functions x %d nodes; functions %s" % (seconds, len(names), n_nodes, ", ".join(names[:6]) + (" ..." if len(names) > 6 else "")))
    # the mass derivative has a closed form: rho t dA/dX summed over the shells -- its largest entry as a scale
    print("largest |d mass / dX| %.4g kg/m; largest |d f1 / dX| %.4g Hz/m" % (np.abs(d[names.index("mass")]).max() if "mass" in names else float("nan"),
          np.abs(d[names.index("frequency_1")]).max() if "frequency_1" in names else float("nan")))

    # The nodes to test: a skin node with a LARGE BUT NOT THE LARGEST
    # derivative of the first KS (the largest sits on a stress-singular seam
    # sliver, where the derivative changes ninefold over a 2e-5 step and no
    # difference can confirm it: the first run of this check), a rib-only
    # node, and the structural node nearest a mass item.
    skin_nodes = np.unique(faces)
    rib_nodes = np.setdiff1d(np.unique(rib_faces), skin_nodes) if len(rib_faces) else np.zeros(0, dtype=np.int64)
    ks_rows = [i for i, n in enumerate(names) if n.startswith("ks_")]
    picks = []
    if ks_rows:
        mag = np.linalg.norm(d[ks_rows[0]], axis=1)
        order = skin_nodes[np.argsort(mag[skin_nodes])]
        picks.append(("skin, 90th percentile of dKS", int(order[int(0.9 * len(order))])))
    if len(rib_nodes):
        mag = np.linalg.norm(d[ks_rows[0]] if ks_rows else d[0], axis=1)
        order = rib_nodes[np.argsort(mag[rib_nodes])]
        picks.append(("rib interior, 90th percentile of dKS", int(order[int(0.9 * len(order))])))
    if job.get("masses"):
        at = np.array(job["masses"][0]["at"], dtype=np.float64)
        picks.append(("nearest a mass item", int(np.argmin(np.linalg.norm(nodes - at, axis=1)))))
    rng = np.random.default_rng(3)
    while len(picks) < n_test:
        picks.append(("random skin", int(rng.choice(skin_nodes))))
    picks = picks[:n_test]

    # A difference is trusted only when the function moved by much more than
    # the solver resolves it: the linear solve and the Lanczos eigensolver
    # leave ~1e-8 relative in a value, so |F+ - F-| must exceed 1e-6 |F|.
    def resolvable(name, fd):
        return abs(fd) * 2.0 * h > 1e-6 * max(abs(v0.get(name, 1.0)), 1e-300)

    worst = {}
    n_ok = n_all = 0
    for label, node in picks:
        for c, cname in enumerate("xyz"):
            vals = []
            for sgn in (+1, -1):
                moved = nodes.copy()
                moved[node, c] += sgn * h
                write_nodes(os.path.join(work, job["nodes"]), moved)
                r, _ = run(work, False)
                vals.append(values_of(r))
            write_nodes(os.path.join(work, job["nodes"]), nodes)
            print("node %d (%s) d%s:" % (node, label, cname))
            for i, name in enumerate(names):
                if name not in vals[0] or name not in vals[1]:
                    continue
                fd = (vals[0][name] - vals[1][name]) / (2.0 * h)
                ad = d[i, node, c]
                if not resolvable(name, fd):
                    if name == "mass" or name.startswith("frequency") or (ks_rows and i == ks_rows[0]):
                        print("   %-14s derivative %12.5e  difference %12.5e  (below the solver's resolution)" % (name, ad, fd))
                    continue
                rel = abs(ad - fd) / abs(fd)
                n_all += 1
                n_ok += rel < 2e-2
                flag = "" if rel < 2e-2 else "   <-- off"
                if name == "mass" or name.startswith("frequency") or (ks_rows and i == ks_rows[0]) or flag:
                    print("   %-14s derivative %12.5e  difference %12.5e  rel %.1e%s" % (name, ad, fd, rel, flag))
                worst[name] = max(worst.get(name, 0.0), rel)
    print("resolvable comparisons within 2%%: %d of %d" % (n_ok, n_all))
    print("worst relative error per function (where the difference resolves it):")
    for name in names:
        if name in worst:
            print("   %-14s %.2e" % (name, worst[name]))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
