import numpy as np, json, subprocess, os
def pts(path):
    L = open(path).read().split("\n"); j = 0
    while not L[j].startswith("POINTS"): j += 1
    n = int(L[j].split()[1]); return np.array([list(map(float, L[j+1+k].split())) for k in range(n)])
for tag in ("p3", "p4"):
    a, b = pts(f"wing_{tag}_plus.vtk"), pts(f"wing_{tag}_dirplus.vtk")
    print(tag, "rebuilt vs directional plus mesh: max |dx| %.3e" % np.abs(a-b).max(), " (motion %.3e)" % np.abs(a - pts("wing.vtk")).max())
# noise: Cz of the base mesh with a 1e-9 jitter on every vertex
exe = r"C:\Users\Matt\devel_1\machline_spike\MachLine_adjoint\machline_adj.exe"
L = open("wing.vtk").read().split("\n"); j = 0
while not L[j].startswith("POINTS"): j += 1
n = int(L[j].split()[1]); P = pts("wing.vtk")
rng = np.random.default_rng(1)
for eps in (1e-9, 1e-7, 1e-5):
    Q = P + rng.normal(size=P.shape) * eps
    out = list(L)
    for k in range(n): out[j+1+k] = "%.12g %.12g %.12g" % tuple(Q[k])
    open("jit.vtk", "w").write("\n".join(out))
    inp = open("input_base.json").read().replace("wing.vtk", "jit.vtk").replace("result_base.vtk", "jit_out.vtk").replace("report_base.json", "jit.json")
    open("input_jit.json", "w").write(inp)
    r = subprocess.run([exe, "input_jit.json"], capture_output=True, text=True)
    cz = json.load(open("jit.json"))["total_forces"]["Cz"]
    print("jitter %.0e: Cz %.10f  (base %.10f, change %.2e)" % (eps, cz, json.load(open("report_base.json"))["total_forces"]["Cz"], cz - json.load(open("report_base.json"))["total_forces"]["Cz"]))
