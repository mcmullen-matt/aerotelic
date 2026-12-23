// The whole gradient chain on a wing alone, end to end (2026-12-12; the
// first demonstration of core/docs/geometry_ad_survey.md):
//
//   planform parameters --(WingMeshSensitivity: forward-mode AD)--> d(half-wing vertices)/dp
//   --(mirror, MeshBoolean weld of the two halves + MeshBooleanDerivative)--> d(full-wing vertices)/dp
//   --(MachLine adjoint-dev: dCF/d(vertex))--> dCF/dp = sum_i dCF/dx_i . dx_i/dp
//
// checked against a central difference of two complete MachLine solves on
// the wing rebuilt at p +- h. Needs MachLine's adjoint-dev build
// (AEROTELIC_MACHLINE_ADJOINT, default devel_1\machline_spike\MachLine_adjoint\
// machline_adj.exe) and gfortran's runtime on PATH (the Kratos environment's
// Library\bin is prepended here). The adjoint is slow (minutes for a few
// hundred vertices: dAIC/dX is built for every vertex coordinate), so the
// wing is coarse; the job folder is kept under %TEMP%\aerotelic_wing_chain_*.
//
// What this does not yet cover: the symmetric wing's own root bay (the two
// halves are welded by the boolean instead), moments, the circulation-based
// induced drag, the prescribed wake (MachLine sheds from its 120-degree
// rule here), and the application's placement.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "aerotelic/airfoil.hpp"
#include "aerotelic/galerkin_panel.hpp"
#include "aerotelic/mesh.hpp"
#include "aerotelic/mesh_boolean.hpp"
#include "aerotelic/tri_panel.hpp"
#include "aerotelic/wing_model.hpp"
#include "aerotelic/wing_sensitivity.hpp"

using namespace aerotelic;
namespace fs = std::filesystem;

namespace {

int g_pass = 0, g_fail = 0;
void Check(bool ok, const std::string& what) {
	std::printf("%s: %s\n", ok ? "ok  " : "FAIL", what.c_str());
	if (ok) ++g_pass; else ++g_fail;
}
std::string F(const std::string& fmt, double a, double b = 0.0, double c = 0.0, double d = 0.0) {
	char buf[500];
	std::snprintf(buf, sizeof buf, fmt.c_str(), a, b, c, d);
	return buf;
}

// The wing: a trapezoid with a quadratic twist, 2412 root to 0012 tip, on
// a frozen grid (no station refinement, counts fixed).
std::unique_ptr<WingModel> MakeWing(const PlanformSpec& ps) {
	auto w = std::make_unique<WingModel>(ps, "Wing");
	w->AddSection(Airfoil::Naca4("2412"), 0.0);
	w->AddSection(Airfoil::Naca4("0012"), 1.0);
	w->mesh.stations = 9;
	w->mesh.around = 22;
	w->mesh.refine = false;
	return w;
}
const double kTol = 1e30;

PlanformSpec BaseSpec() {
	PlanformSpec ps;
	ps.type = "standard";
	ps.semi_span = 3.0;
	ps.root_chord = 1.0;
	ps.tip_chord = 0.45;
	ps.sweep_angle = 8.0;
	ps.sweep_fraction = 0.25;
	ps.twist_curve.degree = 2;
	ps.twist_curve.poles = Mat::FromRows({{0.0, 1.5}, {0.5, 0.5}, {1.0, -2.0}});
	// No dihedral: with one, the root section's plane tilts with the dihedral
	// curve's slope and the mirror image crosses the half instead of sharing
	// its cap (the application's symmetric wing derives a y = 0 root section
	// for this; that path is not in the AD yet).
	ps.dihedral_curve.degree = 1;
	ps.dihedral_curve.poles = Mat::FromRows({{0.0, 0.0}, {1.0, 0.0}});
	return ps;
}

// The full wing: the half, its mirror image, welded along the root cap by
// the boolean (the cap triangles coincide and are dropped).
struct FullWing { TriMesh half, mirrored, full; MeshBooleanProvenance prov; MeshBooleanStats stats; };
FullWing BuildFull(const TriMesh& half) {
	FullWing w;
	w.half = half;
	w.mirrored = half;
	w.mirrored.Mirror({0.0, 0.0, 0.0}, {0.0, 1.0, 0.0});
	w.full = MeshBoolean(w.half, w.mirrored, MeshBooleanOp::Fuse, &w.stats, {}, nullptr, &w.prov);
	return w;
}

bool WritePolydata(const TriMesh& m, const fs::path& path) {
	std::ofstream f(path);
	if (!f) return false;
	f << "# vtk DataFile Version 3.0\nAerotelic wing for MachLine\nASCII\nDATASET POLYDATA\n";
	f << "POINTS " << m.vertices.size() << " float\n";
	char buf[128];
	for (const Vec3& p : m.vertices) { std::snprintf(buf, sizeof buf, "%.12g %.12g %.12g\n", p.x, p.y, p.z); f << buf; }
	f << "POLYGONS " << m.triangles.size() << " " << 4 * m.triangles.size() << "\n";
	for (const auto& t : m.triangles) f << "3 " << t[0] << " " << t[1] << " " << t[2] << "\n";
	return static_cast<bool>(f);
}

bool WriteInput(const fs::path& path, const std::string& mesh_file, bool adjoint, double alpha_deg, const std::string& result_vtk, const std::string& report) {
	std::ofstream f(path);
	if (!f) return false;
	const double a = alpha_deg * 3.14159265358979323846 / 180.0;
	char buf[256];
	std::snprintf(buf, sizeof buf, "%.12g, 0, %.12g", std::cos(a), std::sin(a));
	f << "{\n  \"flow\": { \"freestream_velocity\": [" << buf << "] },\n";
	f << "  \"geometry\": {\n    \"file\": \"" << mesh_file << "\",\n    \"singularity_order\": \"lower\",\n";
	f << "    \"adjoint_sensitivities\": { \"calc_adjoint\": " << (adjoint ? "true" : "false") << " },\n";
	f << "    \"wake_model\": { \"wake_present\": true, \"append_wake\": true, \"wake_shedding_angle\": 120, \"trefftz_distance\": 20.0, \"N_panels\": 1 },\n";
	f << "    \"reference\": { \"area\": 1.0, \"length\": 1.0, \"CG\": [0, 0, 0] }\n  },\n";
	f << "  \"solver\": { \"formulation\": \"dirichlet-source-free\", \"matrix_solver\": \"GMRES\", \"control_point_offset\": 1.1e-05, \"run_checks\": false },\n";
	f << "  \"post_processing\": { \"pressure_rules\": { \"incompressible\": true } },\n";
	f << "  \"output\": { \"verbose\": true, \"body_file\": \"" << result_vtk << "\", \"report_file\": \"" << report << "\" }\n}\n";
	return static_cast<bool>(f);
}

std::string ReadAll(const fs::path& p) {
	std::ifstream f(p, std::ios::binary);
	std::stringstream ss;
	ss << f.rdbuf();
	return ss.str();
}

// The number after `"key" :` at or after `from` in a JSON text; NaN if absent.
double JsonNumber(const std::string& text, const std::string& key, size_t from = 0) {
	size_t k = text.find("\"" + key + "\"", from);
	if (k == std::string::npos) return std::nan("");
	size_t c = text.find(':', k);
	if (c == std::string::npos) return std::nan("");
	return std::strtod(text.c_str() + c + 1, nullptr);
}

// Runs MachLine in `dir` on input.json; true on its success line. The
// output goes to log_<tag>.txt.
bool RunMachLine(const std::string& exe, const fs::path& dir, const std::string& input, const std::string& tag, double* seconds) {
	const auto t0 = std::chrono::steady_clock::now();
	const std::string cmd = "cd /d \"" + dir.string() + "\" && \"" + exe + "\" " + input + " > log_" + tag + ".txt 2>&1";
	std::system(cmd.c_str());
	if (seconds) *seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	const std::string log = ReadAll(dir / ("log_" + tag + ".txt"));
	return log.find("MachLine exited successfully") != std::string::npos;
}

// The VECTORS array named `name` in MachLine's body VTK (POINT_DATA), the
// first n points.
std::vector<Vec3> ReadPointVectors(const fs::path& vtk, const std::string& name, size_t n, std::string& err) {
	std::ifstream f(vtk);
	std::string line;
	size_t n_points = 0;
	bool in_points = false;
	while (std::getline(f, line)) {
		if (line.rfind("POINT_DATA", 0) == 0) { in_points = true; n_points = std::strtoul(line.c_str() + 10, nullptr, 10); continue; }
		if (line.rfind("CELL_DATA", 0) == 0) { in_points = false; continue; }
		if (!in_points || line.rfind("VECTORS " + name + " ", 0) != 0) continue;
		std::vector<double> vals;
		vals.reserve(3 * n_points);
		while (vals.size() < 3 * n_points && std::getline(f, line)) {
			std::istringstream ss(line);
			double v;
			while (ss >> v) vals.push_back(v);
		}
		if (vals.size() < 3 * n_points) { err = name + ": " + std::to_string(vals.size()) + " of " + std::to_string(3 * n_points) + " values"; return {}; }
		if (n > n_points) { err = name + ": " + std::to_string(n_points) + " points for " + std::to_string(n) + " wanted"; return {}; }
		std::vector<Vec3> out(n);
		for (size_t i = 0; i < n; ++i) out[i] = {vals[3 * i], vals[3 * i + 1], vals[3 * i + 2]};
		return out;
	}
	err = name + " not found in " + vtk.string();
	return {};
}

} // namespace

int main(int argc, char** argv) {
	setvbuf(stdout, nullptr, _IONBF, 0);
	const char* exe_env = std::getenv("AEROTELIC_MACHLINE_ADJOINT");
	const std::string exe = exe_env ? exe_env : "C:\\Users\\Matt\\devel_1\\machline_spike\\MachLine_adjoint\\machline_adj.exe";
	{
		// gfortran's runtime DLLs.
		const char* path = std::getenv("PATH");
		const std::string p = std::string("PATH=C:\\Users\\Matt\\micromamba\\envs\\Kratos\\Library\\bin;") + (path ? path : "");
		_putenv(p.c_str());
	}
	const bool skip_adjoint = argc > 1 && std::string(argv[1]) == "--no-adjoint";   // the geometry half only
	const double alpha = 4.0;

	// The job folder.
	const auto stamp = std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now().time_since_epoch()).count();
	const fs::path dir = fs::temp_directory_path() / ("aerotelic_wing_chain_" + std::to_string(stamp));
	fs::create_directories(dir);
	std::printf("job folder %s\n", dir.string().c_str());

	// ---- 1. the geometry chain at the base design ----
	const PlanformSpec ps = BaseSpec();
	const std::vector<std::string> params = {"semi_span", "root_chord", "tip_chord", "sweep_angle", "twist_curve.poles[1][1]"};
	const std::vector<double> scales = {1.0, 1.0, 1.0, 10.0, 10.0};   // lengths in metres, angles in degrees
	std::unique_ptr<WingModel> wing = MakeWing(ps);
	WingMeshJacobian J = WingMeshSensitivity(*wing, params, kTol);
	std::printf("half wing: %zu vertices, %zu triangles, %d uncovered, value mismatch %.2e\n", J.mesh.vertices.size(), J.mesh.triangles.size(), J.uncovered, J.max_value_mismatch);
	Check(J.uncovered == 0 && J.max_value_mismatch < 1e-9, "half wing: every vertex named by a ring and reproduced by the duals");
	FullWing base = BuildFull(J.mesh);
	std::printf("full wing: %zu vertices, %zu triangles; %d coincident cap pairs, %d intersecting pairs; provenance %d operand, %d seam, %d aliased\n",
		base.full.vertices.size(), base.full.triangles.size(), base.stats.n_coincident_pairs, base.stats.n_pairs_intersecting, base.prov.n_operand, base.prov.n_seam, base.prov.n_aliased);
	Check(base.full.IsClosedManifold() && base.stats.n_coincident_pairs > 0 && base.stats.n_pairs_intersecting == 0, "full wing: the halves weld along the root cap into a closed body with no cut");
	Check(base.prov.n_seam == 0 && base.prov.n_operand == static_cast<int>(base.full.vertices.size()), "full wing: every vertex is an operand's (the welded rim is the half's)");

	// d(full vertices)/dp per parameter: the half's rows, the mirror's rows
	// (y negated), through the boolean's records.
	std::vector<std::vector<Vec3>> d_full(params.size());
	for (size_t k = 0; k < params.size(); ++k) {
		std::vector<Vec3> dm = J.d_vertex[k];
		for (Vec3& v : dm) v.y = -v.y;
		int unknown = 0;
		d_full[k] = MeshBooleanDerivative(base.half, base.mirrored, base.prov, J.d_vertex[k], dm, &unknown);
		if (unknown) std::printf("  note: %s: %d vertices without a formula\n", params[k].c_str(), unknown);
	}
	// Those rows against a central difference of the whole geometry chain
	// (rebuild, mirror, weld), matched by position.
	for (size_t k = 0; k < params.size(); ++k) {
		const double h = 1e-6 * scales[k];
		PlanformSpec plus = ps, minus = ps;
		PerturbPlanformSpec(plus, params[k], h);
		PerturbPlanformSpec(minus, params[k], -h);
		FullWing fp = BuildFull(MakeWing(plus)->BuildMesh(kTol)), fm = BuildFull(MakeWing(minus)->BuildMesh(kTol));
		if (fp.full.vertices.size() != base.full.vertices.size() || fm.full.vertices.size() != base.full.vertices.size()) { Check(false, "geometry chain: " + params[k] + " keeps the vertex count"); continue; }
		// The welded result keeps the table order, so indices correspond.
		double worst = 0.0, scale = 0.0;
		for (size_t i = 0; i < base.full.vertices.size(); ++i) {
			const Vec3 cd = (fp.full.vertices[i] - fm.full.vertices[i]) / (2.0 * h);
			worst = std::max(worst, Length(cd - d_full[k][i]));
			scale = std::max(scale, Length(cd));
		}
		Check(worst <= 1e-6 * std::max(scale, 1.0), F("geometry chain: d(full wing)/d(" + params[k] + ") matches central differences (max |d| %.4g, worst %.2e)", scale, worst));
	}

	// ---- 2. MachLine: the forward solve and the adjoint at the base design ----
	if (!WritePolydata(base.full, dir / "wing.vtk")) { Check(false, "write wing.vtk"); return 1; }
	WriteInput(dir / "input_adjoint.json", "wing.vtk", true, alpha, "result_adjoint.vtk", "report_adjoint.json");
	WriteInput(dir / "input_base.json", "wing.vtk", false, alpha, "result_base.vtk", "report_base.json");
	double seconds = 0.0;
	bool ok = RunMachLine(exe, dir, "input_base.json", "base", &seconds);
	Check(ok, F("MachLine forward solve on the base wing (%.2f s)", seconds));
	if (!ok) { std::printf("RESULT: %d passed, %d failed\n", g_pass, g_fail); return 1; }
	const std::string report_base = ReadAll(dir / "report_base.json");
	const size_t tf = report_base.find("\"total_forces\"");
	const double Cx0 = JsonNumber(report_base, "Cx", tf), Cz0 = JsonNumber(report_base, "Cz", tf);
	std::printf("base: Cx %.8g Cz %.8g (S_ref 1; %zu body vertices)\n", Cx0, Cz0, base.full.vertices.size());

	std::vector<Vec3> dCx, dCz;
	if (!skip_adjoint) {
		std::printf("running the adjoint (dAIC/dX for %zu coordinates; minutes)...\n", 3 * base.full.vertices.size());
		ok = RunMachLine(exe, dir, "input_adjoint.json", "adjoint", &seconds);
		Check(ok, F("MachLine adjoint on the base wing (%.1f s)", seconds));
		if (ok) {
			std::string err;
			dCx = ReadPointVectors(dir / "result_adjoint.vtk", "CFx_sensitivity_adjoint", base.full.vertices.size(), err);
			if (dCx.empty()) std::printf("  %s\n", err.c_str());
			dCz = ReadPointVectors(dir / "result_adjoint.vtk", "CFz_sensitivity_adjoint", base.full.vertices.size(), err);
			if (dCz.empty()) std::printf("  %s\n", err.c_str());
			Check(!dCx.empty() && !dCz.empty(), "adjoint: per-vertex dCFx and dCFz read back for every body vertex");
			const std::string rep = ReadAll(dir / "report_adjoint.json");
			const size_t tfa = rep.find("\"total_forces\"");
			std::printf("adjoint run: Cx %.8g Cz %.8g (forward %.8g %.8g)\n", JsonNumber(rep, "Cx", tfa), JsonNumber(rep, "Cz", tfa), Cx0, Cz0);
		}
	}

	// ---- 3. dCF/dp three ways per parameter ----
	// (a) the reference: two complete solves on the wing REBUILT at p +- h;
	// (b) the DIRECTIONAL difference: two solves on the base mesh moved by
	//     +- h d(vertices)/dp (the AD direction, no rebuild) -- the solver
	//     differenced along the exact geometry derivative, what an optimiser
	//     can do without an adjoint at two solves per parameter;
	// (c) the adjoint chain: sum_i dCF/dx_i . dx_i/dp.
	// Found 2026-12-12: (b) agrees with (a) exactly for the span and the
	// chords (the mesh is linear in them) and to 1e-3 for the twist; (c)
	// agrees with (a) to 0.03-0.15% on the significant derivatives. A first
	// reading at h = 1e-4 "found" (c) 1-5% off and the wake-shedding vertices
	// 2-10% wrong: that was the solver's noise, not the adjoint.
	// The step: MachLine's forward response is not smooth below ~1e-6 of
	// the lift (a 1e-9 jitter of every vertex moved Cz by 9e-7, a 1e-7
	// jitter by 6e-6; wing_chain_noise.py), so a difference needs a lift
	// change well above that: 1e-3 of the length parameters, 1e-2 degree of
	// the angles (vertex motions ~1e-3), where the geometry's own h^2 term
	// is still ~1e-6 relative. A derivative below ~1e-4 of the lift per unit
	// step (the sweep's) is at the noise floor for every difference and is
	// judged against it.
	double seconds_fd = 0.0;
	const double noise_in_cz = 5e-6 * std::fabs(Cz0);   // the forward solver's own scatter, generous
	for (size_t k = 0; k < params.size(); ++k) {
		const double h = 1e-3 * scales[k];
		PlanformSpec plus = ps, minus = ps;
		PerturbPlanformSpec(plus, params[k], h);
		PerturbPlanformSpec(minus, params[k], -h);
		FullWing fp = BuildFull(MakeWing(plus)->BuildMesh(kTol)), fm = BuildFull(MakeWing(minus)->BuildMesh(kTol));
		TriMesh lp = base.full, lm = base.full;   // the base mesh moved along the AD direction
		for (size_t i = 0; i < lp.vertices.size(); ++i) { lp.vertices[i] = lp.vertices[i] + d_full[k][i] * h; lm.vertices[i] = lm.vertices[i] - d_full[k][i] * h; }
		const std::string tag = "p" + std::to_string(k);
		struct Run { const char* name; const TriMesh* mesh; double value_x = 0.0, value_z = 0.0; bool ok = false; };
		Run runs[4] = {{"plus", &fp.full}, {"minus", &fm.full}, {"dirplus", &lp}, {"dirminus", &lm}};
		for (Run& r : runs) {
			const std::string nm = tag + "_" + r.name;
			WritePolydata(*r.mesh, dir / ("wing_" + nm + ".vtk"));
			WriteInput(dir / ("input_" + nm + ".json"), "wing_" + nm + ".vtk", false, alpha, "result_" + nm + ".vtk", "report_" + nm + ".json");
			double s = 0.0;
			r.ok = RunMachLine(exe, dir, "input_" + nm + ".json", nm, &s);
			if (std::string(r.name).rfind("dir", 0) == 0) seconds_fd += s;
			if (!r.ok) continue;
			const std::string rep = ReadAll(dir / ("report_" + nm + ".json"));
			const size_t t = rep.find("\"total_forces\"");
			r.value_x = JsonNumber(rep, "Cx", t);
			r.value_z = JsonNumber(rep, "Cz", t);
		}
		if (!runs[0].ok || !runs[1].ok || !runs[2].ok || !runs[3].ok) { Check(false, params[k] + ": MachLine forward solves at p +- h"); continue; }
		const double fd_Cx = (runs[0].value_x - runs[1].value_x) / (2.0 * h), fd_Cz = (runs[0].value_z - runs[1].value_z) / (2.0 * h);
		const double dir_Cx = (runs[2].value_x - runs[3].value_x) / (2.0 * h), dir_Cz = (runs[2].value_z - runs[3].value_z) / (2.0 * h);
		const double rel_dir_z = std::fabs(dir_Cz - fd_Cz) / std::max(std::fabs(fd_Cz), 1e-3), rel_dir_x = std::fabs(dir_Cx - fd_Cx) / std::max(std::fabs(fd_Cx), 1e-3);
		const double floor_d = noise_in_cz / (2.0 * h);   // what the noise does to a difference at this step
		std::printf("%s: rebuilt difference dCz/dp %.7g dCx/dp %.7g; directional difference %.7g %.7g (rel %.1e %.1e; noise floor %.1e)\n", params[k].c_str(), fd_Cz, fd_Cx, dir_Cz, dir_Cx, rel_dir_z, rel_dir_x, floor_d);
		const bool dir_ok_z = rel_dir_z <= 2e-3 || std::fabs(dir_Cz - fd_Cz) <= floor_d;
		const bool dir_ok_x = rel_dir_x <= 2e-2 || std::fabs(dir_Cx - fd_Cx) <= floor_d;
		Check(dir_ok_z && dir_ok_x, F("directional difference: d(Cz, Cx)/d(" + params[k] + ") along the AD direction matches the rebuilt wing's (relative %.1e, %.1e) or is within the solver's noise", rel_dir_z, rel_dir_x));
		if (dCz.empty()) continue;
		double chain_Cx = 0.0, chain_Cz = 0.0;
		for (size_t i = 0; i < base.full.vertices.size(); ++i) {
			chain_Cx += Dot(dCx[i], d_full[k][i]);
			chain_Cz += Dot(dCz[i], d_full[k][i]);
		}
		const double rel_z = std::fabs(chain_Cz - fd_Cz) / std::max(std::fabs(fd_Cz), 1e-300);
		const double rel_x = std::fabs(chain_Cx - fd_Cx) / std::max(std::fabs(fd_Cx), 1e-300);
		std::printf("%s: adjoint chain dCz/dp %.6g vs %.6g (rel %.2e); dCx/dp %.6g vs %.6g (rel %.2e)\n", params[k].c_str(), chain_Cz, fd_Cz, rel_z, chain_Cx, fd_Cx, rel_x);
		Check(rel_z <= 5e-3 || std::fabs(chain_Cz - fd_Cz) <= floor_d, F("adjoint chain: dCz/d(" + params[k] + ") = %.6g against %.6g (relative %.2e) or within the solver's noise", chain_Cz, fd_Cz, rel_z));
		Check(rel_x <= 2e-2 || std::fabs(chain_Cx - fd_Cx) <= floor_d, F("adjoint chain: dCx/d(" + params[k] + ") = %.6g against %.6g (relative %.2e) or within the solver's noise", chain_Cx, fd_Cx, rel_x));
	}
	std::printf("directional differences: %zu parameters x 2 solves in %.1f s (the adjoint took %.1f s%s)\n", params.size(), seconds_fd, skip_adjoint ? 0.0 : seconds, skip_adjoint ? ", skipped" : "");

	// ---- 4. the third column (step 7, 2026-12-22): the Galerkin code's own adjoint ----
	// The same geometry chain (AD Jacobian, mirror, boolean weld) dotted with
	// galerkin::Adjoint's dCF/dX, against central differences of complete
	// Galerkin solves on the wing rebuilt at p +- h, and against the
	// directional difference along the AD direction. No finite difference
	// anywhere in the chain itself. The wake is the tagged trailing edge
	// (the polyline sampled finely with a tolerance that takes the twisted
	// edge's chord midpoints), the rules frozen to one (uniform_rule) so the
	// differences read a smooth J; the production rules are reported too.
	{
		std::printf("\n--- the Galerkin adjoint through the chain ---\n");
		auto trailing_edges = [&](const WingModel& wm) {
			std::vector<Vec3> te;
			for (int i = 0; i <= 600; ++i) {
				const double eta = i / 600.0;
				Mat p = wm.planform().AirfoilCoordsToXyz(eta, Mat::FromRows({{1.0, 0.0}}));
				te.push_back({p(0, 0), p(0, 1), p(0, 2)});
			}
			std::vector<Vec3> port = te;
			for (Vec3& v : port) v.y = -v.y;
			return std::vector<std::vector<Vec3>>{te, port};
		};
		auto body_of = [&](const TriMesh& mesh, const WingModel& wm) {
			tripanel::Body b;
			b.name = "Wing";
			b.mesh = mesh;
			b.trailing_edges = trailing_edges(wm);
			b.trailing_edge_tolerance = 4e-3;   // the twisted edge's chord midpoints sit ~1e-3 off the curve
			return b;
		};
		auto options_for = [&](bool production) {
			galerkin::Options o;
			o.base.reference_area = 1.0;
			o.base.wake_length = 60.0;
			o.uniform_rule = !production;
			o.far_ratio = production ? 0.2 : 0.0;
			o.blend_width = 0.15;   // the production rules blended across their thresholds (2026-12-23)
			return o;
		};
		const Vec3 stream{std::cos(alpha * 3.14159265358979323846 / 180.0), 0.0, std::sin(alpha * 3.14159265358979323846 / 180.0)};
		for (bool production : {false, true}) {
			const galerkin::Options o = options_for(production);
			galerkin::Result fwd;
			const auto t0 = std::chrono::steady_clock::now();
			galerkin::Sensitivity S = galerkin::Adjoint({body_of(base.full, *wing)}, stream, o, &fwd);
			const double s_adj = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
			std::printf("%s: %d unknowns, %d wake edges, CFz %.6f (wake %.6f), forward %.2f s, adjoint %.2f s (pair loop %.2f, solves %.2f)\n",
				production ? "production rules" : "uniform rule, no far field", fwd.unknowns, fwd.solution.bodies[0].wake_edges, S.values[2], fwd.solution.lift_from_wake.value_or(0.0), S.seconds_forward, s_adj - S.seconds_forward, S.seconds_pair_loop, S.seconds_adjoint_solve);
			if (fwd.solution.bodies[0].wake_edges < 10) { Check(false, "Galerkin chain: the trailing edge sheds a wake"); continue; }
			const int f_drag = static_cast<int>(S.names.size()) - 1;   // "CDi_trefftz", the last
			for (size_t k = 0; k < params.size(); ++k) {
				// (c) the chain.
				double chain_z = 0.0, chain_x = 0.0, chain_d = 0.0;
				for (size_t i = 0; i < base.full.vertices.size(); ++i) { chain_z += Dot(S.d_vertex[2][0][i], d_full[k][i]); chain_x += Dot(S.d_vertex[0][0][i], d_full[k][i]); chain_d += Dot(S.d_vertex[f_drag][0][i], d_full[k][i]); }
				// (a) rebuilt differences, (b) directional differences.
				const double h = 1e-3 * scales[k];
				PlanformSpec plus = ps, minus = ps;
				PerturbPlanformSpec(plus, params[k], h);
				PerturbPlanformSpec(minus, params[k], -h);
				std::unique_ptr<WingModel> wp = MakeWing(plus), wm = MakeWing(minus);
				FullWing fp = BuildFull(wp->BuildMesh(kTol)), fm = BuildFull(wm->BuildMesh(kTol));
				TriMesh lp = base.full, lm = base.full;
				for (size_t i = 0; i < lp.vertices.size(); ++i) { lp.vertices[i] = lp.vertices[i] + d_full[k][i] * h; lm.vertices[i] = lm.vertices[i] - d_full[k][i] * h; }
				const galerkin::Result rp = galerkin::Solve({body_of(fp.full, *wp)}, stream, o), rm = galerkin::Solve({body_of(fm.full, *wm)}, stream, o);
				const galerkin::Result dp = galerkin::Solve({body_of(lp, *wing)}, stream, o), dm = galerkin::Solve({body_of(lm, *wing)}, stream, o);
				const double fd_z = (rp.solution.force_coefficient.z - rm.solution.force_coefficient.z) / (2.0 * h), fd_x = (rp.solution.force_coefficient.x - rm.solution.force_coefficient.x) / (2.0 * h);
				const double dir_z = (dp.solution.force_coefficient.z - dm.solution.force_coefficient.z) / (2.0 * h), dir_x = (dp.solution.force_coefficient.x - dm.solution.force_coefficient.x) / (2.0 * h);
				const double fd_d = (rp.induced_drag_trefftz - rm.induced_drag_trefftz) / (2.0 * h), dir_d = (dp.induced_drag_trefftz - dm.induced_drag_trefftz) / (2.0 * h);
				const double rel_z = std::fabs(chain_z - dir_z) / std::max(std::fabs(dir_z), 1e-4), rel_x = std::fabs(chain_x - dir_x) / std::max(std::fabs(dir_x), 1e-4), rel_d = std::fabs(chain_d - dir_d) / std::max(std::fabs(dir_d), 1e-5);
				std::printf("  %s: dCz/dp chain %.6g, directional %.6g, rebuilt %.6g (rel to directional %.1e); dCx/dp %.6g, %.6g, %.6g (%.1e); dCDi/dp %.6g, %.6g, %.6g (%.1e)\n", params[k].c_str(), chain_z, dir_z, fd_z, rel_z, chain_x, dir_x, fd_x, rel_x, chain_d, dir_d, fd_d, rel_d);
				Check(rel_z < 2e-3 && rel_x < 2e-2 && rel_d < 2e-2, F(std::string("Galerkin chain (") + (production ? "production rules, blended" : "one rule") + "): d(Cz, Cx, CDi)/d(" + params[k] + ") by the adjoint matches the directional difference (relative %.1e, %.1e, %.1e)", rel_z, rel_x, rel_d));
			}
		}
	}

	std::printf("RESULT: %d passed, %d failed\n", g_pass, g_fail);
	return g_fail == 0 ? 0 : 1;
}
