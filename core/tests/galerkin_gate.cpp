// The go/no-go study of the Galerkin panel method (step 5 of the spike
// plan, docs/galerkin_panel_formulation.md): accuracy against unknowns and
// against seconds for the three codes on the same meshes --
//   the constant-panel code (tri_panel.hpp, ~2V unknowns),
//   MachLine (vertex-based linear doublet, ~V unknowns; ue/tools/machline,
//     skipped when the executable is missing or --no-machline is given),
//   the Galerkin code (P2 doublet, ~4V unknowns).
// Cases: icosphere refinements (exact Cp and mu), the application's loft
// sphere, the Hershey-bar wing of ue/Projects/hershey_bar.yaml and
// my_drone's wing (coarse = the project's grid, refined 44 x 70), all built
// tip to tip without a plane so MachLine sees the same mesh. Prints tables;
// no pass/fail (the checks are galerkin_panel_check).
//
//   galerkin_gate [--no-machline] [--levels N] [--no-drone] [--no-hershey] [--adjoint]
//
// --adjoint (step 6): the discrete adjoint's cost on the trapezoid wing
// (12k unknowns) and on my_drone's 44 x 70 half wing, and its per-vertex
// dCFz/dX against MachLine's adjoint-dev branch on the coarse full wing of
// wing_chain_check (418 vertices), when that build is present.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <string>

#include "aerotelic/galerkin_panel.hpp"
#include "aerotelic/project_yaml.hpp"
#include "aerotelic/tri_panel.hpp"
#include "aerotelic/wing_model.hpp"

using namespace aerotelic;
namespace fs = std::filesystem;

namespace {

constexpr double kPi = 3.14159265358979323846;

TriMesh Icosphere(int level) {
	const double t = (1.0 + std::sqrt(5.0)) / 2.0;
	TriMesh m;
	m.vertices = {{-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0}, {0, -1, t}, {0, 1, t}, {0, -1, -t}, {0, 1, -t}, {t, 0, -1}, {t, 0, 1}, {-t, 0, -1}, {-t, 0, 1}};
	for (Vec3& v : m.vertices) v = Normalized(v);
	m.triangles = {{0, 11, 5}, {0, 5, 1}, {0, 1, 7}, {0, 7, 10}, {0, 10, 11}, {1, 5, 9}, {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
		{3, 9, 4}, {3, 4, 2}, {3, 2, 6}, {3, 6, 8}, {3, 8, 9}, {4, 9, 5}, {2, 4, 11}, {6, 2, 10}, {8, 6, 7}, {9, 8, 1}};
	for (int l = 0; l < level; ++l) {
		std::map<std::pair<int, int>, int> mid;
		auto midpoint = [&](int a, int b) {
			const auto key = std::make_pair(std::min(a, b), std::max(a, b));
			auto it = mid.find(key);
			if (it != mid.end()) return it->second;
			const int id = static_cast<int>(m.vertices.size());
			m.vertices.push_back(Normalized((m.vertices[a] + m.vertices[b]) * 0.5));
			mid.emplace(key, id);
			return id;
		};
		std::vector<std::array<int, 3>> next;
		for (const auto& tr : m.triangles) {
			const int ab = midpoint(tr[0], tr[1]), bc = midpoint(tr[1], tr[2]), ca = midpoint(tr[2], tr[0]);
			next.push_back({tr[0], ab, ca});
			next.push_back({tr[1], bc, ab});
			next.push_back({tr[2], ca, bc});
			next.push_back({ab, bc, ca});
		}
		m.triangles.swap(next);
	}
	m.FlipIfInsideOut();
	return m;
}

struct SphereErrors { double cp_max = 0.0, cp_rms = 0.0, mu_max = 0.0, force = 0.0; };
SphereErrors SphereErrorOf(const TriMesh& mesh, const std::vector<double>& cp_per_tri, const std::vector<double>* mu_per_tri, const Vec3& force) {
	SphereErrors e;
	double sum = 0.0, area = 0.0;
	for (size_t t = 0; t < mesh.triangles.size(); ++t) {
		const auto& tr = mesh.triangles[t];
		const Vec3 a = mesh.vertices[tr[0]], b = mesh.vertices[tr[1]], c = mesh.vertices[tr[2]];
		const double A = 0.5 * Length(Cross(b - a, c - a));
		if (!(A > 0.0)) continue;
		const Vec3 centre = (a + b + c) * (1.0 / 3.0);
		const Vec3 n = Normalized(centre);
		const double th = std::acos(std::clamp(n.x, -1.0, 1.0));
		const double exact = 1.0 - 2.25 * std::sin(th) * std::sin(th);
		const double err = std::fabs(cp_per_tri[t] - exact);
		e.cp_max = std::max(e.cp_max, err);
		sum += err * err * A;
		area += A;
		if (mu_per_tri) e.mu_max = std::max(e.mu_max, std::fabs((*mu_per_tri)[t] - 0.5 * centre.x));
	}
	e.cp_rms = std::sqrt(sum / std::max(area, 1e-300));
	e.force = Length(force);
	return e;
}

// ---- MachLine ----

struct MachLineRun {
	bool ok = false;
	double seconds = 0.0;
	Vec3 force;                   // on the reference area given
	std::vector<double> cp;       // per cell
	std::string error;
};

bool WritePolydata(const TriMesh& m, const fs::path& path) {
	std::ofstream f(path);
	if (!f) return false;
	f << "# vtk DataFile Version 3.0\nAerotelic body for MachLine\nASCII\nDATASET POLYDATA\n";
	f << "POINTS " << m.vertices.size() << " float\n";
	char buf[128];
	for (const Vec3& p : m.vertices) { std::snprintf(buf, sizeof buf, "%.12g %.12g %.12g\n", p.x, p.y, p.z); f << buf; }
	f << "POLYGONS " << m.triangles.size() << " " << 4 * m.triangles.size() << "\n";
	for (const auto& t : m.triangles) f << "3 " << t[0] << " " << t[1] << " " << t[2] << "\n";
	return static_cast<bool>(f);
}

std::string ReadAll(const fs::path& p) {
	std::ifstream f(p, std::ios::binary);
	std::stringstream ss;
	ss << f.rdbuf();
	return ss.str();
}

double JsonNumber(const std::string& text, const std::string& key, size_t from = 0) {
	size_t k = text.find("\"" + key + "\"", from);
	if (k == std::string::npos) return std::nan("");
	size_t c = text.find(':', k);
	if (c == std::string::npos) return std::nan("");
	return std::strtod(text.c_str() + c + 1, nullptr);
}

std::vector<double> ReadCellScalars(const fs::path& vtk, const std::string& name, std::string& err) {
	std::ifstream f(vtk);
	std::string line;
	size_t n_cells = 0;
	bool in_cells = false;
	while (std::getline(f, line)) {
		if (line.rfind("CELL_DATA", 0) == 0) { in_cells = true; n_cells = std::strtoul(line.c_str() + 9, nullptr, 10); continue; }
		if (line.rfind("POINT_DATA", 0) == 0) { in_cells = false; continue; }
		if (!in_cells || line.rfind("SCALARS " + name + " ", 0) != 0) continue;
		std::getline(f, line);   // LOOKUP_TABLE
		std::vector<double> vals;
		vals.reserve(n_cells);
		while (vals.size() < n_cells && std::getline(f, line)) {
			std::istringstream ss(line);
			double v;
			while (ss >> v) vals.push_back(v);
		}
		if (vals.size() < n_cells) { err = name + ": " + std::to_string(vals.size()) + " of " + std::to_string(n_cells); return {}; }
		return vals;
	}
	err = name + " not found in " + vtk.string();
	return {};
}

MachLineRun RunMachLine(const std::string& exe, const fs::path& dir, const std::string& tag, const TriMesh& mesh, const Vec3& stream, double area, bool wake) {
	MachLineRun r;
	if (!WritePolydata(mesh, dir / (tag + ".vtk"))) { r.error = "write vtk"; return r; }
	{
		std::ofstream f(dir / ("input_" + tag + ".json"));
		char buf[256];
		std::snprintf(buf, sizeof buf, "%.12g, %.12g, %.12g", stream.x, stream.y, stream.z);
		f << "{\n  \"flow\": { \"freestream_velocity\": [" << buf << "] },\n";
		f << "  \"geometry\": {\n    \"file\": \"" << tag << ".vtk\",\n    \"singularity_order\": \"lower\",\n";
		f << "    \"wake_model\": { \"wake_present\": " << (wake ? "true" : "false") << ", \"append_wake\": true, \"wake_shedding_angle\": 120, \"trefftz_distance\": 20.0, \"N_panels\": 1 },\n";
		f << "    \"reference\": { \"area\": " << area << ", \"length\": 1.0, \"CG\": [0, 0, 0] }\n  },\n";
		f << "  \"solver\": { \"formulation\": \"dirichlet-morino\", \"matrix_solver\": \"GMRES\", \"control_point_offset\": 1.1e-05, \"run_checks\": false },\n";
		f << "  \"post_processing\": { \"pressure_rules\": { \"incompressible\": true } },\n";
		f << "  \"output\": { \"verbose\": true, \"body_file\": \"result_" << tag << ".vtk\", \"report_file\": \"report_" << tag << ".json\" }\n}\n";
	}
	const auto t0 = std::chrono::steady_clock::now();
	const std::string cmd = "cd /d \"" + dir.string() + "\" && \"" + exe + "\" input_" + tag + ".json > log_" + tag + ".txt 2>&1";
	std::system(cmd.c_str());
	r.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	const std::string log = ReadAll(dir / ("log_" + tag + ".txt"));
	if (log.find("MachLine exited successfully") == std::string::npos) { r.error = "MachLine failed (log_" + tag + ".txt)"; return r; }
	const std::string rep = ReadAll(dir / ("report_" + tag + ".json"));
	const size_t tf = rep.find("\"total_forces\"");
	r.force = {JsonNumber(rep, "Cx", tf), JsonNumber(rep, "Cy", tf), JsonNumber(rep, "Cz", tf)};
	r.cp = ReadCellScalars(dir / ("result_" + tag + ".vtk"), "C_p_inc", r.error);
	r.ok = r.cp.size() == mesh.triangles.size();
	if (!r.ok && r.error.empty()) r.error = "Cp count " + std::to_string(r.cp.size()) + " vs " + std::to_string(mesh.triangles.size());
	return r;
}

// The wing entity of a project as a tip-to-tip WingModel.
std::unique_ptr<WingModel> ProjectWing(const std::string& path, const std::string& entity, std::string& note) {
	project_yaml::ProjectFile pf = project_yaml::LoadProjectYaml(path);
	for (const project_yaml::ProjectEntity& e : pf.entities) {
		if (e.type != project_yaml::EntityType::Wing || e.name != entity) continue;
		WingModelSpec spec = std::get<WingModelSpec>(e.model);
		if (!spec.symmetric) { spec.symmetric = true; note = "made symmetric (tip to tip)"; }
		return std::make_unique<WingModel>(spec);
	}
	return nullptr;
}

struct WingCase { std::string name; TriMesh mesh; std::vector<std::vector<Vec3>> te; double area = 0.0; };

WingCase MakeWingCase(const WingModel& w, const std::string& name) {
	WingCase c;
	c.name = name;
	std::vector<std::string> notes;
	NamedMesh aero = w.BuildAeroMesh(0.01, &c.te, &notes);
	c.mesh = aero.mesh;
	c.area = w.planform().PlanformArea();
	for (const std::string& n : notes) std::printf("  note: %s\n", n.c_str());
	return c;
}

// `plane`: the in-house codes solve the y >= 0 half with its image (a mesh
// too large for the dense Galerkin matrix tip to tip); MachLine always
// takes the whole mesh.
void RunWingCase(const WingCase& c, double alpha_deg, const std::string& machline, const fs::path& dir, int tag_index, bool plane = false) {
	const double a = alpha_deg * kPi / 180.0;
	const Vec3 stream{std::cos(a), 0.0, std::sin(a)}, lift{-std::sin(a), 0.0, std::cos(a)}, drag{std::cos(a), 0.0, std::sin(a)};
	tripanel::MeshStats st = tripanel::ComputeMeshStats(c.mesh);
	std::printf("\n%s: %d triangles, %d vertices, median edge %.4f, worst aspect %.1f, closed %d; S_ref %.4f, alpha %.1f%s\n", c.name.c_str(), st.triangles, st.vertices, st.median_edge, st.worst_aspect, (int)st.closed, c.area, alpha_deg, plane ? "; in-house codes on the half with its image" : "");
	std::printf("  %-22s %7s %8s %8s %8s %8s %8s %8s\n", "code", "unkn", "C_L", "C_L wake", "C_D", "Cp min*", "secs", "solve");
	tripanel::Body b;
	b.name = c.name;
	b.mesh = c.mesh;
	b.trailing_edges = c.te;
	b.trailing_edge_tolerance = 1e-5;
	// The suction peak over the well-shaped panels (aspect under 20).
	auto cpmin_of = [](const tripanel::BodyResult& br) {
		double m = 1.0;
		for (size_t t = 0; t < br.panels.size(); ++t) {
			const auto& p = br.panels[t];
			if (!(p.area > 0.0)) continue;
			const auto& tr = br.mesh.triangles[t];
			const double longest = std::max({Distance(br.mesh.vertices[tr[0]], br.mesh.vertices[tr[1]]), Distance(br.mesh.vertices[tr[1]], br.mesh.vertices[tr[2]]), Distance(br.mesh.vertices[tr[2]], br.mesh.vertices[tr[0]])});
			if (longest * longest / (2.0 * p.area) > 20.0) continue;
			m = std::min(m, p.cp);
		}
		return m;
	};
	try {
		tripanel::Options o;
		o.reference_area = c.area;
		if (plane) o.symmetry_y = 0.0;
		const auto t0 = std::chrono::steady_clock::now();
		tripanel::Solution s = tripanel::Solve({b}, stream, o);
		const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
		std::printf("  %-22s %7d %8.4f %8.4f %8.4f %8.3f %8.2f %8.2f\n", "constant panels", s.unknowns, Dot(s.force_coefficient, lift), s.lift_from_wake.value_or(0.0), Dot(s.force_coefficient, drag), cpmin_of(s.bodies[0]), secs, s.seconds_solve);
	} catch (const std::exception& e) {
		std::printf("  constant panels: %s\n", e.what());
	}
	try {
		galerkin::Options o;
		o.base.reference_area = c.area;
		if (plane) o.base.symmetry_y = 0.0;
		const auto t0 = std::chrono::steady_clock::now();
		galerkin::Result r = galerkin::Solve({b}, stream, o);
		const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
		const tripanel::Solution& s = r.solution;
		std::printf("  %-22s %7d %8.4f %8.4f %8.4f %8.3f %8.2f %8.2f   (%s%s; influence %.2f; pairs self %lld near %lld mid %lld far %lld)\n", "Galerkin P2/P1", r.unknowns, Dot(s.force_coefficient, lift), s.lift_from_wake.value_or(0.0), Dot(s.force_coefficient, drag), cpmin_of(s.bodies[0]), secs, r.seconds_solve,
			s.direct ? "LU" : "GMRES", s.direct ? "" : (" " + std::to_string(s.iterations) + " it").c_str(), r.seconds_influence, r.pairs_self, r.pairs_near, r.pairs_mid, r.pairs_far);
		for (const std::string& n : s.notes) std::printf("    note: %s\n", n.c_str());
	} catch (const std::exception& e) {
		std::printf("  Galerkin: %s\n", e.what());
	}
	if (!machline.empty()) {
		MachLineRun m = RunMachLine(machline, dir, "wing" + std::to_string(tag_index), c.mesh, stream, c.area, true);
		if (m.ok) {
			double cpmin = 1.0;
			for (double v : m.cp) cpmin = std::min(cpmin, v);
			std::printf("  %-22s %7zu %8.4f %8s %8.4f %8.3f %8.2f\n", "MachLine (vertex P1)", c.mesh.vertices.size(), Dot(m.force, lift), "-", Dot(m.force, drag), cpmin, m.seconds);
		} else {
			std::printf("  MachLine: %s\n", m.error.c_str());
		}
	}
}

} // namespace

namespace {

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
		if (vals.size() < 3 * n_points || n > n_points) { err = name + ": " + std::to_string(vals.size()) + " values for " + std::to_string(n_points) + " points"; return {}; }
		std::vector<Vec3> out(n);
		for (size_t i = 0; i < n; ++i) out[i] = {vals[3 * i], vals[3 * i + 1], vals[3 * i + 2]};
		return out;
	}
	err = name + " not found in " + vtk.string();
	return {};
}

std::vector<Vec3> TrailingEdgePolylineOf(const WingModel& w, int n) {
	std::vector<Vec3> out;
	for (int i = 0; i <= n; ++i) {
		const double eta = static_cast<double>(i) / n;
		Mat p = w.planform().AirfoilCoordsToXyz(eta, Mat::FromRows({{1.0, 0.0}}));
		out.push_back({p(0, 0), p(0, 1), p(0, 2)});
	}
	return out;
}

// The adjoint's cost on a case, and the derivatives' size.
void AdjointTiming(const char* name, const tripanel::Body& body, const Vec3& stream, const galerkin::Options& o) {
	galerkin::Result fwd;
	const auto t0 = std::chrono::steady_clock::now();
	galerkin::Sensitivity S = galerkin::Adjoint({body}, stream, o, &fwd);
	const double total = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	double max_d = 0.0;
	for (const Vec3& g : S.d_vertex[2][0]) max_d = std::max(max_d, Length(g));
	std::printf("\n%s: %d unknowns, %s; forward %.1f s (influence %.1f, solve %.1f); adjoint: loads %.2f s, %zu transposed solves %.1f s (%d it), pair loop %.1f s; total %.1f s = %.1f forward solves; %zu functionals; max |dCFz/dx| %.3g\n",
		name, fwd.unknowns, fwd.solution.direct ? "LU" : "GMRES", S.seconds_forward, fwd.seconds_influence, fwd.seconds_solve, S.seconds_post, S.names.size(), S.seconds_adjoint_solve, S.adjoint_iterations, S.seconds_pair_loop,
		total, total / std::max(S.seconds_forward, 1e-9), S.names.size(), max_d);
	for (size_t f = 0; f < S.names.size(); ++f) std::printf("  %-8s %+.6f\n", S.names[f].c_str(), S.values[f]);
}

} // namespace

int main(int argc, char** argv) {
	setvbuf(stdout, nullptr, _IONBF, 0);
	bool use_machline = true, drone = true, hershey = true, sphere = true, adjoint = false;
	int levels = 4;
	for (int i = 1; i < argc; ++i) {
		const std::string a = argv[i];
		if (a == "--no-machline") use_machline = false;
		else if (a == "--no-sphere") sphere = false;
		else if (a == "--adjoint") { adjoint = true; sphere = false; hershey = false; drone = false; }
		else if (a == "--no-drone") drone = false;
		else if (a == "--no-hershey") hershey = false;
		else if (a == "--levels" && i + 1 < argc) levels = std::atoi(argv[++i]);
	}
	std::string machline;
	if (use_machline) {
		const char* env = std::getenv("AEROTELIC_MACHLINE");
		machline = env ? env : "C:\\Users\\Matt\\devel_1\\aerotelic\\ue\\tools\\machline\\machline.exe";
		if (!fs::exists(machline)) { std::printf("MachLine not found at %s: skipped\n", machline.c_str()); machline.clear(); }
		else {
			const char* path = std::getenv("PATH");
			const std::string p = std::string("PATH=C:\\Users\\Matt\\devel_1\\aerotelic\\ue\\tools\\machline;C:\\Users\\Matt\\micromamba\\envs\\Kratos\\Library\\bin;") + (path ? path : "");
			_putenv(p.c_str());
		}
	}
	const auto stamp = std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now().time_since_epoch()).count();
	const fs::path dir = fs::temp_directory_path() / ("aerotelic_galerkin_gate_" + std::to_string(stamp));
	fs::create_directories(dir);
	std::printf("job folder %s\n", dir.string().c_str());

	// ---- 1. the sphere ----
	std::printf("\nSPHERE (unit, V along x): Cp against 1 - 9/4 sin^2 theta at the centroids, mu against x/2\n");
	std::printf("  %-14s %-22s %6s %6s %9s %9s %9s %8s %8s %8s\n", "mesh", "code", "tris", "unkn", "Cp max", "Cp rms", "mu max", "|C_F|", "secs", "solve");
	auto sphere_row = [&](const std::string& mesh_name, const TriMesh& mesh) {
		{
			tripanel::Body b; b.name = "sphere"; b.mesh = mesh;
			tripanel::Options o; o.reference_area = kPi;
			const auto t0 = std::chrono::steady_clock::now();
			tripanel::Solution s = tripanel::Solve({b}, {1.0, 0.0, 0.0}, o);
			const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
			std::vector<double> cp, mu;
			for (const auto& p : s.bodies[0].panels) { cp.push_back(p.cp); mu.push_back(p.mu); }
			const SphereErrors e = SphereErrorOf(mesh, cp, &mu, s.force_coefficient);
			std::printf("  %-14s %-22s %6zu %6d %9.5f %9.5f %9.5f %8.1e %8.2f %8.2f\n", mesh_name.c_str(), "constant panels", mesh.triangles.size(), s.unknowns, e.cp_max, e.cp_rms, e.mu_max, e.force, secs, s.seconds_solve);
		}
		for (galerkin::SourceMode mode : {galerkin::SourceMode::VertexLinear, galerkin::SourceMode::FacetConstant}) {
			tripanel::Body b; b.name = "sphere"; b.mesh = mesh;
			galerkin::Options o; o.base.reference_area = kPi; o.source = mode;
			const auto t0 = std::chrono::steady_clock::now();
			galerkin::Result r = galerkin::Solve({b}, {1.0, 0.0, 0.0}, o);
			const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
			std::vector<double> cp, mu;
			for (const auto& p : r.solution.bodies[0].panels) { cp.push_back(p.cp); mu.push_back(p.mu); }
			const SphereErrors e = SphereErrorOf(mesh, cp, &mu, r.solution.force_coefficient);
			std::printf("  %-14s %-22s %6zu %6d %9.5f %9.5f %9.5f %8.1e %8.2f %8.2f   (%s; influence %.2f)\n", mesh_name.c_str(), mode == galerkin::SourceMode::VertexLinear ? "Galerkin P2/P1" : "Galerkin P2/P0", mesh.triangles.size(), r.unknowns, e.cp_max, e.cp_rms, e.mu_max, e.force, secs, r.seconds_solve, r.solution.direct ? "LU" : "GMRES", r.seconds_influence);
		}
		if (!machline.empty()) {
			MachLineRun m = RunMachLine(machline, dir, "sphere_" + mesh_name, mesh, {1.0, 0.0, 0.0}, kPi, false);
			if (m.ok) {
				const SphereErrors e = SphereErrorOf(mesh, m.cp, nullptr, m.force);
				std::printf("  %-14s %-22s %6zu %6zu %9.5f %9.5f %9s %8.1e %8.2f\n", mesh_name.c_str(), "MachLine (vertex P1)", mesh.triangles.size(), mesh.vertices.size(), e.cp_max, e.cp_rms, "-", e.force, m.seconds);
			} else {
				std::printf("  %-14s MachLine: %s\n", mesh_name.c_str(), m.error.c_str());
			}
		}
	};
	if (sphere) {
		for (int level = 1; level <= levels; ++level) sphere_row("ico" + std::to_string(level), Icosphere(level));
		sphere_row("loft0.004", EllipsoidMesh(1.0, 1.0, 1.0, 0.004));
		sphere_row("loft0.001", EllipsoidMesh(1.0, 1.0, 1.0, 0.001));
	}

	// ---- 2. the Hershey bar ----
	if (hershey) {
		std::string note;
		std::unique_ptr<WingModel> w = ProjectWing("C:\\Users\\Matt\\devel_1\\aerotelic\\ue\\Projects\\hershey_bar.yaml", "Wing 1", note);
		if (!w) std::printf("\nhershey_bar.yaml: no wing entity 'Wing 1'\n");
		else {
			if (!note.empty()) std::printf("\nhershey_bar.yaml: %s\n", note.c_str());
			w->mesh.refine = false;
			RunWingCase(MakeWingCase(*w, "Hershey bar AR 20 (project grid)"), 4.0, machline, dir, 1);
		}
	}

	// ---- 3. my_drone's wing ----
	if (drone) {
		std::string note;
		std::unique_ptr<WingModel> w = ProjectWing("C:\\Users\\Matt\\devel_1\\aerotelic\\ue\\Projects\\my_drone.yaml", "Wing", note);
		if (!w) std::printf("\nmy_drone.yaml: no wing entity 'Wing'\n");
		else {
			if (!note.empty()) std::printf("\nmy_drone.yaml: %s\n", note.c_str());
			w->mesh.refine = false;
			std::printf("\nmy_drone wing: project grid stations %d around %d\n", w->mesh.stations, w->mesh.around);
			RunWingCase(MakeWingCase(*w, "my_drone wing (project grid)"), 4.0, machline, dir, 2);
			w->mesh.stations = 44; w->mesh.around = 70;
			RunWingCase(MakeWingCase(*w, "my_drone wing (44 x 70)"), 4.0, machline, dir, 3, true);
		}
	}

	// ---- 4. the adjoint (step 6) ----
	if (adjoint) {
		std::printf("\nADJOINT: cost and a comparison with MachLine's adjoint-dev\n");
		const double a4 = 4.0 * kPi / 180.0;
		const Vec3 stream{std::cos(a4), 0.0, std::sin(a4)};
		// (a) the trapezoid wing of the checks, 20 x 48 tip to tip.
		{
			PlanformSpec ps;
			WingModel w0(ps, "Wing");
			w0.AddSection(Airfoil::Naca4("0012"), 0.0);
			w0.AddSection(Airfoil::Naca4("0012"), 1.0);
			w0.mesh.stations = 20; w0.mesh.around = 48; w0.mesh.refine = false;
			WingModelSpec spec = w0.Serialize();
			spec.symmetric = true;
			WingModel w(spec);
			w.mesh = w0.mesh;
			tripanel::Body body;
			body.name = "Wing";
			body.mesh = w.BuildMeshes(0.01)[0].mesh;
			std::vector<Vec3> te = TrailingEdgePolylineOf(w0, 400), te_port = te;
			for (Vec3& p : te_port) p.y = -p.y;
			body.trailing_edges = {te, te_port};
			body.trailing_edge_tolerance = 1e-5;
			galerkin::Options o;
			o.base.reference_area = w.planform().PlanformArea();
			AdjointTiming("trapezoid wing 20 x 48, tip to tip", body, stream, o);
		}
		// (b) my_drone's 44 x 70 wing as the half with its image.
		if (fs::exists("C:\\Users\\Matt\\devel_1\\aerotelic\\ue\\Projects\\my_drone.yaml")) {
			std::string note;
			std::unique_ptr<WingModel> w = ProjectWing("C:\\Users\\Matt\\devel_1\\aerotelic\\ue\\Projects\\my_drone.yaml", "Wing", note);
			if (w) {
				w->mesh.refine = false;
				w->mesh.stations = 44; w->mesh.around = 70;
				WingCase c = MakeWingCase(*w, "my_drone wing (44 x 70)");
				tripanel::Body body;
				body.name = c.name;
				body.mesh = c.mesh;
				body.trailing_edges = c.te;
				body.trailing_edge_tolerance = 1e-5;
				galerkin::Options o;
				o.base.reference_area = c.area;
				o.base.symmetry_y = 0.0;
				AdjointTiming("my_drone wing 44 x 70, half with its image", body, stream, o);
			}
		}
		// (c) against MachLine's adjoint-dev on the coarse full wing of wing_chain_check.
		{
			const char* env = std::getenv("AEROTELIC_MACHLINE_ADJOINT");
			const std::string adj_exe = env ? env : "C:\\Users\\Matt\\devel_1\\machline_spike\\MachLine_adjoint\\machline_adj.exe";
			if (!fs::exists(adj_exe)) std::printf("\nMachLine adjoint-dev not found at %s: comparison skipped\n", adj_exe.c_str());
			else {
				PlanformSpec ps;
				ps.type = "standard"; ps.semi_span = 3.0; ps.root_chord = 1.0; ps.tip_chord = 0.45; ps.sweep_angle = 8.0; ps.sweep_fraction = 0.25;
				ps.twist_curve.degree = 2;
				ps.twist_curve.poles = Mat::FromRows({{0.0, 1.5}, {0.5, 0.5}, {1.0, -2.0}});
				ps.dihedral_curve.degree = 1;
				ps.dihedral_curve.poles = Mat::FromRows({{0.0, 0.0}, {1.0, 0.0}});
				WingModel w0(ps, "Wing");
				w0.AddSection(Airfoil::Naca4("2412"), 0.0);
				w0.AddSection(Airfoil::Naca4("0012"), 1.0);
				w0.mesh.stations = 9; w0.mesh.around = 22; w0.mesh.refine = false;
				WingModelSpec spec = w0.Serialize();
				spec.symmetric = true;
				WingModel w(spec);
				w.mesh = w0.mesh;
				// The aero copy's trailing-edge polylines pass through the mesh's own
				// vertices: a sampled polyline misses a twisted wing's curved
				// trailing edge by a millimetre and matches no edge.
				const WingCase c = MakeWingCase(w, "coarse full wing");
				tripanel::Body body;
				body.name = "Wing";
				body.mesh = c.mesh;
				body.trailing_edges = c.te;
				body.trailing_edge_tolerance = 1e-5;
				galerkin::Options o;
				o.base.reference_area = 1.0;   // MachLine's "area": 1
				galerkin::Result fwd;
				galerkin::Sensitivity S = galerkin::Adjoint({body}, stream, o, &fwd);
				const TriMesh& m = fwd.solution.bodies[0].mesh;
				std::printf("\ncoarse full wing: %zu vertices, %zu triangles, %d unknowns, %d wake edges; Galerkin CFz %.5f, wake lift %.5f (adjoint %.1f s)\n", m.vertices.size(), m.triangles.size(), fwd.unknowns, fwd.solution.bodies[0].wake_edges, S.values[2], fwd.solution.lift_from_wake.value_or(0.0), S.seconds_post + S.seconds_adjoint_solve + S.seconds_pair_loop);
				// MachLine on the same mesh (its own wake, dirichlet-source-free: the adjoint's requirement).
				WritePolydata(m, dir / "adjwing.vtk");
				{
					std::ofstream f(dir / "input_adjwing.json");
					char buf[256];
					std::snprintf(buf, sizeof buf, "%.12g, 0, %.12g", stream.x, stream.z);
					f << "{\n  \"flow\": { \"freestream_velocity\": [" << buf << "] },\n";
					f << "  \"geometry\": {\n    \"file\": \"adjwing.vtk\",\n    \"singularity_order\": \"lower\",\n";
					f << "    \"adjoint_sensitivities\": { \"calc_adjoint\": true },\n";
					f << "    \"wake_model\": { \"wake_present\": true, \"append_wake\": true, \"wake_shedding_angle\": 120, \"trefftz_distance\": 20.0, \"N_panels\": 1 },\n";
					f << "    \"reference\": { \"area\": 1.0, \"length\": 1.0, \"CG\": [0, 0, 0] }\n  },\n";
					f << "  \"solver\": { \"formulation\": \"dirichlet-source-free\", \"matrix_solver\": \"GMRES\", \"control_point_offset\": 1.1e-05, \"run_checks\": false },\n";
					f << "  \"post_processing\": { \"pressure_rules\": { \"incompressible\": true } },\n";
					f << "  \"output\": { \"verbose\": true, \"body_file\": \"result_adjwing.vtk\", \"report_file\": \"report_adjwing.json\" }\n}\n";
				}
				const auto t0 = std::chrono::steady_clock::now();
				const std::string cmd = "cd /d \"" + dir.string() + "\" && \"" + adj_exe + "\" input_adjwing.json > log_adjwing.txt 2>&1";
				std::system(cmd.c_str());
				const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
				const std::string log = ReadAll(dir / "log_adjwing.txt");
				if (log.find("MachLine exited successfully") == std::string::npos) std::printf("MachLine adjoint failed (log_adjwing.txt in %s)\n", dir.string().c_str());
				else {
					const std::string rep = ReadAll(dir / "report_adjwing.json");
					const size_t tf = rep.find("\"total_forces\"");
					const double Cz = JsonNumber(rep, "Cz", tf);
					std::string err;
					std::vector<Vec3> dCz = ReadPointVectors(dir / "result_adjwing.vtk", "CFz_sensitivity_adjoint", m.vertices.size(), err);
					if (dCz.empty()) std::printf("MachLine adjoint: %s\n", err.c_str());
					else {
						double ss_ours = 0.0, ss_theirs = 0.0, ss_diff = 0.0, dot = 0.0;
						for (size_t v = 0; v < m.vertices.size(); ++v) {
							const Vec3& a = S.d_vertex[2][0][v];
							const Vec3& b = dCz[v];
							ss_ours += LengthSq(a); ss_theirs += LengthSq(b); ss_diff += LengthSq(a - b); dot += Dot(a, b);
						}
						std::printf("MachLine adjoint-dev: Cz %.5f, %.1f s; per-vertex dCFz/dx: rms Galerkin %.4g, MachLine %.4g, rms difference %.4g (%.1f%% of MachLine's), correlation %.4f\n",
							Cz, secs, std::sqrt(ss_ours / m.vertices.size()), std::sqrt(ss_theirs / m.vertices.size()), std::sqrt(ss_diff / m.vertices.size()), 100.0 * std::sqrt(ss_diff / ss_theirs), dot / std::sqrt(ss_ours * ss_theirs));
						// The derivative summed over the vertices of each spanwise band (a crude dCz/d(span) comparison).
						double dz_ours = 0.0, dz_theirs = 0.0;
						for (size_t v = 0; v < m.vertices.size(); ++v) { dz_ours += S.d_vertex[2][0][v].z; dz_theirs += dCz[v].z; }
						std::printf("  sum over vertices of dCFz/dz (a rigid lift of the whole wing: both should be ~0): %.3g vs %.3g\n", dz_ours, dz_theirs);
					}
				}
			}
		}
	}
	return 0;
}
