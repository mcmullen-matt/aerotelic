// Scratch probe for the Galerkin panel method on a lifting wing: where the
// pressures blow up, how the circulation compares with the constant-panel
// code, and which ingredient moves the answer.
//   galerkin_probe [--half] [--alpha A] [--p0src] [--subdiv k] [--nofar] [--nowake] [--stations N] [--around N]
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>

#include <memory>

#include "aerotelic/galerkin_panel.hpp"
#include "aerotelic/project_yaml.hpp"
#include "aerotelic/tri_panel.hpp"
#include "aerotelic/wing_model.hpp"
#include "aerotelic/wing_sensitivity.hpp"

using namespace aerotelic;

namespace {
constexpr double kPi = 3.14159265358979323846;
std::vector<Vec3> TrailingEdgePolyline(const WingModel& w, double eta0, double eta1, int n) {
	std::vector<Vec3> out;
	for (int i = 0; i <= n; ++i) {
		const double eta = eta0 + (eta1 - eta0) * i / n;
		Mat p = w.planform().AirfoilCoordsToXyz(eta, Mat::FromRows({{1.0, 0.0}}));
		out.push_back({p(0, 0), p(0, 1), p(0, 2)});
	}
	return out;
}
}

int main(int argc, char** argv) {
	setvbuf(stdout, nullptr, _IONBF, 0);
	bool half = false, p0src = false, nofar = false, precond_sweep = false;
	std::string project, entity = "Wing", dparam = "root_chord";
	double probe_tol = 1e-3, probe_h = 1e-4, crease_deg = -1.0;
	bool uniform_rule = false, scan = false, noplane = false;
	const Vec3 vinf0{std::cos(4.0 * kPi / 180.0), 0.0, std::sin(4.0 * kPi / 180.0)};
	double alpha_deg = 4.0, wake_length = 0.0, near_radii = 6.0, mid_radii = 20.0;
	int subdiv = 1, stations = 20, around = 48;
	std::string naca = "0012";
	double ellipsoid[3] = {0.0, 0.0, 0.0};
	for (int i = 1; i < argc; ++i) {
		const std::string a = argv[i];
		if (a == "--half") half = true;
		else if (a == "--precond") precond_sweep = true;
		else if (a == "--project" && i + 1 < argc) project = argv[++i];
		else if (a == "--entity" && i + 1 < argc) entity = argv[++i];
		else if (a == "--dparam" && i + 1 < argc) dparam = argv[++i];
		else if (a == "--tol" && i + 1 < argc) probe_tol = std::atof(argv[++i]);
		else if (a == "--h" && i + 1 < argc) probe_h = std::atof(argv[++i]);
		else if (a == "--crease" && i + 1 < argc) crease_deg = std::atof(argv[++i]);
		else if (a == "--uniform") uniform_rule = true;
		else if (a == "--scan") scan = true;
		else if (a == "--noplane") noplane = true;
		else if (a == "--naca" && i + 1 < argc) naca = argv[++i];
		else if (a == "--ellipsoid" && i + 3 < argc) { ellipsoid[0] = std::atof(argv[++i]); ellipsoid[1] = std::atof(argv[++i]); ellipsoid[2] = std::atof(argv[++i]); }
		else if (a == "--p0src") p0src = true;
		else if (a == "--nofar") nofar = true;
		else if (a == "--wake" && i + 1 < argc) wake_length = std::atof(argv[++i]);
		else if (a == "--near" && i + 1 < argc) near_radii = std::atof(argv[++i]);
		else if (a == "--mid" && i + 1 < argc) mid_radii = std::atof(argv[++i]);
		else if (a == "--alpha" && i + 1 < argc) alpha_deg = std::atof(argv[++i]);
		else if (a == "--subdiv" && i + 1 < argc) subdiv = std::atoi(argv[++i]);
		else if (a == "--stations" && i + 1 < argc) stations = std::atoi(argv[++i]);
		else if (a == "--around" && i + 1 < argc) around = std::atoi(argv[++i]);
	}
	// A project's wing through the aero-copy chain (WingAeroMeshSensitivity
	// + the adjoint with the plane on, references fixed) against central
	// differences of complete rebuilds: the AerotelicGradient commandlet's
	// chain without the application.
	if (!project.empty()) {
		project_yaml::ProjectFile pf = project_yaml::LoadProjectYaml(project);
		std::unique_ptr<WingModel> wing;
		MeshSpec mesh_spec;
		WingModelSpec spec;
		for (const project_yaml::ProjectEntity& e : pf.entities) {
			if (e.type != project_yaml::EntityType::Wing || e.name != entity) continue;
			spec = std::get<WingModelSpec>(e.model);
			mesh_spec = e.mesh;
		}
		if (noplane) spec.symmetric = true;   // tip to tip, no plane: the image's part in a jump shows by its absence
		auto make = [&](const WingModelSpec& s) { auto w = std::make_unique<WingModel>(s); w->mesh = mesh_spec; return w; };
		wing = make(spec);
		const double tol = probe_tol;
		std::vector<std::vector<Vec3>> te;
		WingMeshJacobian J = WingAeroMeshSensitivity(*wing, {dparam}, tol, &te);
		std::printf("%s / %s: aero copy %zu vertices, %zu triangles, %d uncovered, mismatch %.1e, %zu TE polylines; d/d(%s)\n", project.c_str(), entity.c_str(), J.mesh.vertices.size(), J.mesh.triangles.size(), J.uncovered, J.max_value_mismatch, te.size(), dparam.c_str());
		for (const std::string& n : J.notes) std::printf("  note: %s\n", n.c_str());
		auto body_of = [&](const TriMesh& m, const std::vector<std::vector<Vec3>>& lines) {
			tripanel::Body b; b.name = entity; b.mesh = m; b.trailing_edges = lines;
			Box3 box; for (const Vec3& v : m.vertices) box.Add(v);
			b.trailing_edge_tolerance = 1e-6 * box.Diagonal();
			return b;
		};
		galerkin::Options go;
		go.base.symmetry_y = 0.0;
		go.base.reference_area = wing->planform().PlanformArea();
		go.base.wake_length = wake_length > 0.0 ? wake_length : 20.0 * wing->planform().RootChord();
		if (crease_deg >= 0.0) go.crease_angle_deg = crease_deg;
		if (noplane) go.base.symmetry_y.reset();
		if (uniform_rule) { go.uniform_rule = true; go.far_ratio = 0.0; }
		galerkin::Result fwd;
		galerkin::Sensitivity S = galerkin::Adjoint({body_of(J.mesh, te)}, vinf0, go, &fwd);
		std::printf("  forward: %d unknowns, CFz %.6f (wake %.6f), CDi %.6f; adjoint %.1f s\n", fwd.unknowns, S.values[2], fwd.solution.lift_from_wake.value_or(0.0), fwd.induced_drag_trefftz, S.seconds_adjoint_solve + S.seconds_pair_loop);
		for (const std::string& n : fwd.solution.notes) std::printf("  note: %s\n", n.c_str());
		const double h = probe_h;
		WingModelSpec sp = spec, sm = spec;
		PerturbPlanformSpec(sp.planform, dparam, h);
		PerturbPlanformSpec(sm.planform, dparam, -h);
		std::vector<std::vector<Vec3>> tep, tem;
		AeroLoftInfo ip, im;
		std::unique_ptr<WingModel> wp = make(sp), wm = make(sm);
		const TriMesh mp = wp->BuildAeroMesh(tol, &tep, nullptr, 0.05, &ip).mesh, mm = wm->BuildAeroMesh(tol, &tem, nullptr, 0.05, &im).mesh;
		std::printf("  rebuilt at +-%.2g: %zu / %zu vertices\n", h, mp.vertices.size(), mm.vertices.size());
		// The geometry rows against the rebuilt meshes.
		if (mp.vertices.size() == J.mesh.vertices.size() && mm.vertices.size() == J.mesh.vertices.size()) {
			double worst = 0.0, scale = 0.0;
			for (size_t i = 0; i < J.mesh.vertices.size(); ++i) {
				const Vec3 cd = (mp.vertices[i] - mm.vertices[i]) * (1.0 / (2.0 * h));
				worst = std::max(worst, Length(cd - J.d_vertex[0][i]));
				scale = std::max(scale, Length(cd));
			}
			std::printf("  geometry rows vs rebuilt differences: worst %.2e of %.3g\n", worst, scale);
		}
		if (scan) {
			// Where does J jump? The forward along the parameter, with the
			// discrete decisions that could flip.
			std::printf("  scan of d(%s): delta, CFz, CL_wake, unknowns, cloned v/e, wake edges, pairs self/near/mid/far, capped, notes\n", dparam.c_str());
			for (double d : {-1e-3, -5e-4, -2e-4, -1e-4, -5e-5, 0.0, 5e-5, 1e-4, 2e-4, 5e-4, 1e-3}) {
				WingModelSpec sd = spec;
				PerturbPlanformSpec(sd.planform, dparam, d);
				std::vector<std::vector<Vec3>> ted;
				AeroLoftInfo id;
				std::unique_ptr<WingModel> wd = make(sd);
				const TriMesh md = wd->BuildAeroMesh(tol, &ted, nullptr, 0.05, &id).mesh;
				const galerkin::Result rd = galerkin::Solve({body_of(md, ted)}, vinf0, go);
				const tripanel::BodyResult& br = rd.solution.bodies[0];
				std::printf("  %+9.1e  %.9f  %.9f  %d  %d/%d  %d  %d/%d/%d/%d  %d  %zu\n", d, rd.solution.force_coefficient.z, rd.solution.lift_from_wake.value_or(0.0), rd.unknowns,
					rd.dofs[0].cloned_vertices, rd.dofs[0].cloned_edges, br.wake_edges, rd.pairs_self, rd.pairs_near, rd.pairs_mid, rd.pairs_far, br.capped_panels, rd.solution.notes.size());
				// Which panels moved most since the previous point of the scan.
				static galerkin::Result prev;
				static double prev_d = 0.0;
				if (!prev.solution.bodies.empty() && prev.solution.bodies[0].panels.size() == br.panels.size()) {
					struct Mv { double dcp; size_t t; };
					std::vector<Mv> mv;
					double sum_force = 0.0;
					for (size_t t = 0; t < br.panels.size(); ++t) {
						const double dcp = br.panels[t].cp - prev.solution.bodies[0].panels[t].cp;
						mv.push_back({dcp, t});
						sum_force += std::fabs(dcp) * br.panels[t].area;
					}
					std::sort(mv.begin(), mv.end(), [](const Mv& a, const Mv& b) { return std::fabs(a.dcp) > std::fabs(b.dcp); });
					std::printf("      vs %+9.1e: sum |dCp| A = %.3e; top:", prev_d, sum_force);
					for (int k = 0; k < 4 && k < (int)mv.size(); ++k) { const auto& P = br.panels[mv[k].t]; std::printf("  dCp %+.3f at (%.3f, %.3f, %.4f) A %.1e", mv[k].dcp, P.centre.x, P.centre.y, P.centre.z, P.area); }
					std::printf("\n");
				}
				prev = rd;
				prev_d = d;
			}
		}
		const galerkin::Result rp = galerkin::Solve({body_of(mp, tep)}, vinf0, go), rm = galerkin::Solve({body_of(mm, tem)}, vinf0, go);
		for (size_t f = 0; f < S.names.size(); ++f) {
			auto value = [&](const galerkin::Result& r) {
				if (f < 3) return r.solution.force_coefficient[static_cast<int>(f)];
				if (f < 6) return r.solution.moment_coefficient[static_cast<int>(f - 3)];
				if (f == 6) return r.solution.lift_from_wake.value_or(0.0);
				return r.induced_drag_trefftz;
			};
			const double fd = (value(rp) - value(rm)) / (2.0 * h);
			double adj = 0.0;
			for (size_t i = 0; i < J.mesh.vertices.size() && i < S.d_input_vertex[f][0].size(); ++i) adj += Dot(S.d_input_vertex[f][0][i], J.d_vertex[0][i]);
			std::printf("  %-12s value %+.6f  adjoint %+.7g  difference %+.7g  (rel %.1e)\n", S.names[f].c_str(), S.values[f], adj, fd, std::fabs(fd - adj) / std::max(std::fabs(fd), 1e-6));
		}
		return 0;
	}
	// An ellipsoid (no wake, no cloning): the constant-panel code against
	// the Galerkin one, Cp smoothness.
	if (ellipsoid[0] > 0.0) {
		tripanel::Body b;
		b.name = "ellipsoid";
		b.mesh = EllipsoidMesh(ellipsoid[0], ellipsoid[1], ellipsoid[2], 0.004);
		tripanel::MeshStats st = tripanel::ComputeMeshStats(b.mesh);
		std::printf("ellipsoid %g x %g x %g: %d tris, worst aspect %.1f, slivers %d\n", ellipsoid[0], ellipsoid[1], ellipsoid[2], st.triangles, st.worst_aspect, st.slivers);
		tripanel::Options to; to.reference_area = 1.0;
		tripanel::Solution p0 = tripanel::Solve({b}, {1.0, 0.0, 0.0}, to);
		galerkin::Options go; go.base = to; go.near_subdivisions = subdiv; go.source = p0src ? galerkin::SourceMode::FacetConstant : galerkin::SourceMode::VertexLinear;
		galerkin::Result r = galerkin::Solve({b}, {1.0, 0.0, 0.0}, go);
		for (const std::string& n : r.solution.notes) std::printf("  note: %s\n", n.c_str());
		double worst = 0.0, cpmin0 = 1.0, cpmin2 = 1.0; int wt = -1, bad = 0;
		for (size_t t = 0; t < p0.bodies[0].panels.size(); ++t) {
			const double d = std::fabs(p0.bodies[0].panels[t].cp - r.solution.bodies[0].panels[t].cp);
			if (d > worst) { worst = d; wt = (int)t; }
			if (d > 0.5) ++bad;
			cpmin0 = std::min(cpmin0, p0.bodies[0].panels[t].cp);
			cpmin2 = std::min(cpmin2, r.solution.bodies[0].panels[t].cp);
		}
		std::printf("Cp min P0 %.3f P2 %.3f; |C_F| P0 %.1e P2 %.1e; max |Cp2 - Cp0| %.3f at (%.3f, %.3f, %.3f); %d panels differ by > 0.5\n", cpmin0, cpmin2, Length(p0.force_coefficient), Length(r.solution.force_coefficient), worst, r.solution.bodies[0].panels[wt].centre.x, r.solution.bodies[0].panels[wt].centre.y, r.solution.bodies[0].panels[wt].centre.z, bad);
		return 0;
	}
	PlanformSpec ps;
	WingModel wing(ps, "Wing");
	wing.AddSection(Airfoil::Naca4(naca), 0.0);
	wing.AddSection(Airfoil::Naca4(naca), 1.0);
	wing.mesh.stations = stations; wing.mesh.around = around; wing.mesh.refine = false;
	const double alpha = alpha_deg * kPi / 180.0;
	const Vec3 vinf{std::cos(alpha), 0.0, std::sin(alpha)}, lift{-std::sin(alpha), 0.0, std::cos(alpha)};
	tripanel::Body body;
	body.name = "Wing";
	body.trailing_edge_tolerance = 1e-5;
	tripanel::Options to;
	to.reference_area = wing.planform().PlanformArea();
	to.wake_length = wake_length;
	// A long wake quad's potentials against brute force: the quad 0.5 wide
	// (s across it) and 400 long, a point a hundredth of the width off its
	// leading edge, above and below.
	{
		const Vec3 c[4] = {{0.0, 0.5, 0.0}, {0.0, 0.0, 0.0}, {400.0, 0.0, 0.0}, {400.0, 0.5, 0.0}};
		galerkin::FlatPanel q = galerkin::MakeFlatPanel(c, 4);
		for (double h : {0.005, -0.005}) {
			const Vec3 P{0.02, 0.3, h};
			const galerkin::Potentials mine = galerkin::PanelPotentials(q, P, 0.2);
			// Brute force: n x m cells, the dipole of each cell at its centre, the
			// monomials of the quad frame at the cell centre.
			double brute[6] = {0, 0, 0, 0, 0, 0};
			const int nx = 4000, ny = 50;
			for (int i = 0; i < nx; ++i) for (int j = 0; j < ny; ++j) {
				// Graded in x: cells shrink toward the leading edge.
				const double u0 = std::pow((double)i / nx, 3.0), u1 = std::pow((double)(i + 1) / nx, 3.0);
				const double x0 = 400.0 * u0, x1 = 400.0 * u1, y0 = 0.5 * j / ny, y1 = 0.5 * (j + 1) / ny;
				const double dA = (x1 - x0) * (y1 - y0);
				const Vec3 Q{0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.0};
				const Vec3 R = Q - P;
				const double r = Length(R);
				const double phi = -Dot(R, q.ez) / (4.0 * kPi * r * r * r) * dA;
				const Vec3 l = q.ToLocal(Q);
				const double m[6] = {1.0, l.x, l.y, 0.5 * l.x * l.x, l.x * l.y, 0.5 * l.y * l.y};
				for (int cc = 0; cc < 6; ++cc) brute[cc] += phi * m[cc];
			}
			std::printf("long wake quad, h %+.3f: closed form", h);
			for (int cc = 0; cc < 6; ++cc) std::printf(" %.5g", mine.doublet[cc]);
			std::printf("\n                          brute      ");
			for (int cc = 0; cc < 6; ++cc) std::printf(" %.5g", brute[cc]);
			std::printf("\n");
		}
	}
	if (half) {
		body.mesh = wing.BuildMeshes(0.01)[0].mesh;
		body.trailing_edges = {TrailingEdgePolyline(wing, 0.0, 1.0, 400)};
		to.symmetry_y = 0.0;
	} else {
		WingModelSpec spec = wing.Serialize();
		spec.symmetric = true;
		WingModel full(spec);
		full.mesh = wing.mesh;
		body.mesh = full.BuildMeshes(0.01)[0].mesh;
		std::vector<Vec3> te = TrailingEdgePolyline(wing, 0.0, 1.0, 400), te_port = te;
		for (Vec3& p : te_port) p.y = -p.y;
		body.trailing_edges = {te, te_port};
	}
	tripanel::MeshStats st = tripanel::ComputeMeshStats(body.mesh);
	std::printf("mesh: %d tris, %d verts, edges %.4g..%.4g, worst aspect %.1f, slivers %d\n", st.triangles, st.vertices, st.min_edge, st.max_edge, st.worst_aspect, st.slivers);
	// Trailing-edge audit: the mesh edges on the polylines, and the vertices
	// of those edges with other than two of them (chain ends and gaps).
	{
		std::vector<std::array<int, 2>> te_edges = tripanel::EdgesOnPolylines(body.mesh, body.trailing_edges, body.trailing_edge_tolerance);
		std::map<int, int> count;
		for (const auto& e : te_edges) { ++count[e[0]]; ++count[e[1]]; }
		int ends = 0, gaps = 0;
		for (const auto& [v, c] : count) { if (c == 1) ++ends; else if (c != 2) ++gaps; }
		std::printf("trailing edge: %zu mesh edges on the polylines, %zu vertices, %d chain ends, %d vertices with 3+ edges\n", te_edges.size(), count.size(), ends, gaps);
	}
	galerkin::Options go;
	go.base = to;
	go.source = p0src ? galerkin::SourceMode::FacetConstant : galerkin::SourceMode::VertexLinear;
	go.near_subdivisions = subdiv;
	go.near_radii = near_radii;
	go.mid_radii = mid_radii;
	if (nofar) go.far_ratio = 0.0;
	if (precond_sweep) {
		// The preconditioners on this wing: Jacobi, then the mass solve at
		// several inner tolerances (the outer solver is flexible GMRES).
		struct Setting { const char* name; galerkin::Options::Preconditioner p; double tol; int it; };
		const Setting settings[] = {
			{"Jacobi", galerkin::Options::Preconditioner::Jacobi, 0.0, 0},
			{"mass 1e-1 / 5", galerkin::Options::Preconditioner::Mass, 1e-1, 5},
			{"mass 1e-2 / 10", galerkin::Options::Preconditioner::Mass, 1e-2, 10},
			{"mass 1e-3 / 30", galerkin::Options::Preconditioner::Mass, 1e-3, 30},
			{"mass 1e-6 / 60", galerkin::Options::Preconditioner::Mass, 1e-6, 60},
			{"mass 1e-10 / 100", galerkin::Options::Preconditioner::Mass, 1e-10, 100},
		};
		go.direct_max_unknowns = 0;
		for (const Setting& s : settings) {
			galerkin::Options gs = go;
			gs.preconditioner = s.p;
			gs.mass_cg_tolerance = s.tol;
			gs.mass_cg_max_iterations = s.it;
			galerkin::Result rs = galerkin::Solve({body}, vinf, gs);
			std::printf("  %-18s %d unknowns: GMRES %3d iterations, residual %.1e, solve %.2f s (influence %.2f s), C_L %.5f\n", s.name, rs.unknowns, rs.solution.iterations, rs.solution.residual, rs.seconds_solve, rs.seconds_influence, Dot(rs.solution.force_coefficient, lift));
		}
		return 0;
	}
	tripanel::Solution p0 = tripanel::Solve({body}, vinf, to);
	galerkin::Result r = galerkin::Solve({body}, vinf, go);
	const tripanel::Solution& p2 = r.solution;
	std::printf("P0: C_L %.4f wake %.4f | P2: C_L %.4f wake %.4f (%d unknowns, %s, %d it, res %.1e)\n", Dot(p0.force_coefficient, lift), p0.lift_from_wake.value_or(0.0), Dot(p2.force_coefficient, lift), p2.lift_from_wake.value_or(0.0), r.unknowns, p2.direct ? "LU" : "GMRES", p2.iterations, p2.residual);
	for (const std::string& n : p2.notes) std::printf("  note: %s\n", n.c_str());
	// Circulation per strip.
	std::printf("strips (y of the edge midpoint, Gamma P0, Gamma P2):\n");
	for (size_t k = 0; k < p0.wakes.size() && k < p2.wakes.size(); ++k) {
		const Vec3 mid = (p0.wakes[k].corners[0] + p0.wakes[k].corners[1]) * 0.5;
		if (k % 2 == 0) std::printf("  y %7.3f  %8.4f  %8.4f\n", mid.y, p0.wakes[k].mu, p2.wakes[k].mu);
	}
	// Worst panels.
	struct Bad { double cp; int t; };
	std::vector<Bad> bad;
	const tripanel::BodyResult& b2 = p2.bodies[0];
	for (size_t t = 0; t < b2.panels.size(); ++t) if (b2.panels[t].area > 0.0 && std::fabs(b2.panels[t].cp) > 5.0) bad.push_back({b2.panels[t].cp, (int)t});
	std::sort(bad.begin(), bad.end(), [](const Bad& a, const Bad& b) { return std::fabs(a.cp) > std::fabs(b.cp); });
	std::printf("%zu panels with |Cp| > 5; the worst:\n", bad.size());
	for (size_t i = 0; i < std::min<size_t>(bad.size(), 8); ++i) {
		const tripanel::PanelResult& p = b2.panels[bad[i].t];
		const auto& tr = b2.mesh.triangles[bad[i].t];
		const Vec3 v0 = b2.mesh.vertices[tr[0]], v1 = b2.mesh.vertices[tr[1]], v2 = b2.mesh.vertices[tr[2]];
		const double e0 = Distance(v0, v1), e1 = Distance(v1, v2), e2 = Distance(v2, v0);
		const double hmin = 2.0 * p.area / std::max({e0, e1, e2});
		std::printf("  t %d: Cp %.1f at (%.3f, %.3f, %.3f) n (%.2f, %.2f, %.2f) area %.2e height %.2e |grad mu| %.2f; P0 Cp there %.3f; mu nodes:", bad[i].t, p.cp, p.centre.x, p.centre.y, p.centre.z, p.normal.x, p.normal.y, p.normal.z, p.area, hmin, Length(p.grad_mu), p0.bodies[0].panels[bad[i].t].cp);
		for (int k = 0; k < 6; ++k) std::printf(" %.4f", r.mu[r.dofs[0].doublet[bad[i].t][k]]);
		std::printf("\n");
	}
	// mu P2 vs P0 panel by panel.
	double worst = 0.0; int wt = -1;
	for (size_t t = 0; t < b2.panels.size(); ++t) {
		const double dmu = std::fabs(b2.panels[t].mu - p0.bodies[0].panels[t].mu);
		if (dmu > worst) { worst = dmu; wt = (int)t; }
	}
	if (wt >= 0) std::printf("max |mu_P2 - mu_P0| %.4f at t %d (%.3f, %.3f, %.3f): P2 %.4f P0 %.4f\n", worst, wt, b2.panels[wt].centre.x, b2.panels[wt].centre.y, b2.panels[wt].centre.z, b2.panels[wt].mu, p0.bodies[0].panels[wt].mu);
	// mu along the chord at mid span (upper and lower), both codes.
	std::printf("mu at |y - 5| < 0.3 (x, z, mu P0, mu P2, Cp P0, Cp P2):\n");
	std::vector<int> sel;
	for (size_t t = 0; t < b2.panels.size(); ++t) if (std::fabs(b2.panels[t].centre.y - 5.0) < 0.3) sel.push_back((int)t);
	std::sort(sel.begin(), sel.end(), [&](int a, int b) { return b2.panels[a].centre.x < b2.panels[b].centre.x; });
	for (size_t i = 0; i < sel.size(); i += std::max<size_t>(1, sel.size() / 24)) {
		const int t = sel[i];
		std::printf("  %7.3f %7.3f  %8.4f %8.4f  %8.3f %8.3f\n", b2.panels[t].centre.x, b2.panels[t].centre.z, p0.bodies[0].panels[t].mu, b2.panels[t].mu, p0.bodies[0].panels[t].cp, b2.panels[t].cp);
	}
	return 0;
}
