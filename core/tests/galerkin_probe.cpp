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

#include "aerotelic/galerkin_panel.hpp"
#include "aerotelic/tri_panel.hpp"
#include "aerotelic/wing_model.hpp"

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
	bool half = false, p0src = false, nofar = false;
	double alpha_deg = 4.0, wake_length = 0.0, near_radii = 6.0, mid_radii = 20.0;
	int subdiv = 1, stations = 20, around = 48;
	std::string naca = "0012";
	double ellipsoid[3] = {0.0, 0.0, 0.0};
	for (int i = 1; i < argc; ++i) {
		const std::string a = argv[i];
		if (a == "--half") half = true;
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
	tripanel::Solution p0 = tripanel::Solve({body}, vinf, to);
	galerkin::Options go;
	go.base = to;
	go.source = p0src ? galerkin::SourceMode::FacetConstant : galerkin::SourceMode::VertexLinear;
	go.near_subdivisions = subdiv;
	go.near_radii = near_radii;
	go.mid_radii = mid_radii;
	if (nofar) go.far_ratio = 0.0;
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
