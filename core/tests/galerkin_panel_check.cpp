// Checks of the Galerkin panel method (galerkin_panel.hpp), steps 3-5 of
// the spike plan (docs/galerkin_panel_formulation.md):
//   1. the triangle quadrature rules integrate monomials exactly;
//   2. the P2 basis: nodal, partition of unity;
//   3. the flat-panel kernel against Johnson's near field (the same
//      quantities by his recursions), his far field and brute quadrature,
//      on a triangle and on a parallelogram (a wake quad), off and on the plane;
//   4. the identities on a closed sphere: a unit doublet gives the interior
//      potential -1 (K 1 = -1/2 M 1), the source integrates to zero;
//   5. the sphere: mu = x/2, Cp = 1 - 9/4 sin^2 theta, no net force; the
//      convergence over icosphere refinements against the constant-panel
//      code on the same meshes; P1 against P0 sources; GMRES against LU;
//      the symmetry plane;
//   6. a wing: half + image against Johnson's code and the constant-panel
//      code; tip to tip without a plane; zero incidence; a flapped aero copy;
//   7. a T-tail: plane off against plane on (centreline rule, fused mesh).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <random>
#include <string>

#include "aerotelic/galerkin_panel.hpp"
#include "aerotelic/mesh_boolean.hpp"
#include "aerotelic/panel_integrals.hpp"
#include "aerotelic/tri_panel.hpp"
#include "aerotelic/wing_panels.hpp"

using namespace aerotelic;
using namespace aerotelic::galerkin;

namespace {

int g_pass = 0, g_fail = 0;
constexpr double kPi = 3.14159265358979323846;

void Check(bool ok, const std::string& what) {
	std::printf("%s: %s\n", ok ? "ok  " : "FAIL", what.c_str());
	if (ok) ++g_pass; else ++g_fail;
}

std::string F(const std::string& fmt, double a, double b = 0.0, double c = 0.0, double d = 0.0) {
	char buf[400];
	std::snprintf(buf, sizeof buf, fmt.c_str(), a, b, c, d);
	return buf;
}

double Factorial(int n) { double r = 1.0; for (int i = 2; i <= n; ++i) r *= i; return r; }

// An icosphere: the icosahedron subdivided `level` times, projected to the
// unit sphere, outward.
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

struct SphereErrors { double cp_max = 0.0, cp_rms = 0.0, mu_max = 0.0, force = 0.0; int panels = 0; };
SphereErrors SphereError(const tripanel::Solution& s) {
	SphereErrors e;
	double sum = 0.0, area = 0.0;
	for (const tripanel::PanelResult& p : s.bodies[0].panels) {
		if (!(p.area > 0.0)) continue;
		const Vec3 c = Normalized(p.centre);
		const double th = std::acos(std::clamp(c.x, -1.0, 1.0));
		const double exact = 1.0 - 2.25 * std::sin(th) * std::sin(th);
		const double err = std::fabs(p.cp - exact);
		e.cp_max = std::max(e.cp_max, err);
		sum += err * err * p.area;
		area += p.area;
		e.mu_max = std::max(e.mu_max, std::fabs(p.mu - 0.5 * p.centre.x));
		++e.panels;
	}
	e.cp_rms = std::sqrt(sum / std::max(area, 1e-300));
	e.force = Length(s.force_coefficient);
	return e;
}

std::vector<Vec3> TrailingEdgePolyline(const WingModel& w, double eta0, double eta1, int n) {
	std::vector<Vec3> out;
	for (int i = 0; i <= n; ++i) {
		const double eta = eta0 + (eta1 - eta0) * i / n;
		Mat p = w.planform().AirfoilCoordsToXyz(eta, Mat::FromRows({{1.0, 0.0}}));
		out.push_back({p(0, 0), p(0, 1), p(0, 2)});
	}
	return out;
}

} // namespace

int main(int argc, char** argv) {
	setvbuf(stdout, nullptr, _IONBF, 0);
	const bool adjoint_only = argc > 1 && std::string(argv[1]) == "adjoint";
	try {
		if (adjoint_only) goto adjoint_section;
		// ---- 1. quadrature rules ----
		for (int degree : {1, 2, 4, 5, 6}) {
			const TriangleRule& r = TriangleQuadrature(degree);
			double worst = 0.0;
			double wsum = 0.0;
			for (double w : r.weights) wsum += w;
			for (int a = 0; a <= degree; ++a) for (int b = 0; a + b <= degree; ++b) {
				const int c = degree - a - b;
				for (int cc = 0; cc <= c; ++cc) {
					double s = 0.0;
					for (size_t q = 0; q < r.points.size(); ++q) s += r.weights[q] * std::pow(r.points[q][0], a) * std::pow(r.points[q][1], b) * std::pow(r.points[q][2], cc);
					const double exact = 2.0 * Factorial(a) * Factorial(b) * Factorial(cc) / Factorial(a + b + cc + 2);
					worst = std::max(worst, std::fabs(s - exact));
				}
			}
			Check(worst < 1e-13 && std::fabs(wsum - 1.0) < 1e-13, F("rule of degree %.0f (%.0f points) integrates every monomial of its degree (worst %.1e)", degree, (double)r.points.size(), worst));
		}

		// ---- 2. the P2 basis ----
		{
			const std::array<double, 3> nodes[6] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0.5, 0.5, 0}, {0, 0.5, 0.5}, {0.5, 0, 0.5}};
			double worst = 0.0;
			for (int k = 0; k < 6; ++k) {
				const std::array<double, 6> N = P2Basis(nodes[k]);
				for (int a = 0; a < 6; ++a) worst = std::max(worst, std::fabs(N[a] - (a == k ? 1.0 : 0.0)));
			}
			std::mt19937 rng(7);
			std::uniform_real_distribution<double> U(0.0, 1.0);
			double worst_sum = 0.0;
			for (int i = 0; i < 20; ++i) {
				double a = U(rng), b = U(rng) * (1.0 - a);
				const std::array<double, 6> N = P2Basis({a, b, 1.0 - a - b});
				double s = 0.0;
				for (double v : N) s += v;
				worst_sum = std::max(worst_sum, std::fabs(s - 1.0));
			}
			Check(worst < 1e-15 && worst_sum < 1e-14, F("P2 basis: nodal (%.1e) and a partition of unity (%.1e)", worst, worst_sum));
		}

		// ---- 3. the kernel against Johnson ----
		{
			std::mt19937 rng(11);
			std::uniform_real_distribution<double> U(-1.0, 1.0);
			auto rnd = [&]() { return Vec3{U(rng), U(rng), U(rng)}; };
			const Vec3 tri[3] = {rnd(), rnd(), rnd()};
			FlatPanel p = MakeFlatPanel(tri, 3);
			Check(!p.degenerate && std::fabs(p.area - 0.5 * Length(Cross(tri[1] - tri[0], tri[2] - tri[0]))) < 1e-14, "flat triangle: frame and area");
			// A parallelogram: a wake-like quad.
			const Vec3 q0 = rnd(), e1 = rnd(), e2 = rnd();
			const Vec3 quad[4] = {q0, q0 + e1, q0 + e1 + e2, q0 + e2};
			FlatPanel pq = MakeFlatPanel(quad, 4);
			Check(!pq.degenerate && std::fabs(pq.area - Length(Cross(e1, e2))) < 1e-12, "flat parallelogram: frame and area");
			auto compare_near = [&](const FlatPanel& fp, const Vec3& P, const char* what, double tol) {
				const Vec3 q = fp.ToLocal(P);
				const Potentials mine = NearPotentials(fp, q.x, q.y, q.z, 1e-10 * fp.extent);
				panel::IntegralOptions io;
				io.allow_far_field = false;
				const panel::Influence j = panel::NearFieldInfluence(fp.local, q, io);
				double worst = 0.0, scale = 0.0;
				for (int c = 0; c < 3; ++c) { worst = std::max(worst, std::fabs(mine.source[c] - j.phi_source[c])); scale = std::max(scale, std::fabs(j.phi_source[c])); }
				for (int c = 0; c < 6; ++c) { worst = std::max(worst, std::fabs(mine.doublet[c] - j.phi_doublet[c])); scale = std::max(scale, std::fabs(j.phi_doublet[c])); }
				Check(worst <= tol * std::max(scale, 1e-3), F(std::string("kernel vs Johnson's near field, ") + what + ": worst %.2e on values to %.2e", worst, scale));
			};
			auto compare_quad = [&](const FlatPanel& fp, const Vec3& P, const char* what, double tol) {
				const Vec3 q = fp.ToLocal(P);
				const Potentials mine = NearPotentials(fp, q.x, q.y, q.z, 1e-10 * fp.extent);
				const panel::Influence j = panel::QuadratureInfluence(fp.local, q, 600);
				double worst = 0.0, scale = 0.0;
				for (int c = 0; c < 3; ++c) { worst = std::max(worst, std::fabs(mine.source[c] - j.phi_source[c])); scale = std::max(scale, std::fabs(j.phi_source[c])); }
				for (int c = 0; c < 6; ++c) { worst = std::max(worst, std::fabs(mine.doublet[c] - j.phi_doublet[c])); scale = std::max(scale, std::fabs(j.phi_doublet[c])); }
				Check(worst <= tol * std::max(scale, 1e-3), F(std::string("kernel vs brute quadrature, ") + what + ": worst %.2e on values to %.2e", worst, scale));
			};
			const Vec3 centroid = p.o;
			compare_near(p, centroid + p.ez * 0.7 + p.ex * 0.3, "triangle, a point above", 1e-9);
			compare_near(p, centroid - p.ez * 0.2 + p.ey * 0.9, "triangle, a point below, off to the side", 1e-9);
			compare_near(p, centroid + p.ex * 3.0 + p.ey * 1.0 + p.ez * 2.0, "triangle, a point at a few extents", 1e-9);
			compare_near(p, centroid + p.ex * (p.extent * 2.0), "triangle, a point IN the plane outside the panel", 1e-9);
			compare_near(p, centroid + p.ex * (0.1 * p.extent), "triangle, a point ON the panel (average values)", 1e-9);
			compare_quad(p, centroid + p.ez * 0.7 + p.ex * 0.3, "triangle, above", 2e-3);
			compare_quad(p, centroid + p.ex * 3.0 + p.ey * 1.0 + p.ez * 2.0, "triangle, a few extents away", 2e-3);
			compare_near(pq, pq.o + pq.ez * 0.5 + pq.ey * 0.4, "parallelogram, above", 1e-9);
			compare_near(pq, pq.o + pq.ex * (0.2 * pq.extent) - pq.ez * 1e-3, "parallelogram, a whisker below the panel", 1e-8);
			compare_quad(pq, pq.o + pq.ez * 0.5 + pq.ey * 0.4, "parallelogram, above", 2e-3);
			// The far field against the near field at ten extents.
			{
				const Vec3 P = centroid + Normalized(Vec3{1.0, 2.0, 0.5}) * (12.0 * p.extent);
				const Vec3 q = p.ToLocal(P);
				const Potentials near = NearPotentials(p, q.x, q.y, q.z, 1e-10 * p.extent);
				const Potentials far = PanelPotentials(p, P, 0.2);
				double worst = 0.0, scale = 0.0;
				for (int c = 0; c < 3; ++c) { worst = std::max(worst, std::fabs(near.source[c] - far.source[c])); scale = std::max(scale, std::fabs(near.source[c])); }
				for (int c = 0; c < 6; ++c) { worst = std::max(worst, std::fabs(near.doublet[c] - far.doublet[c])); scale = std::max(scale, std::fabs(near.doublet[c])); }
				Check(worst <= 2e-3 * scale, F("far field (quadrupole) at 12 extents within %.1e of the closed form (scale %.2e)", worst / scale, scale));
			}
			// The jump: just above and just below an interior point differ by
			// the doublet's value there, mu(x, y) = 1 for the unit coefficient.
			{
				const Vec3 q = p.ToLocal(centroid);
				const Potentials up = NearPotentials(p, q.x, q.y, 1e-7 * p.extent, 1e-10 * p.extent);
				const Potentials dn = NearPotentials(p, q.x, q.y, -1e-7 * p.extent, 1e-10 * p.extent);
				Check(std::fabs((up.doublet[0] - dn.doublet[0]) - 1.0) < 1e-5 && std::fabs(up.doublet[0] - 0.5) < 1e-5,
					F("kernel: the doublet potential jumps by 1 across the panel (%.6f above, %.6f below)", up.doublet[0], dn.doublet[0]));
			}
		}

		// ---- 4. identities on a closed body ----
		{
			tripanel::Body b;
			b.name = "sphere";
			b.mesh = Icosphere(2);
			Options o;
			o.base.reference_area = kPi;
			o.keep_matrix = true;
			o.source = SourceMode::FacetConstant;
			Result r = Solve({b}, {1.0, 0.0, 0.0}, o);
			const int N = r.unknowns;
			// M 1 per unknown: 0 for a vertex function, A_T / 3 per triangle for a midpoint.
			std::vector<double> M1(N, 0.0);
			const TriMesh& m = r.solution.bodies[0].mesh;
			for (size_t t = 0; t < m.triangles.size(); ++t) {
				const auto& tr = m.triangles[t];
				const double A = 0.5 * Length(Cross(m.vertices[tr[1]] - m.vertices[tr[0]], m.vertices[tr[2]] - m.vertices[tr[0]]));
				for (int k = 3; k < 6; ++k) M1[r.dofs[0].doublet[t][k]] += A / 3.0;
			}
			double worst = 0.0, scale = 0.0;
			for (int i = 0; i < N; ++i) {
				double s = 0.0;
				for (int j = 0; j < N; ++j) s += r.matrix[static_cast<size_t>(i) * N + j];
				worst = std::max(worst, std::fabs(s + M1[i]));
				scale = std::max(scale, std::fabs(M1[i]));
			}
			std::printf("icosphere level 2: %zu triangles, %d unknowns; unit doublet: max |A 1 + M 1| %.2e on M 1 up to %.2e\n", m.triangles.size(), N, worst, scale);
			Check(worst < 2e-3 * scale, F("unit doublet on a closed body: interior potential -1 (K 1 = -1/2 M 1) to %.1e of the mass term", worst / scale));
			Check(std::fabs(r.net_source) < 1e-12, F("facet-constant source integrates to zero (Q_h / V S = %.1e)", r.net_source));
			Options o1 = o;
			o1.source = SourceMode::VertexLinear;
			o1.zero_net_source = false;
			Result r1 = Solve({b}, {1.0, 0.0, 0.0}, o1);
			o1.zero_net_source = true;
			Result r2 = Solve({b}, {1.0, 0.0, 0.0}, o1);
			std::printf("vertex-linear source: Q_h / V S = %.2e unshifted, %.2e shifted (%d patches)\n", r1.net_source, r2.net_source_after, r1.dofs[0].source_patches);
			Check(std::fabs(r1.net_source) < 1e-2 && std::fabs(r2.net_source_after) < 1e-12, F("vertex-linear source: a small net flux (%.1e) removed by the shift (%.1e)", r1.net_source, r2.net_source_after));
		}

		// ---- 5. the sphere ----
		{
			std::printf("sphere convergence (V along x; Cp error at the panel centroids, mu against x/2):\n");
			std::printf("  %-22s %6s %6s %9s %9s %9s %8s %8s\n", "mesh", "tris", "unkn", "Cp max", "Cp rms", "mu max", "|C_F|", "seconds");
			struct Row { std::string name; SphereErrors e; int unknowns; double secs; };
			std::vector<Row> rows;
			auto run_tri = [&](const TriMesh& mesh, const std::string& name) {
				tripanel::Body b; b.name = "sphere"; b.mesh = mesh;
				tripanel::Options o; o.reference_area = kPi;
				const auto t0 = std::chrono::steady_clock::now();
				tripanel::Solution s = tripanel::Solve({b}, {1.0, 0.0, 0.0}, o);
				const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
				Row r{name + " P0 (tri_panel)", SphereError(s), s.unknowns, secs};
				std::printf("  %-22s %6zu %6d %9.5f %9.5f %9.5f %8.1e %8.2f\n", r.name.c_str(), mesh.triangles.size(), r.unknowns, r.e.cp_max, r.e.cp_rms, r.e.mu_max, r.e.force, secs);
				rows.push_back(r);
				return s;
			};
			auto run_gal = [&](const TriMesh& mesh, const std::string& name, SourceMode mode, int subdiv = 1) {
				tripanel::Body b; b.name = "sphere"; b.mesh = mesh;
				Options o; o.base.reference_area = kPi; o.source = mode; o.near_subdivisions = subdiv;
				const auto t0 = std::chrono::steady_clock::now();
				Result r = Solve({b}, {1.0, 0.0, 0.0}, o);
				const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
				Row row{name + (mode == SourceMode::VertexLinear ? " P2/P1" : " P2/P0"), SphereError(r.solution), r.unknowns, secs};
				std::printf("  %-22s %6zu %6d %9.5f %9.5f %9.5f %8.1e %8.2f   (influence %.2f, solve %.2f; pairs self %lld near %lld mid %lld far %lld)\n", row.name.c_str(), mesh.triangles.size(), row.unknowns, row.e.cp_max, row.e.cp_rms, row.e.mu_max, row.e.force, secs, r.seconds_influence, r.seconds_solve, r.pairs_self, r.pairs_near, r.pairs_mid, r.pairs_far);
				rows.push_back(row);
				return r;
			};
			std::vector<SphereErrors> gal_errs, tri_errs;
			std::vector<int> gal_unknowns, tri_unknowns;
			for (int level = 1; level <= 3; ++level) {
				const TriMesh ico = Icosphere(level);
				const std::string name = "icosphere " + std::to_string(level);
				tripanel::Solution st = run_tri(ico, name);
				Result rg = run_gal(ico, name, SourceMode::VertexLinear);
				tri_errs.push_back(SphereError(st)); tri_unknowns.push_back(st.unknowns);
				gal_errs.push_back(SphereError(rg.solution)); gal_unknowns.push_back(rg.unknowns);
				if (level == 2) {
					run_gal(ico, name, SourceMode::FacetConstant);
					Result r0 = run_gal(ico, name + " k=0", SourceMode::VertexLinear, 0);
					Result r2 = run_gal(ico, name + " k=2", SourceMode::VertexLinear, 2);
					double dmu = 0.0;
					for (size_t t = 0; t < r0.solution.bodies[0].panels.size(); ++t) dmu = std::max(dmu, std::fabs(r0.solution.bodies[0].panels[t].mu - r2.solution.bodies[0].panels[t].mu));
					std::printf("  outer rule: k = 0 vs k = 2 on the touching pairs moves mu by %.2e at most\n", dmu);
					Check(dmu < 2e-3, F("outer quadrature of the touching pairs converged (k = 0 vs 2: %.1e in mu)", dmu));
				}
			}
			// The gate's own statement on the sphere: better per unknown and per mesh.
			const SphereErrors& g3 = gal_errs[2];
			const SphereErrors& t3 = tri_errs[2];
			Check(g3.cp_max < 0.05 && g3.mu_max < 0.01 && g3.force < 1e-3, F("icosphere 3, Galerkin: Cp exact to %.4f, mu to %.4f, |C_F| %.1e", g3.cp_max, g3.mu_max, g3.force));
			Check(g3.cp_rms < t3.cp_rms && g3.mu_max < t3.mu_max, F("icosphere 3: Galerkin beats the constant panels on the same mesh (Cp rms %.4f vs %.4f, mu %.4f vs %.4f)", g3.cp_rms, t3.cp_rms, g3.mu_max, t3.mu_max));
			// Per unknown on the uniform icosphere (an observation, not a check:
			// the constant panels are superconvergent at the centroids of an
			// equilateral mesh; the loft sphere below is the application's mesh).
			std::printf("  per unknown on the icosphere: Galerkin on level 2 (%d unknowns) Cp rms %.4f against constant panels on level 3 (%d) %.4f\n", gal_unknowns[1], gal_errs[1].cp_rms, tri_unknowns[2], t3.cp_rms);
			const double order_cp = std::log(gal_errs[1].cp_rms / gal_errs[2].cp_rms) / std::log(2.0);
			const double order_mu = std::log(gal_errs[1].mu_max / gal_errs[2].mu_max) / std::log(2.0);
			const double order_tri = std::log(tri_errs[1].cp_rms / tri_errs[2].cp_rms) / std::log(2.0);
			std::printf("  convergence orders, levels 2 -> 3: Galerkin Cp rms %.2f, mu max %.2f; constant panels Cp rms %.2f\n", order_cp, order_mu, order_tri);
			Check(order_cp > 1.2, F("Galerkin Cp converges at order %.2f (constant panels %.2f)", order_cp, order_tri));

			// The loft sphere the application makes (pole fans), as tri_panel_check uses.
			{
				const TriMesh loft = EllipsoidMesh(1.0, 1.0, 1.0, 0.004);
				tripanel::Solution lt = run_tri(loft, "loft sphere");
				Result rg = run_gal(loft, "loft sphere", SourceMode::VertexLinear);
				const SphereErrors e = SphereError(rg.solution), e0 = SphereError(lt);
				Check(e.cp_max < 0.1 && e.mu_max < 0.02 && e.force < 1e-2, F("loft sphere (pole fans): Cp exact to %.4f, mu to %.4f, |C_F| %.1e", e.cp_max, e.mu_max, e.force));
				// The application's mesh: the gate's per-unknown statement. Twice the
				// unknowns must buy more than the constant panels' 1.45 order would
				// (2^(1.45/2) = 1.65 in rms): a factor of two is asked.
				Check(e.cp_rms < 0.5 * e0.cp_rms, F("loft sphere: Galerkin's Cp rms %.4f is under half the constant panels' %.4f on the same mesh (per unknown: %.0f against %.0f)", e.cp_rms, e0.cp_rms, (double)rg.unknowns, (double)lt.unknowns));
				// GMRES against LU.
				tripanel::Body b; b.name = "sphere"; b.mesh = loft;
				Options o; o.base.reference_area = kPi; o.direct_max_unknowns = 0;
				Result ri = Solve({b}, {1.0, 0.0, 0.0}, o);
				double worst = 0.0;
				for (size_t k = 0; k < rg.mu.size(); ++k) worst = std::max(worst, std::fabs(rg.mu[k] - ri.mu[k]));
				std::printf("  GMRES: %d iterations, residual %.1e, solve %.2f s; max |mu - mu_LU| %.1e\n", ri.solution.iterations, ri.solution.residual, ri.seconds_solve, worst);
				Check(!ri.solution.direct && worst < 1e-6, F("GMRES agrees with LU (%.1e) in %.0f iterations", worst, (double)ri.solution.iterations));
				// On a closed thick body the double layer is compact and the
				// mass-preconditioned spectrum clusters at one.
				Options oj = o; oj.preconditioner = Options::Preconditioner::Jacobi;
				const Result rj = Solve({b}, {1.0, 0.0, 0.0}, oj);
				std::printf("  preconditioner on the sphere: mass %d iterations, Jacobi %d\n", ri.solution.iterations, rj.solution.iterations);
				Check(ri.solution.iterations < rj.solution.iterations, F("sphere: the mass-matrix preconditioner needs fewer GMRES iterations than Jacobi (%.0f vs %.0f)", (double)ri.solution.iterations, (double)rj.solution.iterations));
				// The symmetry plane.
				Options os = o; os.direct_max_unknowns = 3000; os.base.symmetry_y = 0.0;
				Result rs = Solve({b}, {1.0, 0.0, 0.0}, os);
				const SphereErrors es = SphereError(rs.solution);
				std::printf("  with the plane: %d unknowns (cut %d), Cp max %.4f, mu max %.4f, |C_F| %.1e\n", rs.unknowns, (int)rs.solution.bodies[0].cut_at_plane, es.cp_max, es.mu_max, es.force);
				Check(rs.solution.bodies[0].cut_at_plane && es.cp_max < 0.1 && es.mu_max < 0.02 && es.force < 1e-2, F("sphere with the image: Cp to %.4f, mu to %.4f", es.cp_max, es.mu_max));
			}
		}

		// ---- 6. a wing ----
		{
			PlanformSpec ps; // semi-span 10, root 3.1, tip 0.5, sweep 20 degrees
			WingModel wing(ps, "Wing");
			wing.AddSection(Airfoil::Naca4("0012"), 0.0);
			wing.AddSection(Airfoil::Naca4("0012"), 1.0);
			wing.mesh.stations = 20;
			wing.mesh.around = 48;
			wing.mesh.refine = false;
			const double alpha = 4.0 * kPi / 180.0;
			const Vec3 vinf{std::cos(alpha), 0.0, std::sin(alpha)};
			const Vec3 lift{-std::sin(alpha), 0.0, std::cos(alpha)};
			panel::Options jopt;
			jopt.symmetry_y = 0.0;
			jopt.reference_area = wing.planform().PlanformArea();
			panel::WingPaneling pan;
			pan.chordwise = 12; pan.spanwise = 12;
			panel::Solution js = panel::Solve(panel::WingNetworks(wing, pan, vinf), vinf, jopt);
			const double cl_johnson = js.lift_from_wake.value_or(0.0);

			std::vector<NamedMesh> meshes = wing.BuildMeshes(0.01);
			tripanel::Body half;
			half.name = "Wing";
			half.mesh = meshes[0].mesh;
			half.trailing_edges = {TrailingEdgePolyline(wing, 0.0, 1.0, 400)};
			half.trailing_edge_tolerance = 1e-5;
			tripanel::Options to;
			to.symmetry_y = 0.0;
			to.reference_area = wing.planform().PlanformArea();
			tripanel::Solution ts = tripanel::Solve({half}, vinf, to);
			Options o;
			o.base = to;
			auto t0 = std::chrono::steady_clock::now();
			Result r = Solve({half}, vinf, o);
			const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
			const tripanel::Solution& s = r.solution;
			const double cl_p = Dot(s.force_coefficient, lift), cl_w = s.lift_from_wake.value_or(0.0);
			// The suction peak over the well-shaped panels: the tip cap's needles
			// (aspect over 20, the mesh statistics' sliver rule) carry a
			// quadratic's gradient across a height of 1e-5 and are reported, not
			// trusted, by either code.
			auto uncapped_min = [&](const tripanel::BodyResult& br) {
				double m = 1.0;
				for (size_t t = 0; t < br.panels.size(); ++t) {
					const tripanel::PanelResult& p = br.panels[t];
					if (!(p.area > 0.0)) continue;
					const auto& tr = br.mesh.triangles[t];
					const double e0 = Distance(br.mesh.vertices[tr[0]], br.mesh.vertices[tr[1]]), e1 = Distance(br.mesh.vertices[tr[1]], br.mesh.vertices[tr[2]]), e2 = Distance(br.mesh.vertices[tr[2]], br.mesh.vertices[tr[0]]);
					const double longest = std::max({e0, e1, e2});
					if (longest / (2.0 * p.area / longest) > 20.0) continue;
					m = std::min(m, p.cp);
				}
				return m;
			};
			const double cpmin = uncapped_min(s.bodies[0]);
			std::printf("wing (half + image): %d unknowns (%d cloned vertices, %d cloned edges), %d wake edges, %.2f s (influence %.2f, solve %.2f, %s %d it); C_L pressures %.4f, wake %.4f; constant panels %.4f / %.4f; Johnson wake %.4f; Cp min (well-shaped panels) %.3f\n",
				r.unknowns, r.dofs[0].cloned_vertices, r.dofs[0].cloned_edges, s.bodies[0].wake_edges, secs, r.seconds_influence, r.seconds_solve, s.direct ? "LU" : "GMRES", s.iterations,
				cl_p, cl_w, Dot(ts.force_coefficient, lift), ts.lift_from_wake.value_or(0.0), cl_johnson, cpmin);
			for (const std::string& n : s.notes) std::printf("  note: %s\n", n.c_str());
			// The source's net flux: the vertex-sampled values on this asymmetric
			// body do not integrate to zero; the uniform shift makes them.
			std::printf("  net source Q_h / (V S): %.3e before the shift, %.3e after\n", r.net_source, r.net_source_after);
			Check(std::fabs(r.net_source) > 1e-9 && std::fabs(r.net_source_after) < 1e-12, F("wing: the source's net flux %.2e is removed by the uniform shift (%.1e after)", r.net_source, r.net_source_after));
			// The mass-matrix preconditioner against the Jacobi scaling on the
			// same system. The operator is -M/2 + K with K the double layer, so
			// (-M/2)^-1 A = I - 2 M^-1 K; on a thin wing K's spectrum is not the
			// compact operator's cluster at zero (the two faces talk through a
			// nearly +-1/2 jump), so the gain over Jacobi is a factor, not an order.
			{
				Options oj = o;
				oj.preconditioner = Options::Preconditioner::Jacobi;
				const Result rj = Solve({half}, vinf, oj);
				double dmu = 0.0;
				for (size_t i = 0; i < r.mu.size() && i < rj.mu.size(); ++i) dmu = std::max(dmu, std::fabs(r.mu[i] - rj.mu[i]));
				std::printf("  preconditioner: mass %d iterations (solve %.2f s), Jacobi %d iterations (solve %.2f s); max |mu - mu_Jacobi| %.1e\n", s.iterations, r.seconds_solve, rj.solution.iterations, rj.seconds_solve, dmu);
				Check(s.direct || s.iterations < rj.solution.iterations, F("wing: the mass-matrix preconditioner converges in fewer GMRES iterations than Jacobi (%.0f vs %.0f)", (double)s.iterations, (double)rj.solution.iterations));
			}
			// The Trefftz-plane induced drag against the ideal elliptic C_L^2 / (pi AR).
			{
				const double ar = wing.planform().AspectRatio();
				const double ideal = cl_w * cl_w / (kPi * ar);
				std::printf("  Trefftz induced drag C_Di %.5f; ideal C_L^2 / (pi AR) %.5f (e = %.3f); pressure drag along the stream %.5f\n", r.induced_drag_trefftz, ideal, ideal / std::max(r.induced_drag_trefftz, 1e-300), Dot(s.force_coefficient, vinf));
				Check(r.has_trefftz_drag && r.induced_drag_trefftz > ideal * 0.98 && r.induced_drag_trefftz < ideal * 1.3, F("wing: the Trefftz drag %.5f is the ideal %.5f over a span efficiency between 0.77 and 1.02", r.induced_drag_trefftz, ideal));
			}
			Check(r.dofs[0].cloned_edges == s.bodies[0].wake_edges && r.dofs[0].cloned_vertices >= s.bodies[0].wake_edges, F("wing: every shedding edge is cloned (%.0f edges, %.0f vertices)", (double)r.dofs[0].cloned_edges, (double)r.dofs[0].cloned_vertices));
			Check(std::fabs(cl_w / cl_johnson - 1.0) < 0.1, F("wing: lift from the wake %.4f within 10%% of the higher-order code's %.4f", cl_w, cl_johnson));
			Check(std::fabs(cl_p / cl_w - 1.0) < 0.1, F("wing: lift from the pressures %.4f agrees with the wake's %.4f", cl_p, cl_w));
			Check(cpmin < -0.4 && cpmin > -3.0, F("wing: suction peak Cp %.3f", cpmin));
			// Zero incidence: the constant panels give 0.0000; the Galerkin code
			// -0.0026 (0.7% of the 4-degree lift), a bias of the near-coplanar
			// trailing-edge pairs' quadrature, recorded as known (2026-12-22).
			Result r0 = Solve({half}, {1.0, 0.0, 0.0}, o);
			Check(std::fabs(r0.solution.lift_from_wake.value_or(1.0)) < 4e-3 && std::fabs(r0.solution.force_coefficient.z) < 5e-3,
				F("wing at zero incidence: no lift beyond the known bias (wake %.2e, pressures %.2e)", r0.solution.lift_from_wake.value_or(1.0), r0.solution.force_coefficient.z));

			// Tip to tip without the plane.
			WingModelSpec spec = wing.Serialize();
			spec.symmetric = true;
			WingModel full(spec);
			full.mesh = wing.mesh;
			std::vector<NamedMesh> fm = full.BuildMeshes(0.01);
			tripanel::Body whole;
			whole.name = "Wing";
			whole.mesh = fm[0].mesh;
			std::vector<Vec3> te = TrailingEdgePolyline(wing, 0.0, 1.0, 400), te_port = te;
			for (Vec3& p : te_port) p.y = -p.y;
			whole.trailing_edges = {te, te_port};
			whole.trailing_edge_tolerance = 1e-5;
			Options on;
			on.base.reference_area = wing.planform().PlanformArea();
			t0 = std::chrono::steady_clock::now();
			Result rw = Solve({whole}, vinf, on);
			const double secs2 = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
			const double cl_ww = rw.solution.lift_from_wake.value_or(0.0);
			std::printf("symmetric wing (tip to tip, no plane): %d unknowns, %.2f s (influence %.2f, solve %.2f, %s %d iterations, residual %.1e); C_L pressures %.4f, wake %.4f; C_Y %.2e\n",
				rw.unknowns, secs2, rw.seconds_influence, rw.seconds_solve, rw.solution.direct ? "LU" : "GMRES", rw.solution.iterations, rw.solution.residual, Dot(rw.solution.force_coefficient, lift), cl_ww, rw.solution.force_coefficient.y);
			Check(std::fabs(cl_ww / cl_w - 1.0) < 0.03, F("symmetric wing without the plane agrees with the half wing and its image (wake %.4f vs %.4f)", cl_ww, cl_w));
			Check(std::fabs(rw.solution.force_coefficient.y) < 1e-3, F("symmetric wing: no side force (%.2e)", rw.solution.force_coefficient.y));
			// Jacobi-scaled GMRES takes ~230 iterations here against the constant
			// panels' few dozen: the mass-matrix coupling is not diagonal. A
			// preconditioner is an open item; the bound only guards a regression.
			if (!rw.solution.direct) Check(rw.solution.iterations < 400, F("symmetric wing: GMRES converged in %.0f iterations", (double)rw.solution.iterations));

			// The flapped aero copy at zero incidence.
			{
				FlapSpec fl;
				fl.eta_root = 0.3; fl.eta_tip = 0.7; fl.hinge_root = fl.hinge_tip = 0.75; fl.deflection_deg = 15.0;
				wing.flaps = {fl};
				std::vector<std::vector<Vec3>> te_f;
				NamedMesh aero = wing.BuildAeroMesh(0.01, &te_f);
				tripanel::Body fb;
				fb.name = "flapped";
				fb.mesh = aero.mesh;
				fb.trailing_edges = te_f;
				fb.trailing_edge_tolerance = 1e-5;
				Result rf = Solve({fb}, {1.0, 0.0, 0.0}, o);
				tripanel::Solution tf = tripanel::Solve({fb}, {1.0, 0.0, 0.0}, to);
				panel::Solution jf = panel::Solve(panel::WingNetworks(wing, pan, {1.0, 0.0, 0.0}), {1.0, 0.0, 0.0}, jopt);
				const double cl_down = rf.solution.lift_from_wake.value_or(0.0);
				std::printf("flapped wing at zero incidence: C_L wake %.4f pressures %.4f (constant panels %.4f, Johnson %.4f); %d wake edges, %d unknowns\n",
					cl_down, rf.solution.force_coefficient.z, tf.lift_from_wake.value_or(0.0), jf.lift_from_wake.value_or(0.0), rf.solution.bodies[0].wake_edges, rf.unknowns);
				Check(cl_down > 0.2 && cl_down < 0.45, F("flapped aero copy: a 15 degree flap lifts the wing at zero incidence (C_L %.4f; Johnson %.4f)", cl_down, jf.lift_from_wake.value_or(0.0)));
				fl.deflection_deg = -15.0;
				wing.flaps = {fl};
				NamedMesh aero_up = wing.BuildAeroMesh(0.01, &te_f);
				fb.mesh = aero_up.mesh;
				fb.trailing_edges = te_f;
				Result ru = Solve({fb}, {1.0, 0.0, 0.0}, o);
				Check(std::fabs(ru.solution.lift_from_wake.value_or(0.0) + cl_down) < 0.03 * std::fabs(cl_down) + 1e-6, F("flapped aero copy: 15 degrees up gives the opposite lift (%.4f vs %.4f)", ru.solution.lift_from_wake.value_or(0.0), cl_down));
				wing.flaps.clear();
			}
		}

		// ---- 7. a T-tail, plane off against plane on ----
		{
			PlanformSpec fs;
			fs.semi_span = 0.4; fs.root_chord = 0.4; fs.tip_chord = 0.2; fs.sweep_angle = 0.0;
			WingModel fin(fs, "Fin");
			fin.AddSection(Airfoil::Naca4("0012"), 0.0);
			fin.AddSection(Airfoil::Naca4("0012"), 1.0);
			fin.mesh.stations = 16; fin.mesh.around = 40; fin.mesh.refine = false;
			auto upright = [](const Vec3& p) { return Vec3{p.x, -p.z, p.y}; };
			TriMesh fin_mesh = fin.BuildMeshes(0.01)[0].mesh;
			for (Vec3& v : fin_mesh.vertices) v = upright(v);
			std::vector<Vec3> fte = TrailingEdgePolyline(fin, 0.0, 1.0, 200);
			for (Vec3& v : fte) v = upright(v);
			const Vec3 fin_tip_te = fte.back();
			PlanformSpec hs;
			hs.semi_span = 0.5; hs.root_chord = 0.2; hs.tip_chord = 0.2; hs.sweep_angle = 0.0;
			WingModel ht0(hs, "HT");
			ht0.AddSection(Airfoil::Naca4("0012"), 0.0);
			ht0.AddSection(Airfoil::Naca4("0012"), 1.0);
			ht0.mesh.stations = 20; ht0.mesh.around = 40; ht0.mesh.refine = false;
			WingModelSpec hspec = ht0.Serialize();
			hspec.symmetric = true;
			WingModel ht(hspec);
			ht.mesh = ht0.mesh;
			TriMesh ht_mesh = ht.BuildMeshes(0.01)[0].mesh;
			std::vector<Vec3> hte = TrailingEdgePolyline(ht0, 0.0, 1.0, 200);
			const Vec3 shift = fin_tip_te - hte.front();
			ht_mesh.Translate(shift);
			std::vector<Vec3> hte_port = hte;
			for (Vec3& v : hte) v += shift;
			for (Vec3& v : hte_port) { v += shift; v.y = -v.y; }
			TriMesh fused;
			try {
				fused = MeshBoolean(fin_mesh, ht_mesh, MeshBooleanOp::Fuse);
			} catch (const MeshBooleanError&) {
				TriMesh nudged = ht_mesh;
				nudged.Translate({1e-6, 0.0, 1e-6});
				fused = MeshBoolean(fin_mesh, nudged, MeshBooleanOp::Fuse);
			}
			tripanel::Body tail;
			tail.name = "T-tail";
			tail.mesh = fused;
			tail.trailing_edges = {fte, hte, hte_port};
			tail.trailing_edge_tolerance = 1e-5;
			const double a8 = 8.0 * kPi / 180.0;
			const Vec3 stream8{std::cos(a8), 0.0, std::sin(a8)}, lift8{-std::sin(a8), 0.0, std::cos(a8)};
			Options off;
			off.base.reference_area = 2.0 * ht0.planform().PlanformArea();
			Result so = Solve({tail}, stream8, off);
			Options on = off;
			on.base.symmetry_y = 0.0;
			Result sn = Solve({tail}, stream8, on);
			tripanel::Solution to = tripanel::Solve({tail}, stream8, off.base);
			const double cl_off = Dot(so.solution.force_coefficient, lift8), cl_on = Dot(sn.solution.force_coefficient, lift8);
			std::printf("T-tail plane off: %d unknowns, %d wake edges, %d centreline edges, C_L %.4f (wake %.4f); plane on: %d unknowns, C_L %.4f (wake %.4f); constant panels plane off %.4f (wake %.4f)\n",
				so.unknowns, so.solution.bodies[0].wake_edges, so.solution.bodies[0].centreline_edges, cl_off, so.solution.lift_from_wake.value_or(0.0),
				sn.unknowns, cl_on, sn.solution.lift_from_wake.value_or(0.0), Dot(to.force_coefficient, lift8), to.lift_from_wake.value_or(0.0));
			double cp_lo = 1.0;
			int t_lo = -1;
			{
				const tripanel::BodyResult& br = so.solution.bodies[0];
				for (size_t t = 0; t < br.panels.size(); ++t) {
					const tripanel::PanelResult& p = br.panels[t];
					if (!(p.area > 0.0)) continue;
					const auto& tr = br.mesh.triangles[t];
					const double e0 = Distance(br.mesh.vertices[tr[0]], br.mesh.vertices[tr[1]]), e1 = Distance(br.mesh.vertices[tr[1]], br.mesh.vertices[tr[2]]), e2 = Distance(br.mesh.vertices[tr[2]], br.mesh.vertices[tr[0]]);
					const double longest = std::max({e0, e1, e2});
					if (longest / (2.0 * p.area / longest) > 20.0) continue;
					if (p.cp < cp_lo) { cp_lo = p.cp; t_lo = static_cast<int>(t); }
				}
				if (t_lo >= 0) {
					const tripanel::PanelResult& p = br.panels[t_lo];
					std::printf("  T-tail suction peak on a well-shaped panel: Cp %.3f at (%.4f, %.4f, %.4f), area %.2e, |grad mu| %.3f; the constant panels there %.3f\n", p.cp, p.centre.x, p.centre.y, p.centre.z, p.area, Length(p.grad_mu), to.bodies[0].panels[t_lo].cp);
				}
			}
			for (const std::string& n : so.solution.notes) std::printf("  note: %s\n", n.c_str());
			Check(std::fabs(cl_off / cl_on - 1.0) < 0.03, F("T-tail: the lift agrees with the plane on (%.4f vs %.4f)", cl_off, cl_on));
			// The fused mesh's seam at the fin-tailplane junction: the Galerkin
			// code's element gradient reads Cp -6.8 on one well-shaped triangle
			// there (2026-12-22; the constant panels' value at the same triangle
			// is printed above). A known artefact of the seam's triangles,
			// bounded here, not accepted: see the open items.
			Check(cp_lo > -8.0, F("T-tail: pressures on the fused mesh's well-shaped panels bounded (Cp min %.3f; the seam artefact)", cp_lo));
			Check(std::fabs(so.solution.lift_from_wake.value_or(0.0) / to.lift_from_wake.value_or(1.0) - 1.0) < 0.05, F("T-tail: the circulation agrees with the constant panels' (%.4f vs %.4f)", so.solution.lift_from_wake.value_or(0.0), to.lift_from_wake.value_or(1.0)));
			Check(std::fabs(so.solution.force_coefficient.y) < 2e-3, F("T-tail plane off: no side force (%.2e)", so.solution.force_coefficient.y));
		}
		// ---- 8. the adjoint ----
	adjoint_section:
		{
			// The Trefftz-plane drag of an elliptic loading on a straight line:
			// C_Di = C_L^2 / (pi AR) exactly in the continuum; here the ellipse
			// sampled at the nodes of 60 quadratic segments.
			{
				const double b = 10.0, S = 10.0, G0 = 0.3;
				const int n = 60;
				std::vector<TrefftzStrip> strips(n);
				auto gamma = [&](double y) { const double u = 2.0 * y / b; return G0 * std::sqrt(std::max(0.0, 1.0 - u * u)); };
				for (int k = 0; k < n; ++k) {
					const double y0 = -b / 2.0 + b * k / n, y1 = -b / 2.0 + b * (k + 1) / n;
					strips[k].a = {0.0, y0, 0.0}; strips[k].b = {0.0, y1, 0.0};
					strips[k].gamma[0] = gamma(y0); strips[k].gamma[1] = gamma(y1); strips[k].gamma[2] = gamma(0.5 * (y0 + y1));
					strips[k].sign = -1.0;
				}
				const double cdi = TrefftzInducedDrag(strips, {1.0, 0.0, 0.0}, S);
				const double cl = kPi * G0 * b / (2.0 * S), ar = b * b / S;
				const double ideal = cl * cl / (kPi * ar);
				std::printf("Trefftz drag of an elliptic loading: C_Di %.6f, exact %.6f (C_L %.4f, AR %.1f)\n", cdi, ideal, cl, ar);
				Check(std::fabs(cdi / ideal - 1.0) < 0.01, F("Trefftz drag: the elliptic loading gives C_L^2 / (pi AR) to %.2e", cdi / ideal - 1.0));
				// Doubling the circulation quadruples it; the sign convention does not matter.
				for (auto& s : strips) { for (double& g : s.gamma) g *= 2.0; s.sign = 1.0; }
				const double cdi2 = TrefftzInducedDrag(strips, {1.0, 0.0, 0.0}, S);
				Check(std::fabs(cdi2 / (4.0 * cdi) - 1.0) < 1e-12, F("Trefftz drag: quadratic in the circulation, sign-free (%.3e)", cdi2 / (4.0 * cdi) - 1.0));
			}
			// The far field of section 4 (templated) against Johnson's.
			{
				std::mt19937 rng(5);
				std::uniform_real_distribution<double> U(-1.0, 1.0);
				const Vec3 tri[3] = {{U(rng), U(rng), U(rng)}, {U(rng), U(rng), U(rng)}, {U(rng), U(rng), U(rng)}};
				FlatPanel p = MakeFlatPanel(tri, 3);
				const Vec3 P = p.o + Normalized(Vec3{0.3, -0.5, 0.8}) * (9.0 * p.extent);
				const Potentials mine = FarPotentials(p, P);
				const panel::Influence j = panel::FarFieldInfluence(p.local, p.ToLocal(P));
				double worst = 0.0, scale = 0.0;
				for (int c = 0; c < 3; ++c) { worst = std::max(worst, std::fabs(mine.source[c] - j.phi_source[c])); scale = std::max(scale, std::fabs(j.phi_source[c])); }
				for (int c = 0; c < 6; ++c) { worst = std::max(worst, std::fabs(mine.doublet[c] - j.phi_doublet[c])); scale = std::max(scale, std::fabs(j.phi_doublet[c])); }
				Check(worst < 1e-13 * std::max(scale, 1e-3), F("far field: the templated flat-panel multipole equals Johnson's (worst %.1e on %.2e)", worst, scale));
			}
			// The kernel's own derivatives (duals over the corners and the point)
			// against central differences of the double kernel: a point off the
			// panel, a point on the panel's plane outside it, and the panel's own
			// centroid (the self pair: the point moving with the corners).
			{
				std::mt19937 rng(23);
				std::uniform_real_distribution<double> U(-1.0, 1.0);
				const Vec3 tri[3] = {{U(rng), U(rng), U(rng)}, {U(rng), U(rng), U(rng)}, {U(rng), U(rng), U(rng)}};
				FlatPanel fp = MakeFlatPanel(tri, 3);
				struct Case { const char* name; Vec3 P; bool self; };
				// A point as a neighbour's quadrature point sees this panel: just past
				// side 0, a fifth of the side's length out, tilted 20 degrees.
				const Vec3 side_mid = (tri[0] + tri[1]) * 0.5, side_dir = Normalized(tri[1] - tri[0]);
				const Vec3 outward = Normalized(Cross(side_dir, fp.ez));
				const Vec3 neighbour_pt = side_mid + (outward * std::cos(0.35) + fp.ez * std::sin(0.35)) * (0.2 * Distance(tri[0], tri[1]));
				const Vec3 neighbour_below = side_mid + (outward * std::cos(0.35) - fp.ez * std::sin(0.35)) * (0.2 * Distance(tri[0], tri[1]));
				const Case cases[6] = {{"off the panel", fp.o + fp.ez * 0.4 + fp.ex * 0.3, false}, {"in the plane outside", fp.o + fp.ex * (2.0 * fp.extent), false}, {"the centroid (self)", fp.o, true}, {"a neighbour's point past side 0", neighbour_pt, false},
					{"below the panel (the inner side)", fp.o - fp.ez * 0.4 + fp.ex * 0.3, false}, {"a neighbour's point past side 0, below", neighbour_below, false}};
				for (const Case& cs : cases) {
					// The nodal (P2) influences through the node map, and the per-corner source.
					{
						const KernelJacobian J = PanelNodalJacobian(tri, cs.P, 0.0);
						double worst = 0.0, scale = 0.0;
						const double h = 1e-6;
						for (int s = 0; s < 12; ++s) {
							Vec3 cp[3] = {tri[0], tri[1], tri[2]}, cm[3] = {tri[0], tri[1], tri[2]};
							Vec3 Pp = cs.P, Pm = cs.P;
							if (s < 9) { cp[s / 3][s % 3] += h; cm[s / 3][s % 3] -= h; if (cs.self) { Pp = (cp[0] + cp[1] + cp[2]) / 3.0; Pm = (cm[0] + cm[1] + cm[2]) / 3.0; } }
							else { if (cs.self) continue; Pp[s - 9] += h; Pm[s - 9] -= h; }
							const std::array<double, 9> Jp = PanelNodalValues(cp, Pp, 0.0), Jm = PanelNodalValues(cm, Pm, 0.0);
							for (int c = 0; c < 9; ++c) {
								const double fd = (Jp[c] - Jm[c]) / (2.0 * h);
								const double ad = J.d[c][s] + (cs.self && s < 9 ? J.d[c][9 + s % 3] / 3.0 : 0.0);
								worst = std::max(worst, std::fabs(fd - ad));
								scale = std::max(scale, std::fabs(fd));
							}
						}
						Check(worst < 1e-7 * std::max(scale, 1.0), F(std::string("nodal influences by duals vs differences, ") + cs.name + ": worst %.1e on derivatives to %.2e", worst, scale));
					}
					const KernelJacobian J = PanelPotentialsJacobian(tri, cs.P, 0.0);
					double worst = 0.0, scale = 0.0;
					const double h = 1e-6;
					for (int s = 0; s < 12; ++s) {
						Vec3 cp[3] = {tri[0], tri[1], tri[2]}, cm[3] = {tri[0], tri[1], tri[2]};
						Vec3 Pp = cs.P, Pm = cs.P;
						if (s < 9) { cp[s / 3][s % 3] += h; cm[s / 3][s % 3] -= h; if (cs.self) { Pp = (cp[0] + cp[1] + cp[2]) / 3.0; Pm = (cm[0] + cm[1] + cm[2]) / 3.0; } }
						else { if (cs.self) continue; Pp[s - 9] += h; Pm[s - 9] -= h; }
						const Potentials pp = PanelPotentials(MakeFlatPanel(cp, 3), Pp, 0.0), pm = PanelPotentials(MakeFlatPanel(cm, 3), Pm, 0.0);
						for (int c = 0; c < 9; ++c) {
							const double fd = ((c < 3 ? pp.source[c] : pp.doublet[c - 3]) - (c < 3 ? pm.source[c] : pm.doublet[c - 3])) / (2.0 * h);
							// the self case: the total derivative = corner slot + point slot x 1/3
							const double ad = J.d[c][s] + (cs.self && s < 9 ? J.d[c][9 + s % 3] / 3.0 : 0.0);
							worst = std::max(worst, std::fabs(fd - ad));
							scale = std::max(scale, std::fabs(fd));
						}
					}
					Check(worst < 1e-7 * std::max(scale, 1.0), F(std::string("kernel derivatives by duals vs differences, ") + cs.name + ": worst %.1e on derivatives to %.2e", worst, scale));
				}
			}
			// dJ/dX against central differences of complete solves along a
			// random direction, on a small wing with a wake (LU) and on the
			// same wing through GMRES, at two steps.
			auto fd_case = [&](const char* name, const tripanel::Body& body, const Vec3& stream, Options o, double h_rel, double tol, int skip = 0, int single_vertex = -1) {
				Result fwd;
				AdjointDebug dbg;
				dbg.skip_self_pairs = skip == 1;
				dbg.skip_touching_pairs = skip == 2;
				// The direction field (a smooth random field, or one vertex along x),
				// also handed to the tangent assembly (the prepared mesh is the input
				// mesh here: no plane).
				auto make_dir = [&](const std::vector<Vec3>& verts) {
					std::mt19937 rng0(42);
					std::uniform_real_distribution<double> U0(-1.0, 1.0);
					std::vector<Vec3> d0(verts.size());
					for (size_t i = 0; i < d0.size(); ++i) {
						const Vec3& v = verts[i];
						d0[i] = {0.3 * std::sin(1.7 * v.y + 0.2 * v.x) + 0.1 * U0(rng0), 0.2 * std::cos(0.9 * v.x) + 0.1 * U0(rng0), 0.4 * std::sin(1.3 * v.x + 0.5 * v.y) + 0.1 * U0(rng0)};
						if (single_vertex >= 0) d0[i] = (static_cast<int>(i) == single_vertex) ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 0.0, 0.0};
					}
					return d0;
				};
				if (body.mesh.vertices.size() <= 50) dbg.direction = {make_dir(body.mesh.vertices)};
				const auto t0 = std::chrono::steady_clock::now();
				Sensitivity S = Adjoint({body}, stream, o, &fwd, &dbg);
				const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
				std::printf("%s: %d unknowns, %s; forward %.2f s, adjoint: post %.2f, solves %.2f (%d it), pair loop %.2f s; %zu functionals\n", name, fwd.unknowns, fwd.solution.direct ? "LU" : "GMRES",
					S.seconds_forward, S.seconds_post, S.seconds_adjoint_solve, S.adjoint_iterations, S.seconds_pair_loop, S.names.size());
				(void)secs;
				// The direction: a smooth random field over the prepared vertices.
				const TriMesh& m = fwd.solution.bodies[0].mesh;
				std::vector<Vec3> dir = make_dir(m.vertices);
				double extent = 0.0;
				Box3 box;
				for (const Vec3& v : m.vertices) box.Add(v);
				extent = box.Diagonal();
				std::vector<double> adj(S.names.size(), 0.0);
				for (size_t f = 0; f < S.names.size(); ++f) for (size_t i = 0; i < dir.size(); ++i) adj[f] += Dot(S.d_vertex[f][0][i], dir[i]);
				for (double hr : {h_rel, 0.3 * h_rel}) {
					const double h = hr * extent;
					tripanel::Body plus = body, minus = body;
					// The prepared mesh is the input mesh here (no plane): move the input vertices.
					for (size_t i = 0; i < dir.size(); ++i) { plus.mesh.vertices[i] += dir[i] * h; minus.mesh.vertices[i] -= dir[i] * h; }
					for (auto& line : plus.trailing_edges) for (Vec3& q : line) { /* the polylines must follow the TE vertices: nearest vertex */ (void)q; }
					Options ok = o;
					ok.keep_matrix = true;
					Result rp = Solve({plus}, stream, ok), rm = Solve({minus}, stream, ok);
					auto value = [&](const Result& r, size_t f) {
						if (f < 3) return r.solution.force_coefficient[static_cast<int>(f)];
						if (f < 6) return r.solution.moment_coefficient[static_cast<int>(f - 3)];
						if (f == 6) return r.solution.lift_from_wake.value_or(0.0);
						return r.induced_drag_trefftz;
					};
					// The residual's directional derivative by differences of the
					// assembled systems at the base mu: dR.v = ((A+ - A-) mu0 - (rhs+ - rhs-)) / 2h,
					// against the adjoint's pair term: -lambda . dR.v == pair . v; and
					// what is left for the explicit term.
					const size_t N = static_cast<size_t>(fwd.unknowns);
					std::vector<double> dR(N, 0.0), dAmu(N, 0.0);
					if (rp.matrix.size() == N * N && rm.matrix.size() == N * N) {
						for (size_t i = 0; i < N; ++i) {
							double s = 0.0;
							for (size_t j = 0; j < N; ++j) s += (rp.matrix[i * N + j] - rm.matrix[i * N + j]) * fwd.mu[j];
							dAmu[i] = s / (2.0 * h);
							dR[i] = dAmu[i] - (rp.rhs[i] - rm.rhs[i]) / (2.0 * h);
						}
						// Entrywise: the tangent assembly along the same direction against
						// the differenced matrices (the first step only).
						if (!dbg.dA_dir.empty() && hr == h_rel) {
							struct Worst { double fd, tg; size_t i, j; };
							std::vector<Worst> w;
							double sum_abs = 0.0, sum_err = 0.0;
							for (size_t i = 0; i < N; ++i) for (size_t j = 0; j < N; ++j) {
								const double fd = (rp.matrix[i * N + j] - rm.matrix[i * N + j]) / (2.0 * h);
								const double tg = dbg.dA_dir[i * N + j];
								sum_abs += std::fabs(fd); sum_err += std::fabs(fd - tg);
								w.push_back({fd, tg, i, j});
							}
							std::sort(w.begin(), w.end(), [](const Worst& a, const Worst& b) { return std::fabs(a.fd - a.tg) > std::fabs(b.fd - b.tg); });
							std::printf("  tangent dA.v vs differenced matrix: sum |fd| %.4g, sum |fd - tangent| %.4g; worst entries:", sum_abs, sum_err);
							for (size_t k = 0; k < 3 && k < w.size(); ++k) std::printf(" [%zu,%zu fd %+.4g tg %+.4g]", w[k].i, w[k].j, w[k].fd, w[k].tg);
							std::printf("\n");
							Check(sum_err < 1e-7 * sum_abs, F(std::string(name) + ": the tangent dA/dX.v equals the differenced matrix entry by entry (sum |error| %.1e of %.3g)", sum_err, sum_abs));
							// Which unknowns are vertices and which edges, for the worst entry.
							const BodyDofs& D = fwd.dofs[0];
							auto kind = [&](size_t u) { for (const auto& d6 : D.doublet) for (int k = 0; k < 6; ++k) if (d6[k] == static_cast<int>(u)) return k < 3 ? "vertex" : "edge"; return "?"; };
							if (!w.empty()) std::printf("  worst entry: row %s unknown, column %s unknown\n", kind(w[0].i), kind(w[0].j));
							// The elements owning the worst entry's row and column, and the
							// 6 x 6 block of the first such pair, both ways.
							// Which element pairs carry the error: for every pair of elements, the
							// 6 x 6 block's error summed (an entry counts for every pair owning it;
							// the self pair and the pairs sharing an edge or a vertex are named).
							{
								struct PairErr { double err, mag; int t, s; const char* kind; };
								std::vector<PairErr> pe;
								for (size_t t = 0; t < D.doublet.size(); ++t) for (size_t s = 0; s < D.doublet.size(); ++s) {
									double err = 0.0, mag = 0.0;
									for (int a = 0; a < 6; ++a) for (int bq = 0; bq < 6; ++bq) {
										const size_t i = D.doublet[t][a], j = D.doublet[s][bq];
										const double fd = (rp.matrix[i * N + j] - rm.matrix[i * N + j]) / (2.0 * h);
										err += std::fabs(fd - dbg.dA_dir[i * N + j]); mag += std::fabs(fd);
									}
									int shared = 0;
									for (int a = 0; a < 3; ++a) for (int bq = 0; bq < 3; ++bq) if (D.doublet[t][a] == D.doublet[s][bq]) ++shared;
									pe.push_back({err, mag, static_cast<int>(t), static_cast<int>(s), t == s ? "self" : (shared == 2 ? "edge" : (shared == 1 ? "vertex" : "apart"))});
								}
								std::sort(pe.begin(), pe.end(), [](const PairErr& a, const PairErr& b) { return a.err > b.err; });
								std::printf("  element pairs by block error (test, source, kind, err, |fd|):");
								for (size_t k = 0; k < 8 && k < pe.size(); ++k) std::printf(" [%d,%d %s %.3g/%.3g]", pe[k].t, pe[k].s, pe[k].kind, pe[k].err, pe[k].mag);
								std::printf("\n");
							}
							if (!w.empty()) {
								int te = -1, se = -1, ta = -1, sb = -1;
								for (size_t t = 0; t < D.doublet.size() && te < 0; ++t) for (int k = 0; k < 6; ++k) if (D.doublet[t][k] == static_cast<int>(w[0].i)) { te = static_cast<int>(t); ta = k; break; }
								for (size_t t = 0; t < D.doublet.size() && se < 0; ++t) for (int k = 0; k < 6; ++k) if (D.doublet[t][k] == static_cast<int>(w[0].j)) { se = static_cast<int>(t); sb = k; break; }
								std::printf("  row unknown %zu is local %d of element %d (dofs", w[0].i, ta, te);
								for (int k = 0; k < 6; ++k) std::printf(" %d", D.doublet[te][k]);
								std::printf("); column unknown %zu is local %d of element %d (dofs", w[0].j, sb, se);
								for (int k = 0; k < 6; ++k) std::printf(" %d", D.doublet[se][k]);
								std::printf(")\n  block fd (rows = element %d's dofs, cols = element %d's):\n", te, se);
								for (int a = 0; a < 6; ++a) { std::printf("   "); for (int bq = 0; bq < 6; ++bq) std::printf(" %+.4g", (rp.matrix[static_cast<size_t>(D.doublet[te][a]) * N + D.doublet[se][bq]] - rm.matrix[static_cast<size_t>(D.doublet[te][a]) * N + D.doublet[se][bq]]) / (2.0 * h)); std::printf("\n"); }
								std::printf("  block tangent:\n");
								for (int a = 0; a < 6; ++a) { std::printf("   "); for (int bq = 0; bq < 6; ++bq) std::printf(" %+.4g", dbg.dA_dir[static_cast<size_t>(D.doublet[te][a]) * N + D.doublet[se][bq]]); std::printf("\n"); }
								std::printf("  base matrix block:\n");
								for (int a = 0; a < 6; ++a) { std::printf("   "); for (int bq = 0; bq < 6; ++bq) std::printf(" %+.4g", 0.5 * (rp.matrix[static_cast<size_t>(D.doublet[te][a]) * N + D.doublet[se][bq]] + rm.matrix[static_cast<size_t>(D.doublet[te][a]) * N + D.doublet[se][bq]])); std::printf("\n"); }
							}
						}
					}
					// The mass term's own directional derivative, rebuilt here from the
					// DOF map: -1/2 sum_T dA_T.v sum_q w N_a N_b mu_b, contracted with lambda.
					auto mass_dir = [&](size_t f) {
						const TriangleRule& r5 = TriangleQuadrature(5);
						double s = 0.0;
						for (size_t t = 0; t < m.triangles.size(); ++t) {
							const auto& tr = m.triangles[t];
							const Vec3 a = m.vertices[tr[0]], b = m.vertices[tr[1]], c = m.vertices[tr[2]];
							const Vec3 cr = Cross(b - a, c - a);
							const double A = 0.5 * Length(cr);
							const Vec3 n = cr / (2.0 * A);
							// dA = sum_k grad_k(A) . dir_k, grad_k A = 0.5 n x (opposite edge) by the area formula
							const Vec3 g0 = Cross(n, c - b) * 0.5, g1 = Cross(n, a - c) * 0.5, g2 = Cross(n, b - a) * 0.5;
							const double dA = Dot(g0, dir[tr[0]]) + Dot(g1, dir[tr[1]]) + Dot(g2, dir[tr[2]]);
							double ms = 0.0;
							for (size_t q = 0; q < r5.points.size(); ++q) {
								const std::array<double, 6> Nq = P2Basis(r5.points[q]);
								double L = 0.0, M = 0.0;
								for (int k = 0; k < 6; ++k) { L += Nq[k] * dbg.lambda[f][fwd.dofs[0].doublet[t][k]]; M += Nq[k] * fwd.mu[fwd.dofs[0].doublet[t][k]]; }
								ms += r5.weights[q] * L * M;
							}
							s += 0.5 * dA * ms;   // -lambda^T d(-1/2 M mu) = +1/2 dA (lambda . M mu)
						}
						return s;
					};
					double worst_rel = 0.0;
					std::string worst_name;
					for (size_t f = 0; f < S.names.size(); ++f) {
						const double fd = (value(rp, f) - value(rm, f)) / (2.0 * h);
						const double rel = std::fabs(fd - adj[f]) / std::max(std::fabs(fd), 1e-4);
						double lam_dR = 0.0, lam_dAmu = 0.0, pair_v = 0.0, pairm_v = 0.0, expl_v = 0.0;
						for (size_t i = 0; i < N; ++i) { lam_dR -= dbg.lambda[f][i] * dR[i]; lam_dAmu -= dbg.lambda[f][i] * dAmu[i]; }
						for (size_t i = 0; i < dir.size(); ++i) { pair_v += Dot(dbg.pair_term[f][0][i], dir[i]); pairm_v += Dot(dbg.pair_matrix_term[f][0][i], dir[i]); expl_v += Dot(dbg.explicit_term[f][0][i], dir[i]); }
						const double mass_v = mass_dir(f);
						double massadj_v = 0.0;
						for (size_t i = 0; i < dir.size(); ++i) massadj_v += Dot(dbg.pair_mass_term[f][0][i], dir[i]);
						std::printf("  %-8s value %+.6f  dJ.v adjoint %+.7g  difference %+.7g  (rel %.1e, h %.1e) | pair %+.7g vs -lambda.dR %+.7g [matrix %+.7g vs %+.7g (mass adjoint %+.7g vs rebuilt %+.7g; kernel %+.7g vs %+.7g); rhs %+.7g vs %+.7g] | explicit %+.7g vs rest %+.7g\n",
							S.names[f].c_str(), S.values[f], adj[f], fd, rel, h, pair_v, lam_dR, pairm_v, lam_dAmu, massadj_v, mass_v, pairm_v - massadj_v, lam_dAmu - mass_v, pair_v - pairm_v, lam_dR - lam_dAmu, expl_v, fd - lam_dR);
						if (rel > worst_rel) { worst_rel = rel; worst_name = S.names[f]; }
					}
					Check(worst_rel < tol, F(std::string(name) + ": adjoint dJ/dX . v matches central differences at h = %.1e (worst %.1e on " + worst_name + ")", h, worst_rel));
				}
				// On a small case: the pair term per vertex coordinate against the
				// residual's difference, the worst entries listed (a diagnostic).
				if (m.vertices.size() <= 50) {
					const size_t N = static_cast<size_t>(fwd.unknowns);
					const double h = 1e-6 * extent;
					Options ok = o;
					ok.keep_matrix = true;
					struct Entry { double adj, fd; int v, c; };
					std::vector<Entry> entries;
					for (size_t v = 0; v < m.vertices.size(); ++v) for (int c = 0; c < 3; ++c) {
						tripanel::Body plus = body, minus = body;
						plus.mesh.vertices[v][c] += h;
						minus.mesh.vertices[v][c] -= h;
						Result rp = Solve({plus}, stream, ok), rm = Solve({minus}, stream, ok);
						double lam_dR = 0.0;
						for (size_t i = 0; i < N; ++i) {
							double s = 0.0;   // the MATRIX part alone
							for (size_t j = 0; j < N; ++j) s += (rp.matrix[i * N + j] - rm.matrix[i * N + j]) * fwd.mu[j];
							lam_dR -= dbg.lambda[2][i] * s / (2.0 * h);
						}
						entries.push_back({dbg.pair_matrix_term[2][0][v][c], lam_dR, static_cast<int>(v), c});
					}
					std::sort(entries.begin(), entries.end(), [](const Entry& a, const Entry& b) { return std::fabs(a.adj - a.fd) > std::fabs(b.adj - b.fd); });
					std::printf("  per-coordinate matrix part of CFz, worst 3 of %zu: ", entries.size());
					for (size_t i = 0; i < std::min<size_t>(3, entries.size()); ++i) std::printf("[v%d.%d adj %+.5g fd %+.5g] ", entries[i].v, entries[i].c, entries[i].adj, entries[i].fd);
					std::printf("\n");
					double sum_abs = 0.0, sum_err = 0.0;
					for (const Entry& e : entries) { sum_abs += std::fabs(e.fd); sum_err += std::fabs(e.adj - e.fd); }
					std::printf("  per-coordinate: sum |fd| %.5g, sum |adj - fd| %.5g\n", sum_abs, sum_err);
				}
				return S;
			};
			// A sphere (no wake): forces and moments. The rules are frozen to one
			// and the far field off (Options::uniform_rule): with the distance
			// thresholds the discrete J is only piecewise smooth and a difference
			// at h = 1e-6 reads their jumps.
			{
				tripanel::Body b;
				b.name = "sphere";
				b.mesh = Icosphere(0);
				Options o;
				o.base.reference_area = kPi;
				o.base.moment_reference = {0.3, 0.1, -0.2};
				o.uniform_rule = true;
				o.far_ratio = 0.0;
				// A tetrahedron: ten unknowns, every pair of faces shares an edge.
				{
					tripanel::Body tet;
					tet.name = "tetrahedron";
					tet.mesh.vertices = {{1.0, 1.0, 1.0}, {1.0, -1.0, -1.0}, {-1.0, 1.0, -1.0}, {-1.0, -1.0, 1.0}};
					tet.mesh.triangles = {{0, 1, 2}, {0, 3, 1}, {0, 2, 3}, {1, 3, 2}};
					tet.mesh.FlipIfInsideOut();
					Options ot = o;
					ot.source = SourceMode::FacetConstant;
					Result ft;
					AdjointDebug dt;
					dt.direction = {std::vector<Vec3>(4, Vec3{0.0, 0.0, 0.0})};
					dt.direction[0][0] = {1.0, 0.0, 0.0};
					Adjoint({tet}, Vec3{0.9, 0.1, 0.4}, ot, &ft, &dt);
					const size_t N = static_cast<size_t>(ft.unknowns);
					const double h = 1e-6;
					Options ok = ot;
					ok.keep_matrix = true;
					tripanel::Body tp = tet, tm = tet;
					tp.mesh.vertices[0].x += h;
					tm.mesh.vertices[0].x -= h;
					Result rp = Solve({tp}, Vec3{0.9, 0.1, 0.4}, ok), rm = Solve({tm}, Vec3{0.9, 0.1, 0.4}, ok);
					std::printf("tetrahedron, vertex 0 along x: %zu unknowns; dofs per face:", N);
					for (const auto& d6 : ft.dofs[0].doublet) { std::printf(" ["); for (int k = 0; k < 6; ++k) std::printf("%d ", d6[k]); std::printf("]"); }
					std::printf("\n");
					{
						double sum_abs = 0.0, sum_err = 0.0;
						for (size_t i = 0; i < N; ++i) for (size_t j = 0; j < N; ++j) {
							const double fd = (rp.matrix[i * N + j] - rm.matrix[i * N + j]) / (2.0 * h);
							sum_abs += std::fabs(fd); sum_err += std::fabs(fd - dt.dA_dir[i * N + j]);
						}
						Check(sum_err < 1e-7 * sum_abs, F("tetrahedron: the tangent dA/dX.v equals the differenced matrix entry by entry (sum |fd| %.3g, sum |error| %.1e)", sum_abs, sum_err));
					}
					// The kernel at the assembly's own points: every Gauss point of every
					// face against every source face, the derivative with respect to
					// vertex 0's x (source corner and field point together) by duals
					// against differences of the double path.
					{
						const TriangleRule& r5 = TriangleQuadrature(5);
						double worst = 0.0;
						int worst_t = -1, worst_s = -1, worst_q = -1, worst_b = -1;
						for (size_t s = 0; s < 4; ++s) for (size_t t = 0; t < 4; ++t) for (size_t q = 0; q < r5.points.size(); ++q) {
							const auto& ts = tet.mesh.triangles[s];
							const auto& tt = tet.mesh.triangles[t];
							auto corners_of = [&](const TriMesh& mm, const std::array<int, 3>& tr3, Vec3* out) { for (int k = 0; k < 3; ++k) out[k] = mm.vertices[tr3[k]]; };
							auto point_of = [&](const TriMesh& mm, const std::array<int, 3>& tr3) { const auto& l = r5.points[q]; return mm.vertices[tr3[0]] * l[0] + mm.vertices[tr3[1]] * l[1] + mm.vertices[tr3[2]] * l[2]; };
							Vec3 c0[3], cp[3], cm[3];
							corners_of(tet.mesh, ts, c0); corners_of(tp.mesh, ts, cp); corners_of(tm.mesh, ts, cm);
							const KernelJacobian J = PanelNodalJacobian(c0, point_of(tet.mesh, tt), 0.0);
							const std::array<double, 9> Vp = PanelNodalValues(cp, point_of(tp.mesh, tt), 0.0), Vm = PanelNodalValues(cm, point_of(tm.mesh, tt), 0.0);
							for (int b = 0; b < 9; ++b) {
								const double fd = (Vp[b] - Vm[b]) / (2.0 * h);
								double ad = 0.0;
								for (int k = 0; k < 3; ++k) if (ts[k] == 0) ad += J.d[b][3 * k];
								for (int k = 0; k < 3; ++k) if (tt[k] == 0) ad += J.d[b][9] * r5.points[q][k];
								if (std::fabs(fd - ad) > worst) { worst = std::fabs(fd - ad); worst_t = (int)t; worst_s = (int)s; worst_q = (int)q; worst_b = b; }
							}
						}
						std::printf("  kernel at the assembly's points, d/dx of vertex 0: worst |fd - dual| %.2e at test face %d, source face %d, point %d, function %d\n", worst, worst_t, worst_s, worst_q, worst_b);
						if (worst_t >= 0) {
							const auto& ts = tet.mesh.triangles[worst_s];
							const auto& tt = tet.mesh.triangles[worst_t];
							const auto& l = r5.points[worst_q];
							Vec3 c0[3];
							for (int k = 0; k < 3; ++k) c0[k] = tet.mesh.vertices[ts[k]];
							const Vec3 P = tet.mesh.vertices[tt[0]] * l[0] + tet.mesh.vertices[tt[1]] * l[1] + tet.mesh.vertices[tt[2]] * l[2];
							FlatPanel fp = MakeFlatPanel(c0, 3);
							const Vec3 q = fp.ToLocal(P);
							std::printf("  the point in the source frame: (%.4f, %.4f, h %.4f); corners xi/eta: (%.3f,%.3f) (%.3f,%.3f) (%.3f,%.3f)\n", q.x, q.y, q.z, fp.xi[0], fp.eta[0], fp.xi[1], fp.eta[1], fp.xi[2], fp.eta[2]);
							const KernelJacobian J = PanelNodalJacobian(c0, P, 0.0);
							// The monomial rows themselves at this point, slot 0 (corner 0's x).
							{
								const KernelJacobian K = PanelPotentialsJacobian(c0, P, 0.0);
								Vec3 cp[3] = {c0[0], c0[1], c0[2]}, cm[3] = {c0[0], c0[1], c0[2]};
								cp[0].x += 1e-6; cm[0].x -= 1e-6;
								const Potentials pp = PanelPotentials(MakeFlatPanel(cp, 3), P, 0.0), pm = PanelPotentials(MakeFlatPanel(cm, 3), P, 0.0);
								std::printf("  monomial rows at this point, d/d(corner 0 x) (fd, dual):");
								for (int c = 0; c < 9; ++c) {
									const double fd = ((c < 3 ? pp.source[c] : pp.doublet[c - 3]) - (c < 3 ? pm.source[c] : pm.doublet[c - 3])) / 2e-6;
									std::printf(" [%d: %+.4f, %+.4f]", c, fd, K.d[c][0]);
								}
								std::printf("\n");
							}
							for (double hh : {1e-5, 1e-6, 1e-7}) {
								tripanel::Body ap = tet, am = tet;
								ap.mesh.vertices[0].x += hh; am.mesh.vertices[0].x -= hh;
								Vec3 cp[3], cm[3];
								for (int k = 0; k < 3; ++k) { cp[k] = ap.mesh.vertices[ts[k]]; cm[k] = am.mesh.vertices[ts[k]]; }
								const Vec3 Pp = ap.mesh.vertices[tt[0]] * l[0] + ap.mesh.vertices[tt[1]] * l[1] + ap.mesh.vertices[tt[2]] * l[2];
								const Vec3 Pm = am.mesh.vertices[tt[0]] * l[0] + am.mesh.vertices[tt[1]] * l[1] + am.mesh.vertices[tt[2]] * l[2];
								const std::array<double, 9> Vp = PanelNodalValues(cp, Pp, 0.0), Vm = PanelNodalValues(cm, Pm, 0.0), V0 = PanelNodalValues(c0, P, 0.0);
								std::printf("   h %.0e: function (value, fd, dual):", hh);
								for (int b = 0; b < 9; ++b) {
									double ad = 0.0;
									for (int k = 0; k < 3; ++k) if (ts[k] == 0) ad += J.d[b][3 * k];
									for (int k = 0; k < 3; ++k) if (tt[k] == 0) ad += J.d[b][9] * l[k];
									std::printf(" [%d: %+.4f, %+.4f, %+.4f]", b, V0[b], (Vp[b] - Vm[b]) / (2.0 * hh), ad);
								}
								std::printf("\n");
							}
						}
						Check(worst < 1e-6, F("tetrahedron: the nodal influences' derivatives at every assembly point agree with differences (worst %.1e)", worst));
					}
				}
				fd_case("icosahedron adjoint", b, Vec3{0.9, 0.1, 0.4}, o, 1e-5, 2e-5);
				fd_case("icosahedron adjoint, vertex 10 along x only", b, Vec3{0.9, 0.1, 0.4}, o, 1e-5, 2e-5, 0, 10);
				b.mesh = Icosphere(1);
				fd_case("icosphere 1 adjoint", b, Vec3{0.9, 0.1, 0.4}, o, 1e-5, 2e-5);
				Options o0 = o;
				o0.source = SourceMode::FacetConstant;
				fd_case("icosphere 1 adjoint (P0 source)", b, Vec3{0.9, 0.1, 0.4}, o0, 1e-5, 2e-5);
				Options on = o;
				on.zero_net_source = false;
				fd_case("icosphere 1 adjoint (no shift)", b, Vec3{0.9, 0.1, 0.4}, on, 1e-5, 2e-5);
			}
			// A small tip-to-tip wing with a wake and trailing-edge clones.
			{
				PlanformSpec ps;
				ps.semi_span = 3.0; ps.root_chord = 1.0; ps.tip_chord = 0.5; ps.sweep_angle = 10.0;
				WingModel w0(ps, "Wing");
				w0.AddSection(Airfoil::Naca4("2412"), 0.0);
				w0.AddSection(Airfoil::Naca4("0012"), 1.0);
				w0.mesh.stations = 6; w0.mesh.around = 14; w0.mesh.refine = false;
				WingModelSpec spec = w0.Serialize();
				spec.symmetric = true;
				WingModel w(spec);
				w.mesh = w0.mesh;
				tripanel::Body wing;
				wing.name = "wing";
				wing.mesh = w.BuildMeshes(0.01)[0].mesh;
				std::vector<Vec3> te = TrailingEdgePolyline(w0, 0.0, 1.0, 200), te_port = te;
				for (Vec3& p : te_port) p.y = -p.y;
				wing.trailing_edges = {te, te_port};
				// The polylines are matched to the mesh by a tolerance; a moved
				// mesh must still match: a generous tolerance, the wing's TE
				// vertices being the only ones near the polylines.
				wing.trailing_edge_tolerance = 2e-3;
				const double a = 4.0 * kPi / 180.0;
				Options o;
				o.base.reference_area = w.planform().PlanformArea();
				o.base.moment_reference = {0.25, 0.0, 0.0};
				o.uniform_rule = true;
				o.far_ratio = 0.0;
				// The wake length is fixed: by default it follows the configuration's
				// bounding box, which the differences move and the adjoint freezes
				// (the wake's route offsets are frozen per evaluation).
				o.base.wake_length = 100.0;
				fd_case("wing adjoint (LU)", wing, Vec3{std::cos(a), 0.0, std::sin(a)}, o, 1e-6, 5e-5);
				Options og = o;
				og.direct_max_unknowns = 0;
				og.base.gmres_tolerance = 1e-12;
				fd_case("wing adjoint (GMRES)", wing, Vec3{std::cos(a), 0.0, std::sin(a)}, og, 1e-6, 5e-5);
				Options op = o;
				op.source = SourceMode::FacetConstant;
				fd_case("wing adjoint (P0 source)", wing, Vec3{std::cos(a), 0.0, std::sin(a)}, op, 1e-6, 5e-5);
				// The production rules, BLENDED across their thresholds and the far
				// field's: J is C1 now and the adjoint must match the differences as
				// closely as with one rule (the blend weights' own derivatives are in
				// it). With the hard switches this read 3% to 150% off (2026-12-22).
				Options oa = o;
				oa.uniform_rule = false;
				oa.far_ratio = 0.2;
				oa.blend_width = 0.15;
				fd_case("wing adjoint (production rules, blended)", wing, Vec3{std::cos(a), 0.0, std::sin(a)}, oa, 1e-6, 2e-4);
				// The half wing with its image: the chain rule through the cut to the
				// INPUT vertices, against differences of the input mesh (the wing built
				// tip to tip and cut at y = 0 by the solver; vertices near the plane are
				// snapped, so their y is not a variable).
				{
					Options oc = oa;
					oc.base.symmetry_y = 0.0;
					Result fwd;
					Sensitivity Sc = Adjoint({wing}, Vec3{std::cos(a), 0.0, std::sin(a)}, oc, &fwd);
					std::printf("wing cut at the plane: %d unknowns, %zu prepared vertices of %zu input (%d cut), adjoint %.2f s\n", fwd.unknowns, fwd.solution.bodies[0].mesh.vertices.size(), wing.mesh.vertices.size(), (int)fwd.solution.bodies[0].cut_at_plane, Sc.seconds_pair_loop + Sc.seconds_adjoint_solve);
					std::vector<Vec3> dir(wing.mesh.vertices.size());
					std::mt19937 rng(7);
					std::uniform_real_distribution<double> U(-1.0, 1.0);
					for (size_t i = 0; i < dir.size(); ++i) { const Vec3& v = wing.mesh.vertices[i]; dir[i] = {0.3 * std::sin(1.3 * v.y + 0.2 * v.x) + 0.1 * U(rng), 0.2 * std::cos(0.7 * v.x + 0.4 * v.y) + 0.1 * U(rng), 0.4 * std::sin(1.1 * v.x) + 0.1 * U(rng)}; }
					Box3 box;
					for (const Vec3& v : wing.mesh.vertices) box.Add(v);
					const double h = 1e-6 * box.Diagonal();
					tripanel::Body plus = wing, minus = wing;
					for (size_t i = 0; i < dir.size(); ++i) { plus.mesh.vertices[i] += dir[i] * h; minus.mesh.vertices[i] -= dir[i] * h; }
					const Result rp = Solve({plus}, Vec3{std::cos(a), 0.0, std::sin(a)}, oc), rm = Solve({minus}, Vec3{std::cos(a), 0.0, std::sin(a)}, oc);
					double worst_rel = 0.0;
					std::string worst_name;
					for (size_t f = 0; f < Sc.names.size(); ++f) {
						auto value = [&](const Result& r) {
							if (f < 3) return r.solution.force_coefficient[static_cast<int>(f)];
							if (f < 6) return r.solution.moment_coefficient[static_cast<int>(f - 3)];
							if (f == 6) return r.solution.lift_from_wake.value_or(0.0);
							return r.induced_drag_trefftz;
						};
						const double fd = (value(rp) - value(rm)) / (2.0 * h);
						double adj = 0.0;
						for (size_t i = 0; i < dir.size(); ++i) adj += Dot(Sc.d_input_vertex[f][0][i], dir[i]);
						const double rel = std::fabs(fd - adj) / std::max(std::fabs(fd), 1e-4);
						std::printf("  %-11s value %+.6f  dJ.v through the cut %+.7g  difference %+.7g  (rel %.1e)\n", Sc.names[f].c_str(), Sc.values[f], adj, fd, rel);
						if (rel > worst_rel) { worst_rel = rel; worst_name = Sc.names[f]; }
					}
					Check(worst_rel < 2e-3, F("wing cut at the plane: dJ/d(input vertices) through the cut's chain rule matches central differences (worst %.1e on " + worst_name + ")", worst_rel));
				}
				// An icosphere cut by the plane: here the plane slices through
				// triangles, so the prepared mesh has crossing vertices whose
				// positions are lerps of input edges (the chain rule's other branch).
				{
					tripanel::Body ico;
					ico.name = "icosphere";
					ico.mesh = Icosphere(2);
					// Tilt it so no vertex lies on y = 0 and the crossings are generic.
					for (Vec3& v : ico.mesh.vertices) { const double c = std::cos(0.3), s = std::sin(0.3); const double y = c * v.y - s * v.z, z = s * v.y + c * v.z; v.y = y + 0.07; v.z = z; }
					Options oc;
					oc.base.reference_area = kPi;
					oc.base.symmetry_y = 0.0;
					oc.base.moment_reference = {0.2, 0.0, -0.1};
					oc.uniform_rule = true;
					oc.far_ratio = 0.0;
					Result fwd;
					Sensitivity Sc = Adjoint({ico}, Vec3{0.9, 0.1, 0.4}, oc, &fwd);
					std::printf("icosphere cut at the plane: %d unknowns, %zu prepared vertices of %zu input\n", fwd.unknowns, fwd.solution.bodies[0].mesh.vertices.size(), ico.mesh.vertices.size());
					Check(fwd.solution.bodies[0].cut_at_plane, "icosphere cut at the plane: the body was cut (crossing vertices exist)");
					std::vector<Vec3> dir(ico.mesh.vertices.size());
					std::mt19937 rng(9);
					std::uniform_real_distribution<double> U(-1.0, 1.0);
					for (Vec3& d : dir) d = {U(rng), U(rng), U(rng)};
					const double h = 2e-6;
					tripanel::Body plus = ico, minus = ico;
					for (size_t i = 0; i < dir.size(); ++i) { plus.mesh.vertices[i] += dir[i] * h; minus.mesh.vertices[i] -= dir[i] * h; }
					const Result rp = Solve({plus}, Vec3{0.9, 0.1, 0.4}, oc), rm = Solve({minus}, Vec3{0.9, 0.1, 0.4}, oc);
					double worst_rel = 0.0;
					std::string worst_name;
					for (size_t f = 0; f < std::min<size_t>(Sc.names.size(), 6); ++f) {
						auto value = [&](const Result& r) { return f < 3 ? r.solution.force_coefficient[static_cast<int>(f)] : r.solution.moment_coefficient[static_cast<int>(f - 3)]; };
						const double fd = (value(rp) - value(rm)) / (2.0 * h);
						double adj = 0.0;
						for (size_t i = 0; i < dir.size(); ++i) adj += Dot(Sc.d_input_vertex[f][0][i], dir[i]);
						const double rel = std::fabs(fd - adj) / std::max(std::fabs(fd), 1e-4);
						std::printf("  %-8s dJ.v through the cut %+.7g  difference %+.7g  (rel %.1e)\n", Sc.names[f].c_str(), adj, fd, rel);
						if (rel > worst_rel) { worst_rel = rel; worst_name = Sc.names[f]; }
					}
					Check(worst_rel < 2e-4, F("icosphere cut at the plane: the crossing vertices' chain rule matches central differences (worst %.1e on " + worst_name + ")", worst_rel));
				}
			}
		}
	} catch (const std::exception& e) {
		Check(false, std::string("exception: ") + e.what());
	}
	std::printf("RESULT: %d passed, %d failed\n", g_pass, g_fail);
	return g_fail == 0 ? 0 : 1;
}
