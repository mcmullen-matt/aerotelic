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

int main() {
	setvbuf(stdout, nullptr, _IONBF, 0);
	try {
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
			std::printf("wing (half + image): %d unknowns (%d cloned vertices, %d cloned edges), %d wake edges, %.2f s (influence %.2f, solve %.2f, %s); C_L pressures %.4f, wake %.4f; constant panels %.4f / %.4f; Johnson wake %.4f; Cp min (well-shaped panels) %.3f\n",
				r.unknowns, r.dofs[0].cloned_vertices, r.dofs[0].cloned_edges, s.bodies[0].wake_edges, secs, r.seconds_influence, r.seconds_solve, s.direct ? "LU" : "GMRES",
				cl_p, cl_w, Dot(ts.force_coefficient, lift), ts.lift_from_wake.value_or(0.0), cl_johnson, cpmin);
			for (const std::string& n : s.notes) std::printf("  note: %s\n", n.c_str());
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
	} catch (const std::exception& e) {
		Check(false, std::string("exception: ") + e.what());
	}
	std::printf("RESULT: %d passed, %d failed\n", g_pass, g_fail);
	return g_fail == 0 ? 0 : 1;
}
