#include "aerotelic/galerkin_panel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include "aerotelic/parallel.hpp"

namespace aerotelic::galerkin {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kFourPi = 4.0 * kPi;

// ---------------------------------------------------------------------------
// Quadrature on the triangle (Dunavant 1985), barycentric, weights to one
// ---------------------------------------------------------------------------

void AddOrbit(TriangleRule& r, double a, double b, double c, double w) {
	// The distinct permutations of (a, b, c).
	std::array<std::array<double, 3>, 6> perms = {{{a, b, c}, {a, c, b}, {b, a, c}, {b, c, a}, {c, a, b}, {c, b, a}}};
	for (const auto& p : perms) {
		bool seen = false;
		for (const auto& q : r.points) if (std::fabs(q[0] - p[0]) < 1e-15 && std::fabs(q[1] - p[1]) < 1e-15 && std::fabs(q[2] - p[2]) < 1e-15) { seen = true; break; }
		if (seen) continue;
		r.points.push_back(p);
		r.weights.push_back(w);
	}
}

TriangleRule MakeRule(int degree) {
	TriangleRule r;
	switch (degree) {
		case 1: AddOrbit(r, 1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0, 1.0); break;
		case 2: AddOrbit(r, 2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0, 1.0 / 3.0); break;
		case 4:
			AddOrbit(r, 1.0 - 2.0 * 0.445948490915965, 0.445948490915965, 0.445948490915965, 0.223381589678011);
			AddOrbit(r, 1.0 - 2.0 * 0.091576213509771, 0.091576213509771, 0.091576213509771, 0.109951743655322);
			break;
		case 5:
			AddOrbit(r, 1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0, 0.225);
			AddOrbit(r, 1.0 - 2.0 * 0.470142064105115, 0.470142064105115, 0.470142064105115, 0.132394152788506);
			AddOrbit(r, 1.0 - 2.0 * 0.101286507323456, 0.101286507323456, 0.101286507323456, 0.125939180544827);
			break;
		case 6:
			AddOrbit(r, 1.0 - 2.0 * 0.249286745170910, 0.249286745170910, 0.249286745170910, 0.116786275726379);
			AddOrbit(r, 1.0 - 2.0 * 0.063089014491502, 0.063089014491502, 0.063089014491502, 0.050844906370207);
			AddOrbit(r, 0.053145049844817, 0.310352451033784, 0.636502499121399, 0.082851075618374);
			break;
		default: throw std::invalid_argument("galerkin: no triangle rule of degree " + std::to_string(degree));
	}
	return r;
}

// The degree-5 rule on the 4^k sub-triangles of midpoint subdivision.
TriangleRule SubdividedRule(int k) {
	const TriangleRule& base = TriangleQuadrature(5);
	struct Tri { std::array<double, 3> a, b, c; };
	std::vector<Tri> tris = {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
	for (int level = 0; level < k; ++level) {
		std::vector<Tri> next;
		for (const Tri& t : tris) {
			auto mid = [](const std::array<double, 3>& p, const std::array<double, 3>& q) { return std::array<double, 3>{0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1]), 0.5 * (p[2] + q[2])}; };
			const auto ab = mid(t.a, t.b), bc = mid(t.b, t.c), ca = mid(t.c, t.a);
			next.push_back({t.a, ab, ca});
			next.push_back({ab, t.b, bc});
			next.push_back({ca, bc, t.c});
			next.push_back({ab, bc, ca});
		}
		tris.swap(next);
	}
	TriangleRule r;
	const double scale = 1.0 / static_cast<double>(tris.size());
	for (const Tri& t : tris) {
		for (size_t q = 0; q < base.points.size(); ++q) {
			const auto& l = base.points[q];
			std::array<double, 3> p{};
			for (int i = 0; i < 3; ++i) p[i] = l[0] * t.a[i] + l[1] * t.b[i] + l[2] * t.c[i];
			r.points.push_back(p);
			r.weights.push_back(base.weights[q] * scale);
		}
	}
	return r;
}

// ---------------------------------------------------------------------------
// Dense solvers (the constant-panel code's, copied: file-local there)
// ---------------------------------------------------------------------------

double SolveLu(std::vector<double>& A, std::vector<double>& b, int n, int threads) {
	double pmin = std::numeric_limits<double>::infinity(), pmax = 0.0;
	for (int k = 0; k < n; ++k) {
		int p = k;
		double best = std::fabs(A[static_cast<size_t>(k) * n + k]);
		for (int i = k + 1; i < n; ++i) {
			const double v = std::fabs(A[static_cast<size_t>(i) * n + k]);
			if (v > best) { best = v; p = i; }
		}
		if (best <= 0.0) throw std::runtime_error("galerkin: the influence matrix is singular");
		pmin = std::min(pmin, best);
		pmax = std::max(pmax, best);
		if (p != k) {
			for (int j = 0; j < n; ++j) std::swap(A[static_cast<size_t>(k) * n + j], A[static_cast<size_t>(p) * n + j]);
			std::swap(b[k], b[p]);
		}
		const double* rowk = &A[static_cast<size_t>(k) * n];
		const double pivot = rowk[k];
		const size_t rows_below = static_cast<size_t>(n - k - 1);
		ParallelFor(rows_below, [&](size_t ii) {
			const int i = k + 1 + static_cast<int>(ii);
			double* rowi = &A[static_cast<size_t>(i) * n];
			const double f = rowi[k] / pivot;
			if (f == 0.0) return;
			rowi[k] = f;
			for (int j = k + 1; j < n; ++j) rowi[j] -= f * rowk[j];
		}, threads, 32);
	}
	for (int i = 1; i < n; ++i) {
		const double* rowi = &A[static_cast<size_t>(i) * n];
		double s = b[i];
		for (int j = 0; j < i; ++j) s -= rowi[j] * b[j];
		b[i] = s;
	}
	for (int i = n - 1; i >= 0; --i) {
		const double* rowi = &A[static_cast<size_t>(i) * n];
		double s = b[i];
		for (int j = i + 1; j < n; ++j) s -= rowi[j] * b[j];
		b[i] = s / rowi[i];
	}
	return pmax > 0.0 ? pmin / pmax : 0.0;
}

void MatVec(const std::vector<double>& A, const std::vector<double>& x, std::vector<double>& y, int n, int threads) {
	ParallelFor(static_cast<size_t>(n), [&](size_t i) {
		const double* row = &A[i * n];
		double s = 0.0;
		for (int j = 0; j < n; ++j) s += row[j] * x[j];
		y[i] = s;
	}, threads, 16);
}

double SolveGmres(const std::vector<double>& A, const std::vector<double>& b, std::vector<double>& x, int n, int threads, double tol, int m, int max_iter, int& iters) {
	std::vector<double> dinv(n);
	for (int i = 0; i < n; ++i) {
		const double d = A[static_cast<size_t>(i) * n + i];
		if (std::fabs(d) < 1e-300) throw std::runtime_error("galerkin: a zero diagonal in the influence matrix");
		dinv[i] = 1.0 / d;
	}
	auto apply = [&](const std::vector<double>& y, std::vector<double>& out) {
		std::vector<double> t(n);
		for (int i = 0; i < n; ++i) t[i] = dinv[i] * y[i];
		MatVec(A, t, out, n, threads);
	};
	auto norm = [](const std::vector<double>& v) { double s = 0.0; for (double a : v) s += a * a; return std::sqrt(s); };
	const double bnorm = std::max(norm(b), 1e-300);
	std::vector<double> y(n, 0.0);
	for (int i = 0; i < n; ++i) y[i] = A[static_cast<size_t>(i) * n + i] * x[i];
	std::vector<double> r(n), Ay(n);
	iters = 0;
	double rel = 1.0;
	while (iters < max_iter) {
		apply(y, Ay);
		for (int i = 0; i < n; ++i) r[i] = b[i] - Ay[i];
		double beta = norm(r);
		rel = beta / bnorm;
		if (rel < tol) break;
		std::vector<std::vector<double>> V;
		V.push_back(r);
		for (double& a : V[0]) a /= beta;
		std::vector<double> H(static_cast<size_t>(m + 1) * m, 0.0);
		std::vector<double> cs(m), sn(m), g(m + 1, 0.0);
		g[0] = beta;
		int k = 0;
		for (; k < m && iters < max_iter; ++k, ++iters) {
			std::vector<double> w(n);
			apply(V[k], w);
			for (int i = 0; i <= k; ++i) {
				double h = 0.0;
				for (int q = 0; q < n; ++q) h += w[q] * V[i][q];
				H[static_cast<size_t>(i) * m + k] = h;
				for (int q = 0; q < n; ++q) w[q] -= h * V[i][q];
			}
			const double hn = norm(w);
			H[static_cast<size_t>(k + 1) * m + k] = hn;
			if (hn > 1e-300) { for (double& a : w) a /= hn; }
			V.push_back(w);
			for (int i = 0; i < k; ++i) {
				const double a = H[static_cast<size_t>(i) * m + k], bb = H[static_cast<size_t>(i + 1) * m + k];
				H[static_cast<size_t>(i) * m + k] = cs[i] * a + sn[i] * bb;
				H[static_cast<size_t>(i + 1) * m + k] = -sn[i] * a + cs[i] * bb;
			}
			const double a = H[static_cast<size_t>(k) * m + k], bb = H[static_cast<size_t>(k + 1) * m + k];
			const double rr = std::hypot(a, bb);
			cs[k] = rr > 0.0 ? a / rr : 1.0;
			sn[k] = rr > 0.0 ? bb / rr : 0.0;
			H[static_cast<size_t>(k) * m + k] = rr;
			H[static_cast<size_t>(k + 1) * m + k] = 0.0;
			const double gk = g[k];
			g[k] = cs[k] * gk;
			g[k + 1] = -sn[k] * gk;
			rel = std::fabs(g[k + 1]) / bnorm;
			if (rel < tol) { ++k; ++iters; break; }
		}
		std::vector<double> coef(k, 0.0);
		for (int i = k - 1; i >= 0; --i) {
			double s = g[i];
			for (int j = i + 1; j < k; ++j) s -= H[static_cast<size_t>(i) * m + j] * coef[j];
			const double d = H[static_cast<size_t>(i) * m + i];
			coef[i] = std::fabs(d) > 1e-300 ? s / d : 0.0;
		}
		for (int j = 0; j < k; ++j) for (int q = 0; q < n; ++q) y[q] += coef[j] * V[j][q];
		if (rel < tol) break;
	}
	apply(y, Ay);
	for (int i = 0; i < n; ++i) r[i] = b[i] - Ay[i];
	rel = norm(r) / bnorm;
	for (int i = 0; i < n; ++i) x[i] = dinv[i] * y[i];
	return rel;
}

// ---------------------------------------------------------------------------
// Small dense inverse (6 x 6 at most), Gauss-Jordan with pivoting
// ---------------------------------------------------------------------------

template <int N>
bool Invert(double (&a)[N][N]) {
	double inv[N][N];
	for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) inv[i][j] = i == j ? 1.0 : 0.0;
	for (int c = 0; c < N; ++c) {
		int p = c;
		for (int r = c + 1; r < N; ++r) if (std::fabs(a[r][c]) > std::fabs(a[p][c])) p = r;
		if (std::fabs(a[p][c]) < 1e-300) return false;
		if (p != c) for (int j = 0; j < N; ++j) { std::swap(a[c][j], a[p][j]); std::swap(inv[c][j], inv[p][j]); }
		const double d = 1.0 / a[c][c];
		for (int j = 0; j < N; ++j) { a[c][j] *= d; inv[c][j] *= d; }
		for (int r = 0; r < N; ++r) {
			if (r == c) continue;
			const double f = a[r][c];
			if (f == 0.0) continue;
			for (int j = 0; j < N; ++j) { a[r][j] -= f * a[c][j]; inv[r][j] -= f * inv[c][j]; }
		}
	}
	for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) a[i][j] = inv[i][j];
	return true;
}

// The distance from P to the triangle (a, b, c) (Ericson, Real-Time
// Collision Detection, 5.1.5).
double PointTriangleDistance(const Vec3& P, const Vec3& a, const Vec3& b, const Vec3& c) {
	const Vec3 ab = b - a, ac = c - a, ap = P - a;
	const double d1 = Dot(ab, ap), d2 = Dot(ac, ap);
	if (d1 <= 0.0 && d2 <= 0.0) return Length(ap);
	const Vec3 bp = P - b;
	const double d3 = Dot(ab, bp), d4 = Dot(ac, bp);
	if (d3 >= 0.0 && d4 <= d3) return Length(bp);
	const double vc = d1 * d4 - d3 * d2;
	if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) { const double v = d1 / (d1 - d3); return Length(P - (a + ab * v)); }
	const Vec3 cp = P - c;
	const double d5 = Dot(ab, cp), d6 = Dot(ac, cp);
	if (d6 >= 0.0 && d5 <= d6) return Length(cp);
	const double vb = d5 * d2 - d1 * d6;
	if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) { const double w = d2 / (d2 - d6); return Length(P - (a + ac * w)); }
	const double va = d3 * d6 - d5 * d4;
	if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) { const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); return Length(P - (b + (c - b) * w)); }
	const double denom = 1.0 / (va + vb + vc);
	const double v = vb * denom, w = vc * denom;
	return Length(P - (a + ab * v + ac * w));
}

// The distance from P to a flat panel's polygon (a triangle, or a
// parallelogram as two triangles).
double PointPanelDistance(const Vec3& P, const FlatPanel& p) {
	const double d0 = PointTriangleDistance(P, p.corner[0], p.corner[1], p.corner[2]);
	if (p.n == 3) return d0;
	return std::min(d0, PointTriangleDistance(P, p.corner[0], p.corner[2], p.corner[3]));
}

// Monomials of the panel frame: 1, xi, eta, xi^2/2, xi eta, eta^2/2.
inline void Monomials6(double xi, double eta, double* m) {
	m[0] = 1.0; m[1] = xi; m[2] = eta; m[3] = 0.5 * xi * xi; m[4] = xi * eta; m[5] = 0.5 * eta * eta;
}

// ---------------------------------------------------------------------------
// The source panels of the assembly
// ---------------------------------------------------------------------------

// A body triangle (or its image) as a source: its frame, its six unknowns,
// the nodal-to-monomial map C (N_a = sum_c C[a][c] m_c) and the source's
// monomial coefficients.
struct SourcePanel {
	FlatPanel fp;
	int dof[6] = {-1, -1, -1, -1, -1, -1};
	double C[6][6] = {};
	double sig[3] = {};   // monomial coefficients of sigma (1, xi, eta)
	int body = -1, tri = -1;
	bool image = false;
};

// A wake quad (or its image): the monomial rows of the three edge
// functions l_k(s) and the unknowns of the upper and lower side.
struct WakePanel {
	FlatPanel fp;
	int up[3] = {-1, -1, -1}, lo[3] = {-1, -1, -1};
	double c[3][6] = {};
};

bool FillDoubletMap(SourcePanel& sp, const Vec3* world_nodes /* 3 vertices then 3 midpoints */) {
	double V[6][6];
	for (int k = 0; k < 6; ++k) {
		const Vec3 q = sp.fp.ToLocal(world_nodes[k]);
		Monomials6(q.x, q.y, V[k]);
	}
	// N_a(node_k) = sum_c C[a][c] V[k][c] = delta_ak  =>  C = (V^T)^-1 = (V^-1)^T.
	if (!Invert<6>(V)) return false;
	for (int a = 0; a < 6; ++a) for (int c = 0; c < 6; ++c) sp.C[a][c] = V[c][a];
	return true;
}

// sigma's monomial coefficients from its three corner values: sigma =
// sum_k s_k L_k with L_k the linear nodal functions, L_k = sum_c B[k][c] m_c.
void FillSourceCoefficients(SourcePanel& sp, const double* s) {
	double V[3][3];
	for (int k = 0; k < 3; ++k) { V[k][0] = 1.0; V[k][1] = sp.fp.xi[k]; V[k][2] = sp.fp.eta[k]; }
	if (!Invert<3>(V)) { sp.sig[0] = (s[0] + s[1] + s[2]) / 3.0; sp.sig[1] = sp.sig[2] = 0.0; return; }
	// L_k = sum_c B[k][c] m_c with B = (V^-1)^T: coef_c = sum_k B[k][c] s_k = sum_k V^-1[c][k] s_k.
	for (int c = 0; c < 3; ++c) { sp.sig[c] = 0.0; for (int k = 0; k < 3; ++k) sp.sig[c] += V[c][k] * s[k]; }
}

bool FillWakeMap(WakePanel& wp, const Vec3* corner, const double* s_at_corner) {
	// s = s0 + p xi + q eta from the first three corners.
	double V[3][3];
	for (int k = 0; k < 3; ++k) { const Vec3 q = wp.fp.ToLocal(corner[k]); V[k][0] = 1.0; V[k][1] = q.x; V[k][2] = q.y; }
	if (!Invert<3>(V)) return false;
	double s0 = 0.0, p = 0.0, q = 0.0;
	for (int k = 0; k < 3; ++k) { s0 += V[0][k] * s_at_corner[k]; p += V[1][k] * s_at_corner[k]; q += V[2][k] * s_at_corner[k]; }
	const double S1[6] = {s0, p, q, 0.0, 0.0, 0.0};
	const double S2[6] = {s0 * s0, 2.0 * s0 * p, 2.0 * s0 * q, 2.0 * p * p, 2.0 * p * q, 2.0 * q * q};
	for (int c = 0; c < 6; ++c) {
		const double one = c == 0 ? 1.0 : 0.0;
		wp.c[0][c] = one - 3.0 * S1[c] + 2.0 * S2[c];   // l_a = (1 - s)(1 - 2s)
		wp.c[1][c] = -S1[c] + 2.0 * S2[c];              // l_b = s (2s - 1)
		wp.c[2][c] = 4.0 * S1[c] - 4.0 * S2[c];         // l_m = 4 s (1 - s)
	}
	return true;
}

// ---------------------------------------------------------------------------
// Per-body unknowns
// ---------------------------------------------------------------------------

uint64_t EdgeKey(int a, int b) { return (static_cast<uint64_t>(std::min(a, b)) << 32) | static_cast<uint32_t>(std::max(a, b)); }

struct BodyTopology {
	const TriMesh* mesh = nullptr;
	int first_panel = 0;
	std::vector<std::array<int, 3>> tri_edge;          // per triangle, its edge ids for (0,1), (1,2), (2,0)
	std::vector<std::array<int, 2>> edge_tris;         // per edge, its triangles (-1 none)
	std::vector<std::array<int, 2>> edge_verts;
	std::vector<char> shedding;                        // per edge
	std::vector<std::vector<std::pair<int, int>>> vert_tris;   // per vertex, (triangle, corner)
	std::vector<Vec3> normal;                          // per triangle
	std::vector<double> area;
	std::vector<std::array<int, 3>> vert_component;    // per triangle corner, the vertex's fan component (doublet)
	std::vector<std::array<int, 3>> source_patch;      // per triangle corner, the vertex's source patch
	std::vector<Vec3> patch_normal;                    // per source patch (indexed by the patch id)
};

// Cuts the fan of every vertex into connected pieces across the edges
// `cut` says are cut; returns per (triangle, corner) the piece id, pieces
// numbered globally from `next`.
template <class CutFn>
std::vector<std::array<int, 3>> FanComponents(const BodyTopology& T, CutFn cut, int& next, int* n_split) {
	const TriMesh& m = *T.mesh;
	std::vector<std::array<int, 3>> comp(m.triangles.size(), {-1, -1, -1});
	if (n_split) *n_split = 0;
	for (size_t v = 0; v < T.vert_tris.size(); ++v) {
		const auto& fan = T.vert_tris[v];
		if (fan.empty()) continue;
		int pieces = 0;
		for (size_t s = 0; s < fan.size(); ++s) {
			if (comp[fan[s].first][fan[s].second] >= 0) continue;
			const int id = next++;
			++pieces;
			std::vector<size_t> stack{s};
			comp[fan[s].first][fan[s].second] = id;
			while (!stack.empty()) {
				const size_t cur = stack.back(); stack.pop_back();
				const int t = fan[cur].first, corner = fan[cur].second;
				// The two edges of t at this vertex: (corner, corner+1) is edge
				// `corner`, (corner-1, corner) is edge `corner+2`.
				for (int which = 0; which < 2; ++which) {
					const int e = T.tri_edge[t][which == 0 ? corner : (corner + 2) % 3];
					if (cut(e)) continue;
					const int o = T.edge_tris[e][0] == t ? T.edge_tris[e][1] : T.edge_tris[e][0];
					if (o < 0) continue;
					for (size_t k = 0; k < fan.size(); ++k) {
						if (fan[k].first != o || comp[o][fan[k].second] >= 0) continue;
						comp[o][fan[k].second] = id;
						stack.push_back(k);
					}
				}
			}
		}
		if (pieces > 1 && n_split) ++*n_split;
	}
	return comp;
}

BodyTopology BuildTopology(const TriMesh& mesh, int first_panel, const std::vector<std::array<int, 2>>& shed_edges, double tiny_area) {
	BodyTopology T;
	T.mesh = &mesh;
	T.first_panel = first_panel;
	const size_t nt = mesh.triangles.size();
	T.tri_edge.resize(nt);
	T.vert_tris.resize(mesh.vertices.size());
	T.normal.resize(nt);
	T.area.resize(nt);
	std::unordered_map<uint64_t, int> edge_of;
	edge_of.reserve(3 * nt);
	for (size_t t = 0; t < nt; ++t) {
		const auto& tr = mesh.triangles[t];
		const Vec3 cr = Cross(mesh.vertices[tr[1]] - mesh.vertices[tr[0]], mesh.vertices[tr[2]] - mesh.vertices[tr[0]]);
		T.area[t] = 0.5 * Length(cr);
		T.normal[t] = T.area[t] > tiny_area ? cr * (1.0 / (2.0 * T.area[t])) : Vec3{0.0, 0.0, 1.0};
		for (int k = 0; k < 3; ++k) {
			T.vert_tris[tr[k]].push_back({static_cast<int>(t), k});
			const int a = tr[k], b = tr[(k + 1) % 3];
			const uint64_t key = EdgeKey(a, b);
			auto it = edge_of.find(key);
			int e;
			if (it == edge_of.end()) {
				e = static_cast<int>(T.edge_tris.size());
				edge_of.emplace(key, e);
				T.edge_tris.push_back({static_cast<int>(t), -1});
				T.edge_verts.push_back({std::min(a, b), std::max(a, b)});
			} else {
				e = it->second;
				if (T.edge_tris[e][1] < 0) T.edge_tris[e][1] = static_cast<int>(t);
				// a third triangle on an edge (non-manifold): left attached to the first two
			}
			T.tri_edge[t][k] = e;
		}
	}
	T.shedding.assign(T.edge_tris.size(), 0);
	for (const auto& e : shed_edges) {
		auto it = edge_of.find(EdgeKey(e[0], e[1]));
		if (it != edge_of.end()) T.shedding[it->second] = 1;
	}
	return T;
}

} // namespace

// ---------------------------------------------------------------------------
// Public pieces: rules, basis, the flat panel and its potentials
// ---------------------------------------------------------------------------

const TriangleRule& TriangleQuadrature(int degree) {
	static const TriangleRule r1 = MakeRule(1), r2 = MakeRule(2), r4 = MakeRule(4), r5 = MakeRule(5), r6 = MakeRule(6);
	switch (degree) {
		case 1: return r1;
		case 2: return r2;
		case 4: return r4;
		case 5: return r5;
		case 6: return r6;
		default: throw std::invalid_argument("galerkin: no triangle rule of degree " + std::to_string(degree));
	}
}

std::array<double, 6> P2Basis(const std::array<double, 3>& l) {
	return {l[0] * (2.0 * l[0] - 1.0), l[1] * (2.0 * l[1] - 1.0), l[2] * (2.0 * l[2] - 1.0), 4.0 * l[0] * l[1], 4.0 * l[1] * l[2], 4.0 * l[2] * l[0]};
}

FlatPanel MakeFlatPanel(const Vec3* c, int n) {
	FlatPanel p;
	p.n = n;
	p.o = {0.0, 0.0, 0.0};
	for (int i = 0; i < n; ++i) { p.corner[i] = c[i]; p.o += c[i]; }
	p.o = p.o * (1.0 / n);
	Vec3 cr = n == 3 ? Cross(c[1] - c[0], c[2] - c[0]) : Cross(c[2] - c[0], c[3] - c[1]);
	const double l = Length(cr);
	p.area = 0.5 * l;
	if (!(l > 0.0)) { p.degenerate = true; p.ez = {0.0, 0.0, 1.0}; p.ex = {1.0, 0.0, 0.0}; p.ey = {0.0, 1.0, 0.0}; return p; }
	p.ez = cr * (1.0 / l);
	Vec3 e1 = c[1] - c[0];
	e1 -= p.ez * Dot(e1, p.ez);
	if (!(LengthSq(e1) > 0.0)) { p.degenerate = true; return p; }
	p.ex = Normalized(e1);
	p.ey = Cross(p.ez, p.ex);
	for (int i = 0; i < n; ++i) {
		const Vec3 d = c[i] - p.o;
		p.xi[i] = Dot(d, p.ex);
		p.eta[i] = Dot(d, p.ey);
		p.extent = std::max(p.extent, std::sqrt(p.xi[i] * p.xi[i] + p.eta[i] * p.eta[i]));
	}
	for (int i = 0; i < n; ++i) {
		const int j = (i + 1) % n;
		const double tx = p.xi[j] - p.xi[i], ty = p.eta[j] - p.eta[i];
		p.len[i] = std::sqrt(tx * tx + ty * ty);
		if (p.len[i] > 0.0) { p.nu_xi[i] = ty / p.len[i]; p.nu_eta[i] = -tx / p.len[i]; }
	}
	for (int i = 0; i < 4; ++i) { const int k = std::min(i, n - 1); p.local.xi[i] = p.xi[k]; p.local.eta[i] = p.eta[k]; }
	p.local.a = p.local.b = 0.0;
	p.local.ComputeMoments();
	return p;
}

Potentials NearPotentials(const FlatPanel& p, double x, double y, double h, double on_plane_h) {
	Potentials out;
	if (p.degenerate) return out;
	const bool on_plane = std::fabs(h) < on_plane_h;
	const double hh = on_plane ? 0.0 : h;
	const double ah = std::fabs(hh), h2 = hh * hh;
	double sum_aF = 0.0, sumR_xi = 0.0, sumR_eta = 0.0, omega = 0.0;
	double sum_nxF = 0.0, sum_neF = 0.0, sum_nxU = 0.0, sum_neV = 0.0, sum_nxV = 0.0;
	for (int i = 0; i < p.n; ++i) {
		if (!(p.len[i] > 0.0)) continue;
		const double nx = p.nu_xi[i], ne = p.nu_eta[i];
		const double rx = p.xi[i] - x, ry = p.eta[i] - y;
		const double abar = rx * nx + ry * ne;
		const double l1 = -rx * ne + ry * nx;   // tangent t = (-nu_eta, nu_xi)
		const double l2 = l1 + p.len[i];
		const double g2 = std::max(abar * abar + h2, 1e-300);
		const double r1 = std::sqrt(l1 * l1 + g2), r2 = std::sqrt(l2 * l2 + g2);
		double F;
		if (l1 >= 0.0 && l2 >= 0.0) F = std::log((r2 + l2) / (r1 + l1));
		else if (l1 < 0.0 && l2 < 0.0) F = std::log((r1 - l1) / (r2 - l2));
		else F = std::log((r1 - l1) * (r2 + l2) / g2);
		const double E = r2 - r1;
		const double R = 0.5 * ((l2 * r2 - l1 * r1) + g2 * F);
		const double U = abar * nx * F - ne * E;
		const double Vv = abar * ne * F + nx * E;
		const double c1 = g2 + ah * r1, c2 = g2 + ah * r2;
		omega += std::atan2(abar * (l2 * c1 - l1 * c2), c1 * c2 + abar * abar * l1 * l2);
		sum_aF += abar * F;
		sumR_xi += nx * R;
		sumR_eta += ne * R;
		sum_nxF += nx * F;
		sum_neF += ne * F;
		sum_nxU += nx * U;
		sum_neV += ne * Vv;
		sum_nxV += nx * Vv;
	}
	const double H111 = sum_aF - ah * omega;
	const double H211 = sumR_xi, H121 = sumR_eta;
	const double D11 = on_plane ? 0.0 : (hh > 0.0 ? omega : -omega);
	const double D21 = -hh * sum_nxF, D12 = -hh * sum_neF;
	const double D31 = hh * (H111 - sum_nxU), D13 = hh * (H111 - sum_neV), D22 = -hh * sum_nxV;
	const double Is11 = -H111 / kFourPi, Is21 = -H211 / kFourPi, Is12 = -H121 / kFourPi;
	out.source[0] = Is11;
	out.source[1] = x * Is11 + Is21;
	out.source[2] = y * Is11 + Is12;
	const double a11 = D11 / kFourPi, a21 = D21 / kFourPi, a12 = D12 / kFourPi, a31 = D31 / kFourPi, a22 = D22 / kFourPi, a13 = D13 / kFourPi;
	out.doublet[0] = a11;
	out.doublet[1] = x * a11 + a21;
	out.doublet[2] = y * a11 + a12;
	out.doublet[3] = 0.5 * x * x * a11 + x * a21 + 0.5 * a31;
	out.doublet[4] = x * y * a11 + y * a21 + x * a12 + a22;
	out.doublet[5] = 0.5 * y * y * a11 + y * a12 + 0.5 * a13;
	return out;
}

Potentials PanelPotentials(const FlatPanel& p, const Vec3& P, double far_ratio) {
	Potentials out;
	if (p.degenerate) return out;
	const Vec3 q = p.ToLocal(P);
	const double dist = Length(q);
	if (far_ratio > 0.0 && dist > 0.0 && p.extent / dist < far_ratio) {
		const panel::Influence f = panel::FarFieldInfluence(p.local, q);
		for (int c = 0; c < 3; ++c) out.source[c] = f.phi_source[c];
		for (int c = 0; c < 6; ++c) out.doublet[c] = f.phi_doublet[c];
		return out;
	}
	return NearPotentials(p, q.x, q.y, q.z, 1e-10 * std::max(p.extent, 1e-300));
}

// ---------------------------------------------------------------------------
// Solve
// ---------------------------------------------------------------------------

Result Solve(const std::vector<tripanel::Body>& bodies, const Vec3& free_stream, const Options& options) {
	using Clock = std::chrono::steady_clock;
	const auto t_start = Clock::now();
	if (bodies.empty()) throw std::invalid_argument("galerkin: no body to panel");
	const double vinf = Length(free_stream);
	if (!(vinf > 0.0)) throw std::invalid_argument("galerkin: the free stream has no magnitude");
	const Vec3 d = free_stream * (1.0 / vinf);
	const int threads = options.base.threads;

	Result res;
	tripanel::Solution& sol = res.solution;
	sol.free_stream = free_stream;

	// ---- the wake plan: prepared bodies and strips ----
	tripanel::WakePlan plan = tripanel::PlanWakes(bodies, free_stream, options.base);
	Box3 box;
	for (const auto& pb : plan.bodies) for (const Vec3& v : pb.mesh.vertices) box.Add(v);
	const double diag = std::max(box.Diagonal(), 1e-300);
	const double tiny_area = 1e-20 * diag * diag;
	const bool mirrored = options.base.symmetry_y.has_value();
	const double y0 = options.base.symmetry_y.value_or(0.0);
	auto mirror = [y0](Vec3 p) { p.y = 2.0 * y0 - p.y; return p; };
	auto mirror_dir = [](Vec3 v) { v.y = -v.y; return v; };

	// Shedding edges per body (in the prepared meshes' vertex numbering).
	std::vector<std::vector<std::array<int, 2>>> shed(plan.bodies.size());
	for (size_t k = 0; k < plan.strips.size(); ++k) shed[plan.strips[k].body].push_back(plan.strip_vertices[k]);

	// ---- topology, unknowns, sources ----
	std::vector<BodyTopology> topo(plan.bodies.size());
	res.dofs.resize(plan.bodies.size());
	int next_dof = 0;
	int n_tri_total = 0;
	const double cos_crease = std::cos(options.crease_angle_deg * kPi / 180.0);
	for (size_t bi = 0; bi < plan.bodies.size(); ++bi) {
		const tripanel::WakePlan::PreparedBody& pb = plan.bodies[bi];
		BodyTopology& T = topo[bi];
		T = BuildTopology(pb.mesh, pb.first_panel, shed[bi], tiny_area);
		BodyDofs& D = res.dofs[bi];
		const size_t nt = pb.mesh.triangles.size();
		n_tri_total += static_cast<int>(nt);
		// Vertex unknowns: the fan pieces across shedding edges.
		const int first = next_dof;
		T.vert_component = FanComponents(T, [&](int e) { return T.shedding[e] != 0; }, next_dof, &D.cloned_vertices);
		D.vertex_unknowns = next_dof - first;
		// Edge unknowns: one per edge, two for a shedding edge.
		std::vector<std::array<int, 2>> edge_dof(T.edge_tris.size(), {-1, -1});
		for (size_t e = 0; e < T.edge_tris.size(); ++e) {
			edge_dof[e][0] = next_dof++;
			if (T.shedding[e] && T.edge_tris[e][1] >= 0) { edge_dof[e][1] = next_dof++; ++D.cloned_edges; }
			else edge_dof[e][1] = edge_dof[e][0];
		}
		D.edge_unknowns = next_dof - first - D.vertex_unknowns;
		D.doublet.resize(nt);
		for (size_t t = 0; t < nt; ++t) {
			for (int k = 0; k < 3; ++k) {
				D.doublet[t][k] = T.vert_component[t][k];
				const int e = T.tri_edge[t][k];
				D.doublet[t][3 + k] = edge_dof[e][T.edge_tris[e][0] == static_cast<int>(t) ? 0 : 1];
			}
		}
		// Sources.
		D.sigma.resize(nt);
		if (options.source == SourceMode::FacetConstant) {
			for (size_t t = 0; t < nt; ++t) {
				const double s = T.area[t] > tiny_area ? -Dot(free_stream, T.normal[t]) : 0.0;
				D.sigma[t] = {s, s, s};
			}
			D.source_patches = 0;
		} else {
			int next_patch = 0;
			T.source_patch = FanComponents(T, [&](int e) {
				if (T.shedding[e]) return true;
				const int t0 = T.edge_tris[e][0], t1 = T.edge_tris[e][1];
				if (t0 < 0 || t1 < 0) return false;
				return Dot(T.normal[t0], T.normal[t1]) < cos_crease;
			}, next_patch, nullptr);
			D.source_patches = next_patch;
			T.patch_normal.assign(next_patch, Vec3{0.0, 0.0, 0.0});
			for (size_t t = 0; t < nt; ++t) {
				if (!(T.area[t] > tiny_area)) continue;
				const auto& tr = pb.mesh.triangles[t];
				for (int k = 0; k < 3; ++k) {
					// The angle at this corner weights the facet normal.
					const Vec3 e1 = Normalized(pb.mesh.vertices[tr[(k + 1) % 3]] - pb.mesh.vertices[tr[k]]);
					const Vec3 e2 = Normalized(pb.mesh.vertices[tr[(k + 2) % 3]] - pb.mesh.vertices[tr[k]]);
					const double ang = std::acos(std::clamp(Dot(e1, e2), -1.0, 1.0));
					T.patch_normal[T.source_patch[t][k]] += T.normal[t] * ang;
				}
			}
			for (Vec3& n : T.patch_normal) n = Normalized(n);
			for (size_t t = 0; t < nt; ++t) {
				for (int k = 0; k < 3; ++k) D.sigma[t][k] = T.area[t] > tiny_area ? -Dot(free_stream, T.patch_normal[T.source_patch[t][k]]) : 0.0;
			}
		}
	}
	res.unknowns = next_dof;
	const int N = next_dof;
	if (N > options.max_unknowns) throw std::invalid_argument("galerkin: " + std::to_string(N) + " unknowns exceed the limit of " + std::to_string(options.max_unknowns) + ": coarsen the grids on the Mesh tab");

	// Net source: Q = INT sigma dS = sum_T (A_T / 3) sum_k sigma_k.
	double Q = 0.0, S_total = 0.0;
	for (size_t bi = 0; bi < plan.bodies.size(); ++bi) {
		const BodyTopology& T = topo[bi];
		for (size_t t = 0; t < T.area.size(); ++t) {
			if (!(T.area[t] > tiny_area)) continue;
			Q += T.area[t] / 3.0 * (res.dofs[bi].sigma[t][0] + res.dofs[bi].sigma[t][1] + res.dofs[bi].sigma[t][2]);
			S_total += T.area[t];
		}
	}
	res.net_source = S_total > 0.0 ? Q / (vinf * S_total) : 0.0;
	if (options.zero_net_source && S_total > 0.0) {
		const double shift = Q / S_total;
		for (size_t bi = 0; bi < plan.bodies.size(); ++bi) {
			const BodyTopology& T = topo[bi];
			for (size_t t = 0; t < T.area.size(); ++t) if (T.area[t] > tiny_area) for (int k = 0; k < 3; ++k) res.dofs[bi].sigma[t][k] -= shift;
		}
		double Q2 = 0.0;
		for (size_t bi = 0; bi < plan.bodies.size(); ++bi) {
			const BodyTopology& T = topo[bi];
			for (size_t t = 0; t < T.area.size(); ++t) if (T.area[t] > tiny_area) Q2 += T.area[t] / 3.0 * (res.dofs[bi].sigma[t][0] + res.dofs[bi].sigma[t][1] + res.dofs[bi].sigma[t][2]);
		}
		res.net_source_after = Q2 / (vinf * S_total);
	} else {
		res.net_source_after = res.net_source;
	}

	// ---- the source panels (bodies, images) and the wake panels ----
	std::vector<SourcePanel> panels;
	panels.reserve(static_cast<size_t>(n_tri_total) * (mirrored ? 2 : 1));
	std::vector<int> panel_of_tri;   // global triangle index -> index in `panels` (its own, not the image)
	panel_of_tri.reserve(n_tri_total);
	for (size_t bi = 0; bi < plan.bodies.size(); ++bi) {
		const tripanel::WakePlan::PreparedBody& pb = plan.bodies[bi];
		const BodyDofs& D = res.dofs[bi];
		for (size_t t = 0; t < pb.mesh.triangles.size(); ++t) {
			const auto& tr = pb.mesh.triangles[t];
			const Vec3 v[3] = {pb.mesh.vertices[tr[0]], pb.mesh.vertices[tr[1]], pb.mesh.vertices[tr[2]]};
			SourcePanel sp;
			sp.body = static_cast<int>(bi);
			sp.tri = static_cast<int>(t);
			sp.fp = MakeFlatPanel(v, 3);
			if (sp.fp.area <= tiny_area) sp.fp.degenerate = true;
			for (int k = 0; k < 6; ++k) sp.dof[k] = D.doublet[t][k];
			if (!sp.fp.degenerate) {
				const Vec3 nodes[6] = {v[0], v[1], v[2], (v[0] + v[1]) * 0.5, (v[1] + v[2]) * 0.5, (v[2] + v[0]) * 0.5};
				if (!FillDoubletMap(sp, nodes)) sp.fp.degenerate = true;
				FillSourceCoefficients(sp, D.sigma[t].data());
			}
			panel_of_tri.push_back(static_cast<int>(panels.size()));
			panels.push_back(sp);
			if (mirrored) {
				// The image (v0, v2, v1): nodes 0, 2, 1 and edges (0,2) = e2, (2,1) = e1, (1,0) = e0.
				SourcePanel im;
				im.body = sp.body; im.tri = sp.tri; im.image = true;
				const Vec3 w[3] = {mirror(v[0]), mirror(v[2]), mirror(v[1])};
				im.fp = MakeFlatPanel(w, 3);
				if (im.fp.area <= tiny_area || sp.fp.degenerate) im.fp.degenerate = true;
				const int order[6] = {0, 2, 1, 5, 4, 3};
				for (int k = 0; k < 6; ++k) im.dof[k] = D.doublet[t][order[k]];
				if (!im.fp.degenerate) {
					const Vec3 nodes[6] = {w[0], w[1], w[2], (w[0] + w[1]) * 0.5, (w[1] + w[2]) * 0.5, (w[2] + w[0]) * 0.5};
					if (!FillDoubletMap(im, nodes)) im.fp.degenerate = true;
					// The image's source: the mirrored normals against the same stream.
					double s[3];
					if (options.source == SourceMode::FacetConstant) {
						const double sv = -Dot(free_stream, mirror_dir(topo[bi].normal[t]));
						s[0] = s[1] = s[2] = sv + (D.sigma[t][0] + Dot(free_stream, topo[bi].normal[t]));   // the shift carried over
					} else {
						const int corner_of[3] = {0, 2, 1};
						for (int k = 0; k < 3; ++k) {
							const int c = corner_of[k];
							const Vec3 n = topo[bi].patch_normal[topo[bi].source_patch[t][c]];
							s[k] = -Dot(free_stream, mirror_dir(n)) + (D.sigma[t][c] + Dot(free_stream, n));
						}
					}
					FillSourceCoefficients(im, s);
				}
				panels.push_back(im);
			}
		}
	}
	// Wake quads.
	std::vector<WakePanel> wakes;
	for (size_t k = 0; k < plan.strips.size(); ++k) {
		const tripanel::WakeStrip& w = plan.strips[k];
		const int bi = w.body;
		const tripanel::WakePlan::PreparedBody& pb = plan.bodies[bi];
		const BodyDofs& D = res.dofs[bi];
		const int tu = w.upper - pb.first_panel, tl = w.lower - pb.first_panel;
		const int va = plan.strip_vertices[k][0], vb = plan.strip_vertices[k][1];
		auto dofs_of = [&](int t, int* out) {
			const auto& tr = pb.mesh.triangles[t];
			int ca = -1, cb = -1;
			for (int c = 0; c < 3; ++c) { if (tr[c] == va) ca = c; if (tr[c] == vb) cb = c; }
			if (ca < 0 || cb < 0) return false;
			out[0] = D.doublet[t][ca];
			out[1] = D.doublet[t][cb];
			// The edge (va, vb) is local edge ca if cb == ca+1, else cb.
			const int e = (cb == (ca + 1) % 3) ? ca : cb;
			out[2] = D.doublet[t][3 + e];
			return true;
		};
		int up[3], lo[3];
		if (!dofs_of(tu, up) || !dofs_of(tl, lo)) continue;
		for (size_t s = 0; s + 1 < w.a_path.size(); ++s) {
			const Vec3 c[4] = {w.b_path[s], w.a_path[s], w.a_path[s + 1], w.b_path[s + 1]};
			const double sv[4] = {1.0, 0.0, 0.0, 1.0};
			WakePanel wp;
			wp.fp = MakeFlatPanel(c, 4);
			if (wp.fp.degenerate || !FillWakeMap(wp, c, sv)) continue;
			for (int i = 0; i < 3; ++i) { wp.up[i] = up[i]; wp.lo[i] = lo[i]; }
			wakes.push_back(wp);
			if (mirrored) {
				const Vec3 m[4] = {mirror(c[0]), mirror(c[3]), mirror(c[2]), mirror(c[1])};
				const double sm[4] = {1.0, 1.0, 0.0, 0.0};
				WakePanel wm;
				wm.fp = MakeFlatPanel(m, 4);
				if (wm.fp.degenerate || !FillWakeMap(wm, m, sm)) continue;
				for (int i = 0; i < 3; ++i) { wm.up[i] = up[i]; wm.lo[i] = lo[i]; }
				wakes.push_back(wm);
			}
		}
	}
	res.seconds_prepare = std::chrono::duration<double>(Clock::now() - t_start).count();

	// ---- assembly ----
	const auto t_inf0 = Clock::now();
	const size_t NN = static_cast<size_t>(N);
	std::vector<double> A;
	try { A.assign(NN * NN, 0.0); } catch (const std::bad_alloc&) {
		throw std::runtime_error("galerkin: out of memory for " + std::to_string(N) + " x " + std::to_string(N) + " influence coefficients: coarsen the grids");
	}
	std::vector<double> rhs(NN, 0.0);
	std::vector<std::mutex> locks(NN);
	const TriangleRule rule_self = SubdividedRule(std::max(0, options.near_subdivisions));
	// No rule below degree 2 anywhere: a P2 vertex function integrates to
	// ZERO over its triangle, and a one-point rule returns -A/9 for it, an
	// O(1) error on every far pair (found 2026-12-22 on the icosphere: mu
	// 0.067 off with the one-point rule, 0.002 with three points).
	const TriangleRule& rule_near = TriangleQuadrature(5);
	const TriangleRule& rule_mid = TriangleQuadrature(4);
	const TriangleRule& rule_far = TriangleQuadrature(2);
	const TriangleRule& rule_mass = TriangleQuadrature(5);
	struct Counts { long long self = 0, near = 0, mid = 0, far = 0; };
	std::mutex count_lock;
	Counts counts;
	const int n_tests = static_cast<int>(panel_of_tri.size());

	ParallelFor(static_cast<size_t>(n_tests), [&](size_t ti) {
		const SourcePanel& test = panels[panel_of_tri[ti]];
		if (test.fp.degenerate) return;
		thread_local std::vector<double> rows;
		rows.assign(6 * NN, 0.0);
		double rhs6[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
		const Vec3* v = test.fp.corner;
		// The element's size for the rule choice is its EXTENT (the largest
		// corner distance from the centroid), not sqrt(area): a sliver's
		// touching neighbours sit far from its centroid in units of its area.
		const double area_i = test.fp.area, r_i = test.fp.extent;
		Counts local;
		// Points of a rule on this triangle: world position, weight x area, basis.
		struct QPoint { Vec3 P; double w; std::array<double, 6> N; };
		auto points_of = [&](const TriangleRule& r, std::vector<QPoint>& out) {
			out.resize(r.points.size());
			for (size_t q = 0; q < r.points.size(); ++q) {
				const auto& l = r.points[q];
				out[q].P = v[0] * l[0] + v[1] * l[1] + v[2] * l[2];
				out[q].w = r.weights[q] * area_i;
				out[q].N = P2Basis(l);
			}
		};
		thread_local std::vector<QPoint> q_self, q_near, q_mid, q_far;
		points_of(rule_self, q_self);
		points_of(rule_near, q_near);
		points_of(rule_mid, q_mid);
		points_of(rule_far, q_far);
		// The rule by the distance from the test centroid to the source
		// POLYGON (not its centroid: a wake quad twenty extents long has its
		// centroid far away and its edge on the trailing-edge triangles),
		// in units of the test element's size.
		auto pick = [&](const FlatPanel& src, Counts& c) -> const std::vector<QPoint>& {
			const double dist = PointPanelDistance(test.fp.o, src);
			if (dist < 2.0 * r_i) { ++c.self; return q_self; }
			if (dist < options.near_radii * r_i) { ++c.near; return q_near; }
			if (dist < options.mid_radii * r_i) { ++c.mid; return q_mid; }
			++c.far;
			return q_far;
		};
		// The mass term: -1/2 INT N_a N_b.
		for (size_t q = 0; q < rule_mass.points.size(); ++q) {
			const std::array<double, 6> Nq = P2Basis(rule_mass.points[q]);
			const double w = rule_mass.weights[q] * area_i;
			for (int a = 0; a < 6; ++a) for (int b = 0; b < 6; ++b) rows[static_cast<size_t>(a) * NN + test.dof[b]] += -0.5 * w * Nq[a] * Nq[b];
		}
		// Every source panel.
		for (const SourcePanel& src : panels) {
			if (src.fp.degenerate) continue;
			const std::vector<QPoint>& qs = pick(src.fp, local);
			for (const QPoint& qp : qs) {
				const Potentials pot = PanelPotentials(src.fp, qp.P, options.far_ratio);
				double g[6];
				for (int a = 0; a < 6; ++a) {
					double s = 0.0;
					for (int c = 0; c < 6; ++c) s += pot.doublet[c] * src.C[a][c];
					g[a] = s;
				}
				const double phi_s = pot.source[0] * src.sig[0] + pot.source[1] * src.sig[1] + pot.source[2] * src.sig[2];
				for (int a = 0; a < 6; ++a) {
					const double wa = qp.w * qp.N[a];
					double* row = &rows[static_cast<size_t>(a) * NN];
					for (int b = 0; b < 6; ++b) row[src.dof[b]] += wa * g[b];
					rhs6[a] -= wa * phi_s;
				}
			}
		}
		// Every wake quad.
		for (const WakePanel& wk : wakes) {
			const std::vector<QPoint>& qs = pick(wk.fp, local);
			for (const QPoint& qp : qs) {
				const Potentials pot = PanelPotentials(wk.fp, qp.P, options.far_ratio);
				double g[3];
				for (int k = 0; k < 3; ++k) {
					double s = 0.0;
					for (int c = 0; c < 6; ++c) s += pot.doublet[c] * wk.c[k][c];
					g[k] = s;
				}
				for (int a = 0; a < 6; ++a) {
					const double wa = qp.w * qp.N[a];
					double* row = &rows[static_cast<size_t>(a) * NN];
					for (int k = 0; k < 3; ++k) { row[wk.up[k]] += wa * g[k]; row[wk.lo[k]] -= wa * g[k]; }
				}
			}
		}
		// Scatter into the global rows.
		for (int a = 0; a < 6; ++a) {
			const int r = test.dof[a];
			std::lock_guard<std::mutex> guard(locks[r]);
			double* dst = &A[static_cast<size_t>(r) * NN];
			const double* src = &rows[static_cast<size_t>(a) * NN];
			for (size_t j = 0; j < NN; ++j) dst[j] += src[j];
			rhs[r] += rhs6[a];
		}
		std::lock_guard<std::mutex> guard(count_lock);
		counts.self += local.self; counts.near += local.near; counts.mid += local.mid; counts.far += local.far;
	}, threads, 2);
	res.pairs_self = counts.self; res.pairs_near = counts.near; res.pairs_mid = counts.mid; res.pairs_far = counts.far;
	// Unknowns no non-degenerate triangle tests: pinned to zero.
	for (size_t r = 0; r < NN; ++r) if (A[r * NN + r] == 0.0) { A[r * NN + r] = 1.0; rhs[r] = 0.0; }
	res.seconds_influence = std::chrono::duration<double>(Clock::now() - t_inf0).count();
	if (options.keep_matrix) { res.matrix = A; res.rhs = rhs; }

	// ---- solve ----
	const auto t_solve0 = Clock::now();
	std::vector<double> mu(NN, 0.0);
	if (N <= options.direct_max_unknowns) {
		mu = rhs;
		sol.pivot_ratio = SolveLu(A, mu, N, threads);
		sol.direct = true;
	} else {
		sol.direct = false;
		sol.residual = SolveGmres(A, rhs, mu, N, threads, options.base.gmres_tolerance, options.base.gmres_restart, options.base.gmres_max_iterations, sol.iterations);
		if (!(sol.residual < 1e-4)) throw std::runtime_error("galerkin: GMRES did not converge (relative residual " + std::to_string(sol.residual) + " after " + std::to_string(sol.iterations) + " iterations)");
	}
	A.clear();
	A.shrink_to_fit();
	res.seconds_solve = std::chrono::duration<double>(Clock::now() - t_solve0).count();
	res.mu = mu;
	sol.unknowns = N;

	// ---- post-processing ----
	const auto t_post0 = Clock::now();
	const Vec3 ref = options.base.moment_reference;
	const double inv_s = 1.0 / std::max(options.base.reference_area, 1e-300);
	const TriangleRule& rule_cp = TriangleQuadrature(2);
	sol.bodies.reserve(plan.bodies.size());
	for (size_t bi = 0; bi < plan.bodies.size(); ++bi) {
		tripanel::WakePlan::PreparedBody& pb = plan.bodies[bi];
		const BodyDofs& D = res.dofs[bi];
		const BodyTopology& T = topo[bi];
		tripanel::BodyResult br;
		br.name = pb.name;
		br.mesh = pb.mesh;
		br.parent = pb.parent;
		br.cut_at_plane = pb.cut_at_plane;
		br.wake_edges = pb.wake_edges; br.rim_edges = pb.rim_edges; br.centreline_edges = pb.centreline_edges;
		br.buried_edges = pb.buried_edges; br.routed_edges = pb.routed_edges; br.stopped_edges = pb.stopped_edges;
		br.dropped_in_plane = pb.dropped_in_plane;
		br.notes = pb.notes;
		br.panels.resize(pb.mesh.triangles.size());
		Vec3 F{0.0, 0.0, 0.0}, M{0.0, 0.0, 0.0};
		double capped_area = 0.0, body_area = 0.0;
		for (size_t t = 0; t < pb.mesh.triangles.size(); ++t) {
			const auto& tr = pb.mesh.triangles[t];
			const Vec3 v[3] = {pb.mesh.vertices[tr[0]], pb.mesh.vertices[tr[1]], pb.mesh.vertices[tr[2]]};
			tripanel::PanelResult& r = br.panels[t];
			r.centre = (v[0] + v[1] + v[2]) * (1.0 / 3.0);
			r.normal = T.normal[t];
			r.area = T.area[t] > tiny_area ? T.area[t] : 0.0;
			r.sigma = (D.sigma[t][0] + D.sigma[t][1] + D.sigma[t][2]) / 3.0;
			if (!(r.area > 0.0)) { r.cp = 0.0; r.velocity = free_stream; r.mu = 0.0; continue; }
			const Vec3& n = T.normal[t];
			// grad lambda_i = n x (x_{i+2} - x_{i+1}) / 2A.
			Vec3 gl[3];
			for (int i = 0; i < 3; ++i) gl[i] = Cross(n, v[(i + 2) % 3] - v[(i + 1) % 3]) * (1.0 / (2.0 * T.area[t]));
			double mu_n[6];
			for (int k = 0; k < 6; ++k) mu_n[k] = mu[D.doublet[t][k]];
			const Vec3 vt = free_stream - n * Dot(free_stream, n);
			auto velocity_at = [&](const std::array<double, 3>& l) {
				Vec3 g{0.0, 0.0, 0.0};
				for (int i = 0; i < 3; ++i) g += gl[i] * ((4.0 * l[i] - 1.0) * mu_n[i]);
				const int ei[3] = {0, 1, 2}, ej[3] = {1, 2, 0};
				for (int k = 0; k < 3; ++k) g += (gl[ei[k]] * l[ej[k]] + gl[ej[k]] * l[ei[k]]) * (4.0 * mu_n[3 + k]);
				return std::make_pair(vt + g, g);
			};
			// A surface speed beyond any potential flow about a closed body (the
			// tip caps' needle triangles: a quadratic's gradient across a height
			// of 1e-5) is capped as the constant-panel code caps its fit, and
			// counted.
			const double vmax = options.base.max_speed_ratio > 0.0 ? options.base.max_speed_ratio * vinf : 0.0;
			bool capped = false;
			auto capped_velocity = [&](const std::array<double, 3>& l) {
				auto [vq, gq] = velocity_at(l);
				if (vmax > 0.0) {
					const double v2 = LengthSq(vq);
					if (v2 > vmax * vmax) { vq = vq * (vmax / std::sqrt(v2)); capped = true; }
				}
				return std::make_pair(vq, gq);
			};
			const std::array<double, 3> centre{1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0};
			const auto [vc, gc] = capped_velocity(centre);
			r.velocity = vc;
			r.grad_mu = gc;
			const std::array<double, 6> Nc = P2Basis(centre);
			r.mu = 0.0;
			for (int k = 0; k < 6; ++k) r.mu += Nc[k] * mu_n[k];
			// Cp at the centroid for the panel; the force from the quadratic Cp
			// (exact by the three-point rule where nothing is capped).
			r.cp = 1.0 - LengthSq(vc) / (vinf * vinf);
			Vec3 f{0.0, 0.0, 0.0}, m{0.0, 0.0, 0.0};
			for (size_t q = 0; q < rule_cp.points.size(); ++q) {
				const auto& l = rule_cp.points[q];
				const auto [vq, gq] = capped_velocity(l);
				const double cp = 1.0 - LengthSq(vq) / (vinf * vinf);
				const double w = rule_cp.weights[q];
				const Vec3 fq = n * (-cp * w * T.area[t]);
				const Vec3 P = v[0] * l[0] + v[1] * l[1] + v[2] * l[2];
				f += fq;
				m += Cross(P - ref, fq);
				if (mirrored) {
					const Vec3 fi{fq.x, -fq.y, fq.z};
					const Vec3 Pi{P.x, 2.0 * y0 - P.y, P.z};
					f += fi;
					m += Cross(Pi - ref, fi);
				}
			}
			if (capped) { if (br.capped_panels == 0) br.first_capped_at = r.centre; ++br.capped_panels; capped_area += T.area[t]; }
			body_area += T.area[t];
			F += f;
			M += m;
		}
		if (br.capped_panels > 0) {
			const Vec3& c = br.first_capped_at;
			char pct[32];
			std::snprintf(pct, sizeof pct, "%.3f%%", 100.0 * capped_area / std::max(body_area, 1e-300));
			br.notes.push_back(br.name + ": " + std::to_string(br.capped_panels) + " panel(s), " + pct + " of the area, had a surface speed beyond " + std::to_string(options.base.max_speed_ratio)
				+ " times the free stream, capped there (a quadratic's gradient across a needle triangle, first at (" + std::to_string(c.x) + ", " + std::to_string(c.y) + ", " + std::to_string(c.z) + ")): the pressures on them are not to be trusted");
		}
		br.force_coefficient = F * inv_s;
		br.moment_coefficient = M * inv_s;
		sol.force_coefficient += br.force_coefficient;
		sol.moment_coefficient += br.moment_coefficient;
		for (const std::string& nn : br.notes) sol.notes.push_back(nn);
		sol.bodies.push_back(std::move(br));
	}
	// The wake: each strip's circulation (quadratic along the edge, Simpson).
	sol.wakes = plan.strips;
	{
		Vec3 lhat;
		if (options.base.lift_direction) lhat = Normalized(*options.base.lift_direction);
		else {
			lhat = Vec3{0.0, 0.0, 1.0} - d * d.z;
			lhat = LengthSq(lhat) > 1e-24 ? Normalized(lhat) : Vec3{0.0, 0.0, 1.0};
		}
		double lift = 0.0;
		bool any = false;
		for (size_t k = 0; k < sol.wakes.size(); ++k) {
			tripanel::WakeStrip& w = sol.wakes[k];
			const tripanel::WakePlan::PreparedBody& pb = plan.bodies[w.body];
			const BodyDofs& D = res.dofs[w.body];
			const int tu = w.upper - pb.first_panel, tl = w.lower - pb.first_panel;
			const int va = plan.strip_vertices[k][0], vb = plan.strip_vertices[k][1];
			auto jump = [&](int t, int corner_vertex, int edge_vertex_other, double& g_v, double& g_e) {
				const auto& tr = pb.mesh.triangles[t];
				int ca = -1, cb = -1;
				for (int c = 0; c < 3; ++c) { if (tr[c] == corner_vertex) ca = c; if (tr[c] == edge_vertex_other) cb = c; }
				if (ca < 0 || cb < 0) { g_v = g_e = 0.0; return; }
				g_v = mu[D.doublet[t][ca]];
				const int e = (cb == (ca + 1) % 3) ? ca : cb;
				g_e = mu[D.doublet[t][3 + e]];
			};
			double ua, ue, la, le, ub, lb, ue2, le2;
			jump(tu, va, vb, ua, ue); jump(tl, va, vb, la, le);
			jump(tu, vb, va, ub, ue2); jump(tl, vb, va, lb, le2);
			const double ga = ua - la, gb = ub - lb, gm = ue - le;
			w.mu = (ga + 4.0 * gm + gb) / 6.0;
			any = true;
			const Vec3 dl = w.corners[0] - w.corners[1];
			lift += w.mu * Dot(Cross(d, dl), lhat);
			if (mirrored) {
				const Vec3 dli{-dl.x, dl.y, -dl.z};
				lift += w.mu * Dot(Cross(d, dli), lhat);
			}
		}
		if (any) sol.lift_from_wake = 2.0 / (vinf * std::max(options.base.reference_area, 1e-300)) * lift;
	}
	sol.seconds_influence = res.seconds_influence;
	sol.seconds_solve = res.seconds_solve;
	res.seconds_post = std::chrono::duration<double>(Clock::now() - t_post0).count();
	return res;
}

} // namespace aerotelic::galerkin
