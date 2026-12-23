#include "aerotelic/galerkin_panel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include "aerotelic/dual.hpp"
#include "aerotelic/parallel.hpp"

namespace aerotelic::galerkin {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kFourPi = 4.0 * kPi;

using std::sqrt;
using std::log;
using std::exp;
using std::atan;
using std::atan2;
using std::fabs;

// ---------------------------------------------------------------------------
// A small 3-vector over the scalar type (double or Dual<N>)
// ---------------------------------------------------------------------------

template <class T> struct V3 {
	T x{}, y{}, z{};
	V3() = default;
	V3(const T& x_, const T& y_, const T& z_) : x(x_), y(y_), z(z_) {}
	explicit V3(const Vec3& v) : x(v.x), y(v.y), z(v.z) {}
	V3 operator+(const V3& o) const { return {x + o.x, y + o.y, z + o.z}; }
	V3 operator-(const V3& o) const { return {x - o.x, y - o.y, z - o.z}; }
	V3 operator*(const T& s) const { return {x * s, y * s, z * s}; }
	V3 operator-() const { return {-x, -y, -z}; }
	V3& operator+=(const V3& o) { x += o.x; y += o.y; z += o.z; return *this; }
	V3& operator-=(const V3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
};
template <class T> T Dot(const V3<T>& a, const V3<T>& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
template <class T> V3<T> Cross(const V3<T>& a, const V3<T>& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
template <class T> T LengthSq(const V3<T>& v) { return Dot(v, v); }
template <class T> T Length(const V3<T>& v) { return sqrt(Dot(v, v)); }
inline Vec3 ToVec3(const V3<double>& v) { return {v.x, v.y, v.z}; }
template <int N> Vec3 ToVec3(const V3<Dual<N>>& v) { return {v.x.v, v.y.v, v.z.v}; }

template <class T> T FloorAt(const T& x, double floor) { return Value(x) < floor ? T(floor) : x; }
template <class T> T Clamp11(const T& x) { return Value(x) < -1.0 ? T(-1.0) : (Value(x) > 1.0 ? T(1.0) : x); }
using std::acos;

// The C1 ramp 3s^2 - 2s^3 on [0, 1], clamped outside (where its derivative is zero).
template <class T> T Smoothstep(const T& s) {
	if (Value(s) <= 0.0) return T(0.0);
	if (Value(s) >= 1.0) return T(1.0);
	return s * s * (T(3.0) - s * 2.0);
}

// The distance from P to the triangle (a, b, c) (Ericson 5.1.5), over T:
// C1 in P and the corners away from the triangle (the regions' branches
// are decided on values).
template <class T> T PointTriangleDistanceT(const V3<T>& P, const V3<T>& a, const V3<T>& b, const V3<T>& c) {
	const V3<T> ab = b - a, ac = c - a, ap = P - a;
	const T d1 = Dot(ab, ap), d2 = Dot(ac, ap);
	if (Value(d1) <= 0.0 && Value(d2) <= 0.0) return Length(ap);
	const V3<T> bp = P - b;
	const T d3 = Dot(ab, bp), d4 = Dot(ac, bp);
	if (Value(d3) >= 0.0 && Value(d4) <= Value(d3)) return Length(bp);
	const T vc = d1 * d4 - d3 * d2;
	if (Value(vc) <= 0.0 && Value(d1) >= 0.0 && Value(d3) <= 0.0) { const T v = d1 / (d1 - d3); return Length(P - (a + ab * v)); }
	const V3<T> cp = P - c;
	const T d5 = Dot(ab, cp), d6 = Dot(ac, cp);
	if (Value(d6) >= 0.0 && Value(d5) <= Value(d6)) return Length(cp);
	const T vb = d5 * d2 - d1 * d6;
	if (Value(vb) <= 0.0 && Value(d2) >= 0.0 && Value(d6) <= 0.0) { const T w = d2 / (d2 - d6); return Length(P - (a + ac * w)); }
	const T va = d3 * d6 - d5 * d4;
	if (Value(va) <= 0.0 && Value(d4 - d3) >= 0.0 && Value(d5 - d6) >= 0.0) { const T w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); return Length(P - (b + (c - b) * w)); }
	const T denom = T(1.0) / (va + vb + vc);
	const T v = vb * denom, w = vc * denom;
	return Length(P - (a + ab * v + ac * w));
}

// The distance from P to a flat panel's polygon (a triangle, or a
// parallelogram as two triangles).
template <class T> T PointPolygonDistanceT(const V3<T>& P, const V3<T>* corner, int n) {
	const T d0 = PointTriangleDistanceT(P, corner[0], corner[1], corner[2]);
	if (n == 3) return d0;
	const T d1 = PointTriangleDistanceT(P, corner[0], corner[2], corner[3]);
	return Value(d1) < Value(d0) ? d1 : d0;
}

// ---------------------------------------------------------------------------
// Quadrature on the triangle (Dunavant 1985), barycentric, weights to one
// ---------------------------------------------------------------------------

void AddOrbit(TriangleRule& r, double a, double b, double c, double w) {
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
// The flat polygon and its potentials, templated over the scalar
// ---------------------------------------------------------------------------

template <class T> struct PanelT {
	int n = 3;
	V3<T> corner[4];
	V3<T> o, ex, ey, ez;
	T xi[4] = {}, eta[4] = {};
	T area{}, extent{};
	T nu_xi[4] = {}, nu_eta[4] = {}, len[4] = {};
	T C[6][6] = {};   // moments INT xi^(M-1) eta^(N-1), 1-based, M + N <= 6
	bool degenerate = false;

	V3<T> ToLocal(const V3<T>& p) const { const V3<T> d = p - o; return {Dot(d, ex), Dot(d, ey), Dot(d, ez)}; }
};

template <class T> struct PotT {
	T source[3] = {};
	T doublet[6] = {};
};

template <class T> PanelT<T> MakePanelT(const V3<T>* c, int n) {
	PanelT<T> p;
	p.n = n;
	p.o = V3<T>{T(0.0), T(0.0), T(0.0)};
	for (int i = 0; i < n; ++i) { p.corner[i] = c[i]; p.o += c[i]; }
	p.o = p.o * (1.0 / n);
	const V3<T> cr = n == 3 ? Cross(c[1] - c[0], c[2] - c[0]) : Cross(c[2] - c[0], c[3] - c[1]);
	const T l = Length(cr);
	p.area = l * 0.5;
	if (!(Value(l) > 0.0)) { p.degenerate = true; return p; }
	p.ez = cr * (T(1.0) / l);
	V3<T> e1 = c[1] - c[0];
	e1 -= p.ez * Dot(e1, p.ez);
	const T e1l = Length(e1);
	if (!(Value(e1l) > 0.0)) { p.degenerate = true; return p; }
	p.ex = e1 * (T(1.0) / e1l);
	p.ey = Cross(p.ez, p.ex);
	p.extent = T(0.0);
	for (int i = 0; i < n; ++i) {
		const V3<T> d = c[i] - p.o;
		p.xi[i] = Dot(d, p.ex);
		p.eta[i] = Dot(d, p.ey);
		const T r = sqrt(p.xi[i] * p.xi[i] + p.eta[i] * p.eta[i]);
		if (Value(r) > Value(p.extent)) p.extent = r;
	}
	for (int i = 0; i < n; ++i) {
		const int j = (i + 1) % n;
		const T tx = p.xi[j] - p.xi[i], ty = p.eta[j] - p.eta[i];
		p.len[i] = sqrt(tx * tx + ty * ty);
		if (Value(p.len[i]) > 0.0) { p.nu_xi[i] = ty / p.len[i]; p.nu_eta[i] = -tx / p.len[i]; }
	}
	// Moments by Green's theorem, C(M, N) = INT (xi^M / M) eta^(N-1) d eta
	// over the perimeter, three-point Gauss-Legendre per side (exact to
	// degree 5, what M + N <= 6 needs).
	static const double gx[3] = {-0.7745966692414834, 0.0, 0.7745966692414834};
	static const double gw[3] = {5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0};
	for (int M = 1; M <= 5; ++M) for (int N = 1; N <= 5; ++N) p.C[M][N] = T(0.0);
	for (int i = 0; i < n; ++i) {
		const int j = (i + 1) % n;
		const T deta = p.eta[j] - p.eta[i];
		for (int q = 0; q < 3; ++q) {
			const double t = 0.5 * (gx[q] + 1.0);
			const T xq = p.xi[i] + (p.xi[j] - p.xi[i]) * t, yq = p.eta[i] + deta * t;
			const T w = deta * (0.5 * gw[q]);
			T xm = xq;   // xi^M
			for (int M = 1; M <= 5; ++M) {
				T ym = T(1.0);
				for (int N = 1; N + M <= 6; ++N) {
					p.C[M][N] += w * (xm / double(M)) * ym;
					ym = ym * yq;
				}
				xm = xm * xq;
			}
		}
	}
	return p;
}

template <class T> PotT<T> NearPotentialsT(const PanelT<T>& p, const T& x, const T& y, const T& h, double on_plane_h) {
	PotT<T> out;
	if (p.degenerate) return out;
	const bool on_plane = std::fabs(Value(h)) < on_plane_h;
	const T hh = on_plane ? T(0.0) : h;
	const T ah = fabs(hh), h2 = hh * hh;
	T sum_aF(0.0), sumR_xi(0.0), sumR_eta(0.0), omega(0.0);
	T sum_nxF(0.0), sum_neF(0.0), sum_nxU(0.0), sum_neV(0.0), sum_nxV(0.0);
	for (int i = 0; i < p.n; ++i) {
		if (!(Value(p.len[i]) > 0.0)) continue;
		const T nx = p.nu_xi[i], ne = p.nu_eta[i];
		const T rx = p.xi[i] - x, ry = p.eta[i] - y;
		const T abar = rx * nx + ry * ne;
		const T l1 = ry * nx - rx * ne;
		const T l2 = l1 + p.len[i];
		const T g2 = FloorAt(abar * abar + h2, 1e-300);
		const T r1 = sqrt(l1 * l1 + g2), r2 = sqrt(l2 * l2 + g2);
		T F;
		if (Value(l1) >= 0.0 && Value(l2) >= 0.0) F = log((r2 + l2) / (r1 + l1));
		else if (Value(l1) < 0.0 && Value(l2) < 0.0) F = log((r1 - l1) / (r2 - l2));
		else F = log((r1 - l1) * (r2 + l2) / g2);
		const T E = r2 - r1;
		const T R = ((l2 * r2 - l1 * r1) + g2 * F) * 0.5;
		const T U = abar * nx * F - ne * E;
		const T Vv = abar * ne * F + nx * E;
		const T c1 = g2 + ah * r1, c2 = g2 + ah * r2;
		omega += atan2(abar * (l2 * c1 - l1 * c2), c1 * c2 + abar * abar * l1 * l2);
		sum_aF += abar * F;
		sumR_xi += nx * R;
		sumR_eta += ne * R;
		sum_nxF += nx * F;
		sum_neF += ne * F;
		sum_nxU += nx * U;
		sum_neV += ne * Vv;
		sum_nxV += nx * Vv;
	}
	// The signed solid angle by Van Oosterom & Strackee's triangle formula
	// over the fan from the first corner: smooth in h through zero for a
	// point whose projection lies OUTSIDE the polygon (it goes to zero like
	// h, with the derivative the adjoint needs), and it jumps for a point
	// inside, where the on-plane case takes the average (zero) -- the self
	// pair, whose point moves with its panel so the derivative is zero too.
	T omega_signed(0.0);
	{
		const V3<T> R0{p.xi[0] - x, p.eta[0] - y, -h};
		for (int i = 1; i + 1 < p.n; ++i) {
			const V3<T> R1{p.xi[i] - x, p.eta[i] - y, -h};
			const V3<T> R2{p.xi[i + 1] - x, p.eta[i + 1] - y, -h};
			const T r0 = Length(R0), r1 = Length(R1), r2 = Length(R2);
			const T triple = Dot(R0, Cross(R1, R2));
			const T denom = r0 * r1 * r2 + Dot(R0, R1) * r2 + Dot(R1, R2) * r0 + Dot(R2, R0) * r1;
			omega_signed += atan2(-triple, denom) * 2.0;
		}
	}
	const bool inside = on_plane && std::fabs(Value(omega)) > kPi;   // the angle sum reads 2 pi inside, 0 outside
	const T H111 = sum_aF - ah * omega;
	const T H211 = sumR_xi, H121 = sumR_eta;
	const T D11 = inside ? T(0.0) : omega_signed;
	const T D21 = -h * sum_nxF, D12 = -h * sum_neF;
	const T D31 = h * (H111 - sum_nxU), D13 = h * (H111 - sum_neV), D22 = -h * sum_nxV;
	const T Is11 = -H111 / kFourPi, Is21 = -H211 / kFourPi, Is12 = -H121 / kFourPi;
	out.source[0] = Is11;
	out.source[1] = x * Is11 + Is21;
	out.source[2] = y * Is11 + Is12;
	const T a11 = D11 / kFourPi, a21 = D21 / kFourPi, a12 = D12 / kFourPi, a31 = D31 / kFourPi, a22 = D22 / kFourPi, a13 = D13 / kFourPi;
	out.doublet[0] = a11;
	out.doublet[1] = x * a11 + a21;
	out.doublet[2] = y * a11 + a12;
	out.doublet[3] = x * x * a11 * 0.5 + x * a21 + a31 * 0.5;
	out.doublet[4] = x * y * a11 + y * a21 + x * a12 + a22;
	out.doublet[5] = y * y * a11 * 0.5 + y * a12 + a13 * 0.5;
	return out;
}

// Johnson's far field (appendix D.4) for a flat panel: the multipole
// expansion to the quadrupole in the panel moments.
template <class T> PotT<T> FarPotentialsT(const PanelT<T>& p, const V3<T>& q) {
	PotT<T> out;
	const T P = Length(q);
	const V3<T> ph = q * (T(1.0) / P);
	const T P2 = P * P, P3 = P2 * P;
	auto C = [&](int M, int N) -> const T& { return p.C[M][N]; };
	{
		const int MN[3][2] = {{1, 1}, {2, 1}, {1, 2}};
		for (int c = 0; c < 3; ++c) {
			const int M = MN[c][0], N = MN[c][1];
			const T E1 = C(M, N);
			const T E2p = C(M + 1, N) * ph.x + C(M, N + 1) * ph.y;
			const T E3 = C(M + 2, N) + C(M, N + 2);
			const T E4px = C(M + 2, N) * ph.x + C(M + 1, N + 1) * ph.y;
			const T E4py = C(M + 1, N + 1) * ph.x + C(M, N + 2) * ph.y;
			const T pE4p = ph.x * E4px + ph.y * E4py;
			out.source[c] = -(E1 / P + E2p / P2 + (pE4p * 1.5 - E3 * 0.5) / P3) / kFourPi;
		}
	}
	{
		const int MN[6][2] = {{1, 1}, {2, 1}, {1, 2}, {3, 1}, {2, 2}, {1, 3}};
		const double scale[6] = {1.0, 1.0, 1.0, 0.5, 1.0, 0.5};
		for (int c = 0; c < 6; ++c) {
			const int M = MN[c][0], N = MN[c][1];
			const T E2p = C(M, N) * ph.z;
			const T E4px = C(M + 1, N) * ph.z * 0.5;
			const T E4py = C(M, N + 1) * ph.z * 0.5;
			const T E4pz = (C(M + 1, N) * ph.x + C(M, N + 1) * ph.y) * 0.5;
			const T pE4p = ph.x * E4px + ph.y * E4py + ph.z * E4pz;
			out.doublet[c] = (E2p / P2 + pE4p * 3.0 / P3) / kFourPi * scale[c];
		}
	}
	return out;
}

// Near or far by Johnson's ratio rho = extent / distance, BLENDED over
// +-blend of the threshold (both evaluated in the band, the weight a C1
// function of the geometry through the duals).
template <class T> PotT<T> PotentialsAtT(const PanelT<T>& p, const V3<T>& P, double far_ratio, double blend) {
	PotT<T> out;
	if (p.degenerate) return out;
	const V3<T> q = p.ToLocal(P);
	const T dist = Length(q);
	if (!(far_ratio > 0.0) || !(Value(dist) > 0.0)) return NearPotentialsT(p, q.x, q.y, q.z, 1e-10 * std::max(Value(p.extent), 1e-300));
	const T rho = p.extent / dist;
	const double lo = far_ratio * (1.0 - blend), hi = far_ratio * (1.0 + blend);
	if (Value(rho) <= lo) return FarPotentialsT(p, q);
	if (Value(rho) >= hi || !(blend > 0.0)) return NearPotentialsT(p, q.x, q.y, q.z, 1e-10 * std::max(Value(p.extent), 1e-300));
	// In the band: w_far = 1 at the far end (rho = lo), 0 at the near end.
	const T w_far = Smoothstep((T(hi) - rho) / (hi - lo));
	const PotT<T> f = FarPotentialsT(p, q);
	const PotT<T> n = NearPotentialsT(p, q.x, q.y, q.z, 1e-10 * std::max(Value(p.extent), 1e-300));
	for (int c = 0; c < 3; ++c) out.source[c] = n.source[c] + (f.source[c] - n.source[c]) * w_far;
	for (int c = 0; c < 6; ++c) out.doublet[c] = n.doublet[c] + (f.doublet[c] - n.doublet[c]) * w_far;
	return out;
}

// ---------------------------------------------------------------------------
// Dense solvers (the constant-panel code's, with the permutation kept for
// the transposed solve of the adjoint)
// ---------------------------------------------------------------------------

struct DenseLuFactors {
	std::vector<double> lu;     // row-major, L below the diagonal (unit), U on and above
	std::vector<int> swaps;     // swaps[k]: the row swapped with k at step k
	int n = 0;
	double pivot_ratio = 0.0;
};

DenseLuFactors FactorLu(std::vector<double>&& A, int n, int threads) {
	DenseLuFactors f;
	f.lu = std::move(A);
	f.n = n;
	f.swaps.resize(n);
	std::vector<double>& lu = f.lu;
	double pmin = std::numeric_limits<double>::infinity(), pmax = 0.0;
	for (int k = 0; k < n; ++k) {
		int p = k;
		double best = std::fabs(lu[static_cast<size_t>(k) * n + k]);
		for (int i = k + 1; i < n; ++i) {
			const double v = std::fabs(lu[static_cast<size_t>(i) * n + k]);
			if (v > best) { best = v; p = i; }
		}
		if (best <= 0.0) throw std::runtime_error("galerkin: the influence matrix is singular");
		pmin = std::min(pmin, best);
		pmax = std::max(pmax, best);
		f.swaps[k] = p;
		if (p != k) for (int j = 0; j < n; ++j) std::swap(lu[static_cast<size_t>(k) * n + j], lu[static_cast<size_t>(p) * n + j]);
		const double* rowk = &lu[static_cast<size_t>(k) * n];
		const double pivot = rowk[k];
		const size_t rows_below = static_cast<size_t>(n - k - 1);
		ParallelFor(rows_below, [&](size_t ii) {
			const int i = k + 1 + static_cast<int>(ii);
			double* rowi = &lu[static_cast<size_t>(i) * n];
			const double fct = rowi[k] / pivot;
			if (fct == 0.0) return;
			rowi[k] = fct;
			for (int j = k + 1; j < n; ++j) rowi[j] -= fct * rowk[j];
		}, threads, 32);
	}
	f.pivot_ratio = pmax > 0.0 ? pmin / pmax : 0.0;
	return f;
}

// Solves A x = b in place (P A = L U: apply the swaps, L, U).
void LuSolve(const DenseLuFactors& f, std::vector<double>& b) {
	const int n = f.n;
	for (int k = 0; k < n; ++k) if (f.swaps[k] != k) std::swap(b[k], b[f.swaps[k]]);
	for (int i = 1; i < n; ++i) {
		const double* rowi = &f.lu[static_cast<size_t>(i) * n];
		double s = b[i];
		for (int j = 0; j < i; ++j) s -= rowi[j] * b[j];
		b[i] = s;
	}
	for (int i = n - 1; i >= 0; --i) {
		const double* rowi = &f.lu[static_cast<size_t>(i) * n];
		double s = b[i];
		for (int j = i + 1; j < n; ++j) s -= rowi[j] * b[j];
		b[i] = s / rowi[i];
	}
}

// Solves A^T x = y in place: A = P^T L U, so U^T z = y, L^T w = z, x = P^T w
// (the swaps undone in reverse order).
void LuSolveTransposed(const DenseLuFactors& f, std::vector<double>& y) {
	const int n = f.n;
	// U^T z = y: U^T is lower triangular with U's diagonal; column j of U is row j of U^T.
	for (int i = 0; i < n; ++i) {
		double s = y[i];
		for (int j = 0; j < i; ++j) s -= f.lu[static_cast<size_t>(j) * n + i] * y[j];
		y[i] = s / f.lu[static_cast<size_t>(i) * n + i];
	}
	// L^T w = z: unit upper triangular.
	for (int i = n - 1; i >= 0; --i) {
		double s = y[i];
		for (int j = i + 1; j < n; ++j) s -= f.lu[static_cast<size_t>(j) * n + i] * y[j];
		y[i] = s;
	}
	for (int k = n - 1; k >= 0; --k) if (f.swaps[k] != k) std::swap(y[k], y[f.swaps[k]]);
}

void MatVec(const std::vector<double>& A, const std::vector<double>& x, std::vector<double>& y, int n, int threads) {
	ParallelFor(static_cast<size_t>(n), [&](size_t i) {
		const double* row = &A[i * n];
		double s = 0.0;
		for (int j = 0; j < n; ++j) s += row[j] * x[j];
		y[i] = s;
	}, threads, 16);
}

// The sparse P2 mass matrix as element blocks (M = sum_T A_T INT N_a N_b),
// its product, and a conjugate-gradient solve of M z = r (M is symmetric
// positive definite; diagonal-scaled CG converges in a few dozen steps).
struct MassBlock { int dof[6]; double M[6][6]; };

// The assembled mass matrix in compressed rows: the product is row-parallel,
// which matters because the preconditioner is applied once per GMRES
// iteration and its CG takes a few dozen products -- serial, those cost as
// much as the dense matvec they sit beside. Unknowns no element carries
// (pinned rows) act as the identity.
struct MassCsr {
	std::vector<int> row_ptr, col;
	std::vector<double> val, diag;
	int n = 0;
};

MassCsr BuildMassCsr(const std::vector<MassBlock>& blocks, int n) {
	std::vector<std::vector<std::pair<int, double>>> rows(static_cast<size_t>(n));
	for (const MassBlock& b : blocks) for (int a = 0; a < 6; ++a) { if (b.dof[a] < 0) continue; for (int c = 0; c < 6; ++c) if (b.dof[c] >= 0 && b.M[a][c] != 0.0) rows[b.dof[a]].push_back({b.dof[c], b.M[a][c]}); }
	MassCsr M;
	M.n = n;
	M.row_ptr.assign(static_cast<size_t>(n) + 1, 0);
	M.diag.assign(static_cast<size_t>(n), 0.0);
	for (int i = 0; i < n; ++i) {
		auto& r = rows[i];
		std::sort(r.begin(), r.end(), [](const std::pair<int, double>& x, const std::pair<int, double>& y) { return x.first < y.first; });
		for (size_t k = 0; k < r.size(); ++k) {
			if (!M.col.empty() && static_cast<size_t>(M.row_ptr[i]) < M.col.size() && M.col.back() == r[k].first) { M.val.back() += r[k].second; continue; }
			M.col.push_back(r[k].first);
			M.val.push_back(r[k].second);
		}
		if (r.empty()) { M.col.push_back(i); M.val.push_back(1.0); }
		M.row_ptr[i + 1] = static_cast<int>(M.col.size());
		for (int k = M.row_ptr[i]; k < M.row_ptr[i + 1]; ++k) if (M.col[k] == i) M.diag[i] = M.val[k];
		if (M.diag[i] == 0.0) M.diag[i] = 1.0;
	}
	return M;
}

// Serial on purpose: the product is ~20 N flops, under a tenth of a
// millisecond at 10^4 unknowns, below the cost of waking a thread pool.
void MassMatVec(const MassCsr& M, const std::vector<double>& x, std::vector<double>& y) {
	y.resize(x.size());
	for (int i = 0; i < M.n; ++i) {
		double s = 0.0;
		for (int k = M.row_ptr[i]; k < M.row_ptr[i + 1]; ++k) s += M.val[k] * x[M.col[k]];
		y[i] = s;
	}
}

// Returns the iterations taken.
int MassSolveCg(const MassCsr& M, const std::vector<double>& r, std::vector<double>& z, int max_iter, double tol) {
	const size_t n = r.size();
	z.assign(n, 0.0);
	std::vector<double> res = r, p(n), q(n), zz(n);
	auto dot = [](const std::vector<double>& a, const std::vector<double>& b) { double s = 0.0; for (size_t i = 0; i < a.size(); ++i) s += a[i] * b[i]; return s; };
	for (size_t i = 0; i < n; ++i) zz[i] = res[i] / M.diag[i];
	p = zz;
	double rz = dot(res, zz);
	const double r0 = std::sqrt(dot(r, r));
	if (!(r0 > 0.0)) return 0;
	int it = 0;
	for (; it < max_iter; ++it) {
		MassMatVec(M, p, q);
		const double pq = dot(p, q);
		if (!(std::fabs(pq) > 0.0)) break;
		const double alpha = rz / pq;
		for (size_t i = 0; i < n; ++i) { z[i] += alpha * p[i]; res[i] -= alpha * q[i]; }
		if (std::sqrt(dot(res, res)) < tol * r0) { ++it; break; }
		for (size_t i = 0; i < n; ++i) zz[i] = res[i] / M.diag[i];
		const double rz_new = dot(res, zz);
		const double beta = rz_new / rz;
		rz = rz_new;
		for (size_t i = 0; i < n; ++i) p[i] = zz[i] + beta * p[i];
	}
	return it;
}

using Precond = std::function<void(const std::vector<double>&, std::vector<double>&)>;

// Right-preconditioned restarted GMRES in its flexible form (Saad 1993):
// the preconditioned vectors z_k = P v_k are kept and the update is
// x += Z coef, so P may vary from one application to the next -- the mass
// solve is an inexact inner CG. The residual reported is the true one.
double SolveGmres(const std::vector<double>& A, const std::vector<double>& b, std::vector<double>& x, int n, int threads, double tol, int m, int max_iter, int& iters, const Precond& P) {
	auto norm = [](const std::vector<double>& v) { double s = 0.0; for (double a : v) s += a * a; return std::sqrt(s); };
	const double bnorm = std::max(norm(b), 1e-300);
	x.assign(static_cast<size_t>(n), 0.0);
	std::vector<double> r(n), Ax(n);
	iters = 0;
	double rel = 1.0;
	while (iters < max_iter) {
		MatVec(A, x, Ax, n, threads);
		for (int i = 0; i < n; ++i) r[i] = b[i] - Ax[i];
		double beta = norm(r);
		rel = beta / bnorm;
		if (rel < tol) break;
		std::vector<std::vector<double>> V, Z;
		V.push_back(r);
		for (double& a : V[0]) a /= beta;
		std::vector<double> H(static_cast<size_t>(m + 1) * m, 0.0);
		std::vector<double> cs(m), sn(m), g(m + 1, 0.0);
		g[0] = beta;
		int k = 0;
		for (; k < m && iters < max_iter; ++k, ++iters) {
			std::vector<double> w(n), z(n);
			P(V[k], z);
			MatVec(A, z, w, n, threads);
			Z.push_back(std::move(z));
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
		for (int j = 0; j < k; ++j) for (int q = 0; q < n; ++q) x[q] += coef[j] * Z[j][q];
		if (rel < tol) break;
	}
	MatVec(A, x, Ax, n, threads);
	for (int i = 0; i < n; ++i) r[i] = b[i] - Ax[i];
	rel = norm(r) / bnorm;
	return rel;
}

Precond JacobiPreconditioner(const std::vector<double>& A, int n) {
	std::vector<double> dinv(n);
	for (int i = 0; i < n; ++i) {
		const double d = A[static_cast<size_t>(i) * n + i];
		if (std::fabs(d) < 1e-300) throw std::runtime_error("galerkin: a zero diagonal in the influence matrix");
		dinv[i] = 1.0 / d;
	}
	return [dinv](const std::vector<double>& y, std::vector<double>& out) { out.resize(y.size()); for (size_t i = 0; i < y.size(); ++i) out[i] = dinv[i] * y[i]; };
}

// P = (-1/2 M)^-1: the free term's inverse, so that A P = I - 2 K M^-1 is
// the identity plus a compact part.
Precond MassPreconditioner(const MassCsr* M, const Options& options) {
	const int max_iter = std::max(1, options.mass_cg_max_iterations);
	const double tol = options.mass_cg_tolerance;
	return [M, max_iter, tol](const std::vector<double>& y, std::vector<double>& out) {
		MassSolveCg(*M, y, out, max_iter, tol);
		for (double& v : out) v *= -2.0;
	};
}

void TransposeInPlace(std::vector<double>& A, int n, int threads) {
	ParallelFor(static_cast<size_t>(n), [&](size_t i) {
		for (size_t j = i + 1; j < static_cast<size_t>(n); ++j) std::swap(A[i * n + j], A[j * n + i]);
	}, threads, 8);
}

// ---------------------------------------------------------------------------
// Small dense inverse (6 x 6 at most), Gauss-Jordan with pivoting, over T
// ---------------------------------------------------------------------------

template <class T, int N>
bool Invert(T (&a)[N][N]) {
	T inv[N][N];
	for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) inv[i][j] = T(i == j ? 1.0 : 0.0);
	for (int c = 0; c < N; ++c) {
		int p = c;
		for (int r = c + 1; r < N; ++r) if (std::fabs(Value(a[r][c])) > std::fabs(Value(a[p][c]))) p = r;
		if (std::fabs(Value(a[p][c])) < 1e-300) return false;
		if (p != c) for (int j = 0; j < N; ++j) { std::swap(a[c][j], a[p][j]); std::swap(inv[c][j], inv[p][j]); }
		const T d = T(1.0) / a[c][c];
		for (int j = 0; j < N; ++j) { a[c][j] = a[c][j] * d; inv[c][j] = inv[c][j] * d; }
		for (int r = 0; r < N; ++r) {
			if (r == c) continue;
			const T f = a[r][c];
			// No early-out on a zero VALUE: over duals the entry can be zero with
			// a nonzero derivative (a symmetric triangle's Vandermonde has exact
			// zeros), and skipping the row operation drops that derivative --
			// the adjoint's 4% error on the icosahedron, 2026-12-22.
			for (int j = 0; j < N; ++j) { a[r][j] = a[r][j] - f * a[c][j]; inv[r][j] = inv[r][j] - f * inv[c][j]; }
		}
	}
	for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) a[i][j] = inv[i][j];
	return true;
}

template <class T> void Monomials6(const T& xi, const T& eta, T* m) {
	m[0] = T(1.0); m[1] = xi; m[2] = eta; m[3] = xi * xi * 0.5; m[4] = xi * eta; m[5] = eta * eta * 0.5;
}

// The nodal-to-monomial map of the P2 doublet on a triangle panel (N_a =
// sum_c C[a][c] m_c), from the six node positions in the panel frame.
template <class T> bool DoubletMap(const PanelT<T>& fp, const V3<T>* nodes, T (&Cm)[6][6]) {
	T V[6][6];
	for (int k = 0; k < 6; ++k) {
		const V3<T> q = fp.ToLocal(nodes[k]);
		Monomials6(q.x, q.y, V[k]);
	}
	if (!Invert<T, 6>(V)) return false;
	for (int a = 0; a < 6; ++a) for (int c = 0; c < 6; ++c) Cm[a][c] = V[c][a];
	return true;
}

// sigma's monomial coefficients from its three corner values.
template <class T> void SourceCoefficients(const PanelT<T>& fp, const double* s, T (&sig)[3], T (&Bk)[3][3]) {
	T V[3][3];
	for (int k = 0; k < 3; ++k) { V[k][0] = T(1.0); V[k][1] = fp.xi[k]; V[k][2] = fp.eta[k]; }
	if (!Invert<T, 3>(V)) {
		for (int c = 0; c < 3; ++c) for (int k = 0; k < 3; ++k) Bk[k][c] = T(c == 0 ? 1.0 / 3.0 : 0.0);
	} else {
		for (int c = 0; c < 3; ++c) for (int k = 0; k < 3; ++k) Bk[k][c] = V[c][k];   // coef_c = sum_k Bk[k][c] s_k
	}
	for (int c = 0; c < 3; ++c) { sig[c] = T(0.0); for (int k = 0; k < 3; ++k) sig[c] += Bk[k][c] * s[k]; }
}

// The monomial rows of the wake edge's three functions l_k(s) on a
// parallelogram quad, s = s0 + p xi + q eta from the first three corners.
template <class T> bool WakeMap(const PanelT<T>& fp, const V3<T>* corner, const double* s_at_corner, T (&c)[3][6]) {
	T V[3][3];
	for (int k = 0; k < 3; ++k) { const V3<T> q = fp.ToLocal(corner[k]); V[k][0] = T(1.0); V[k][1] = q.x; V[k][2] = q.y; }
	if (!Invert<T, 3>(V)) return false;
	T s0(0.0), p(0.0), q(0.0);
	for (int k = 0; k < 3; ++k) { s0 += V[0][k] * s_at_corner[k]; p += V[1][k] * s_at_corner[k]; q += V[2][k] * s_at_corner[k]; }
	const T S1[6] = {s0, p, q, T(0.0), T(0.0), T(0.0)};
	const T S2[6] = {s0 * s0, s0 * p * 2.0, s0 * q * 2.0, p * p * 2.0, p * q * 2.0, q * q * 2.0};
	for (int cc = 0; cc < 6; ++cc) {
		const T one(cc == 0 ? 1.0 : 0.0);
		c[0][cc] = one - S1[cc] * 3.0 + S2[cc] * 2.0;
		c[1][cc] = -S1[cc] + S2[cc] * 2.0;
		c[2][cc] = S1[cc] * 4.0 - S2[cc] * 4.0;
	}
	return true;
}

double PointPanelDistance(const Vec3& P, const PanelT<double>& p) {
	return PointPolygonDistanceT(V3<double>(P), p.corner, p.n);
}

// ---------------------------------------------------------------------------
// Per-body topology, unknowns, source patches
// ---------------------------------------------------------------------------

uint64_t EdgeKey(int a, int b) { return (static_cast<uint64_t>(std::min(a, b)) << 32) | static_cast<uint32_t>(std::max(a, b)); }

struct BodyTopology {
	const TriMesh* mesh = nullptr;
	int first_panel = 0;
	std::vector<std::array<int, 3>> tri_edge;
	std::vector<std::array<int, 2>> edge_tris;
	std::vector<char> shedding;
	std::vector<std::vector<std::pair<int, int>>> vert_tris;
	std::vector<Vec3> normal;
	std::vector<double> area;
	std::vector<std::array<int, 3>> vert_component;
	std::vector<std::array<int, 3>> source_patch;    // per (triangle, corner): the patch id (VertexLinear) or -1
	std::vector<Vec3> patch_sum;                     // per patch, the angle-weighted normal sum (before normalising)
	std::vector<Vec3> patch_normal;
};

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
		const Vec3 cr = aerotelic::Cross(mesh.vertices[tr[1]] - mesh.vertices[tr[0]], mesh.vertices[tr[2]] - mesh.vertices[tr[0]]);
		T.area[t] = 0.5 * aerotelic::Length(cr);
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
			} else {
				e = it->second;
				if (T.edge_tris[e][1] < 0) T.edge_tris[e][1] = static_cast<int>(t);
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

// The corner angle at corner k of the triangle (v0, v1, v2) and the facet
// normal, over T (the source patch normals' ingredients).
template <class T> void CornerAngleAndNormal(const V3<T>* v, int k, T& angle, V3<T>& normal) {
	const V3<T> e1 = v[(k + 1) % 3] - v[k], e2 = v[(k + 2) % 3] - v[k];
	const T cosang = Dot(e1, e2) / (Length(e1) * Length(e2));
	angle = acos(Clamp11(cosang));
	const V3<T> cr = Cross(v[1] - v[0], v[2] - v[0]);
	normal = cr * (T(1.0) / Length(cr));
}

// ---------------------------------------------------------------------------
// The element loads over T: the force and moment of one triangle (and its
// image) from its six nodal doublets, Cp from the linear velocity at the
// three-point rule, capped points taking the frozen Cp of the forward pass.
// ---------------------------------------------------------------------------

struct ElementCapInfo { bool capped[3] = {false, false, false}; double cp[3] = {0.0, 0.0, 0.0}; };

template <class T> void ElementLoads(const V3<T>* v, const T* mu_n, const Vec3& V, double vinf, const Vec3& ref, bool mirrored, double y0,
	const ElementCapInfo* cap, double vmax, ElementCapInfo* cap_out, V3<T>& F, V3<T>& M) {
	const TriangleRule& rule = TriangleQuadrature(2);
	const V3<T> cr = Cross(v[1] - v[0], v[2] - v[0]);
	const T l = Length(cr);
	const T area = l * 0.5;
	const V3<T> n = cr * (T(1.0) / l);
	V3<T> gl[3];
	for (int i = 0; i < 3; ++i) gl[i] = Cross(n, v[(i + 2) % 3] - v[(i + 1) % 3]) * (T(1.0) / (area * 2.0));
	const V3<T> Vt = V3<T>(V) - n * Dot(n, V3<T>(V));
	F = V3<T>{T(0.0), T(0.0), T(0.0)};
	M = F;
	const V3<T> refT(ref);
	for (size_t q = 0; q < rule.points.size(); ++q) {
		const auto& lam = rule.points[q];
		V3<T> g{T(0.0), T(0.0), T(0.0)};
		for (int i = 0; i < 3; ++i) g += gl[i] * ((4.0 * lam[i] - 1.0) * mu_n[i]);
		const int ei[3] = {0, 1, 2}, ej[3] = {1, 2, 0};
		for (int k = 0; k < 3; ++k) g += (gl[ei[k]] * lam[ej[k]] + gl[ej[k]] * lam[ei[k]]) * (mu_n[3 + k] * 4.0);
		const V3<T> vq = Vt + g;
		T cp = T(1.0) - LengthSq(vq) / (vinf * vinf);
		bool capped = false;
		// The cap is a hard clamp, frozen in the adjoint, on purpose: a C1
		// soft cap was tried (2026-12-23) and made the needle panels' Cp
		// derivative (a quadratic's gradient across a 1e-5 height) flow
		// into CFy and CMz with a size no difference could follow; the
		// capped panels are needles whose pressures are not trusted anyway.
		if (cap) {
			if (cap->capped[q]) { capped = true; cp = T(cap->cp[q]); }
		} else if (vmax > 0.0 && Value(LengthSq(vq)) > vmax * vmax) {
			capped = true;
			cp = T(1.0 - vmax * vmax / (vinf * vinf));
		}
		if (cap_out) { cap_out->capped[q] = capped; cap_out->cp[q] = Value(cp); }
		const double w = rule.weights[q];
		const V3<T> fq = n * (-cp * w * area);
		const V3<T> P = v[0] * lam[0] + v[1] * lam[1] + v[2] * lam[2];
		F += fq;
		M += Cross(P - refT, fq);
		if (mirrored) {
			const V3<T> fi{fq.x, -fq.y, fq.z};
			const V3<T> Pi{P.x, T(2.0 * y0) - P.y, P.z};
			F += fi;
			M += Cross(Pi - refT, fi);
		}
	}
}

// ---------------------------------------------------------------------------
// The workspace of a solve, kept for the adjoint
// ---------------------------------------------------------------------------

struct SourcePanel {
	PanelT<double> fp;
	int dof[6] = {-1, -1, -1, -1, -1, -1};
	double C[6][6] = {};
	double sig[3] = {};
	double s[3] = {};        // the corner source values the panel carries (the image's: its own)
	int body = -1, tri = -1;
	bool image = false;
};

struct WakePanel {
	PanelT<double> fp;
	int up[3] = {-1, -1, -1}, lo[3] = {-1, -1, -1};
	double c[3][6] = {};
	int body = -1, va = -1, vb = -1;   // the shed edge's vertices in the prepared mesh
	Vec3 off0, off1;                   // the frozen route offsets of the segment's two rails
	bool image = false;
};

struct Workspace {
	Options options;
	Vec3 free_stream;
	double vinf = 0.0;
	Vec3 d;
	bool mirrored = false;
	double y0 = 0.0;
	double tiny_area = 0.0;
	tripanel::WakePlan plan;
	std::vector<BodyTopology> topo;
	std::vector<SourcePanel> panels;
	std::vector<int> panel_of_tri;
	std::vector<WakePanel> wakes;
	int N = 0;
	double source_shift = 0.0, S_total = 0.0, Q_before = 0.0;
	// the system
	std::vector<double> A;          // kept for GMRES (then transposed by the adjoint)
	DenseLuFactors lu;              // kept for the direct path
	bool direct = true;
	std::vector<double> rhs, mu;
	std::vector<MassBlock> mass;    // the P2 mass matrix (the preconditioner)
	std::vector<double> mass_diag;
	MassCsr mass_csr;
	// outer rules
	TriangleRule rule_self;
	// post-processing records
	std::vector<std::vector<ElementCapInfo>> caps;   // per body, per triangle
	Vec3 lhat;
	long long pairs_self = 0, pairs_near = 0, pairs_mid = 0, pairs_far = 0;
};

// The outer rule of a pair: by x = (distance from the test centroid to the
// source polygon) / (the test element's extent) against the thresholds
// 2 / near_radii / mid_radii between the rules [subdivided deg 5, deg 5,
// deg 4, deg 2]; in a band of +-blend_width about a threshold BOTH rules
// are used, weighted (1 - w, w) with w a smoothstep of x, so the
// assembled matrix is a C1 function of the vertices.
struct RuleChoice {
	const TriangleRule* a = nullptr;
	const TriangleRule* b = nullptr;   // null: a alone
	double w = 0.0;                    // the weight of b
	int threshold = -1;                // which threshold the band is on (0..2)
	double x = 0.0;
};

const TriangleRule* RuleOfIndex(const Workspace& W, int k) {
	switch (k) {
		case 0: return &W.rule_self;
		case 1: return &TriangleQuadrature(5);
		case 2: return &TriangleQuadrature(4);
		default: return &TriangleQuadrature(2);
	}
}

double RuleThreshold(const Workspace& W, int k) { return k == 0 ? 2.0 : (k == 1 ? W.options.near_radii : W.options.mid_radii); }

RuleChoice ChooseRule(const Workspace& W, const PanelT<double>& test, const PanelT<double>& src, long long* counts) {
	RuleChoice c;
	if (W.options.uniform_rule) { if (counts) ++counts[1]; c.a = &TriangleQuadrature(5); return c; }
	c.x = PointPanelDistance(ToVec3(test.o), src) / std::max(test.extent, 1e-300);
	const double blend = std::max(W.options.blend_width, 0.0);
	for (int k = 0; k < 3; ++k) {
		const double t = RuleThreshold(W, k);
		if (c.x < t * (1.0 - blend)) { c.a = RuleOfIndex(W, k); if (counts) ++counts[k]; return c; }
		if (c.x < t * (1.0 + blend)) {
			c.a = RuleOfIndex(W, k);
			c.b = RuleOfIndex(W, k + 1);
			c.threshold = k;
			c.w = Smoothstep((c.x - t * (1.0 - blend)) / (2.0 * blend * t));
			if (counts) ++counts[k];
			return c;
		}
	}
	c.a = RuleOfIndex(W, 3);
	if (counts) ++counts[3];
	return c;
}

// The blend weight of a pair in a band over T: the same formula with the
// test corners (slots 0..8 of the caller's seeding) and the source corners
// (3n coordinates) as duals, so dw/dX comes out of it.
template <class T> T BlendWeightT(const Workspace& W, const V3<T>* test_corner, const V3<T>* src_corner, int n, int threshold) {
	const double blend = std::max(W.options.blend_width, 0.0);
	const double t = RuleThreshold(W, threshold);
	const V3<T> o = (test_corner[0] + test_corner[1] + test_corner[2]) * (1.0 / 3.0);
	T extent(0.0);
	for (int k = 0; k < 3; ++k) { const T r = Length(test_corner[k] - o); if (Value(r) > Value(extent)) extent = r; }
	const T x = PointPolygonDistanceT(o, src_corner, n) / extent;
	return Smoothstep((x - t * (1.0 - blend)) / (2.0 * blend * t));
}

// ---- preparation: plan, topology, unknowns, sources, panels ----

void Prepare(Workspace& W, const std::vector<tripanel::Body>& bodies, const Vec3& free_stream, const Options& options, Result& res) {
	if (bodies.empty()) throw std::invalid_argument("galerkin: no body to panel");
	W.options = options;
	W.free_stream = free_stream;
	W.vinf = aerotelic::Length(free_stream);
	if (!(W.vinf > 0.0)) throw std::invalid_argument("galerkin: the free stream has no magnitude");
	W.d = free_stream * (1.0 / W.vinf);
	W.plan = tripanel::PlanWakes(bodies, free_stream, options.base);
	Box3 box;
	for (const auto& pb : W.plan.bodies) for (const Vec3& v : pb.mesh.vertices) box.Add(v);
	const double diag = std::max(box.Diagonal(), 1e-300);
	W.tiny_area = 1e-20 * diag * diag;
	W.mirrored = options.base.symmetry_y.has_value();
	W.y0 = options.base.symmetry_y.value_or(0.0);
	W.rule_self = SubdividedRule(std::max(0, options.near_subdivisions));
	const bool mirrored = W.mirrored;
	const double y0 = W.y0;
	auto mirror = [y0](Vec3 p) { p.y = 2.0 * y0 - p.y; return p; };
	auto mirror_dir = [](Vec3 v) { v.y = -v.y; return v; };

	std::vector<std::vector<std::array<int, 2>>> shed(W.plan.bodies.size());
	for (size_t k = 0; k < W.plan.strips.size(); ++k) shed[W.plan.strips[k].body].push_back(W.plan.strip_vertices[k]);

	W.topo.resize(W.plan.bodies.size());
	res.dofs.resize(W.plan.bodies.size());
	int next_dof = 0;
	int n_tri_total = 0;
	const double cos_crease = std::cos(options.crease_angle_deg * kPi / 180.0);
	for (size_t bi = 0; bi < W.plan.bodies.size(); ++bi) {
		const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[bi];
		BodyTopology& T = W.topo[bi];
		T = BuildTopology(pb.mesh, pb.first_panel, shed[bi], W.tiny_area);
		BodyDofs& D = res.dofs[bi];
		const size_t nt = pb.mesh.triangles.size();
		n_tri_total += static_cast<int>(nt);
		const int first = next_dof;
		T.vert_component = FanComponents(T, [&](int e) { return T.shedding[e] != 0; }, next_dof, &D.cloned_vertices);
		D.vertex_unknowns = next_dof - first;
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
		D.sigma.resize(nt);
		if (options.source == SourceMode::FacetConstant) {
			for (size_t t = 0; t < nt; ++t) {
				const double s = T.area[t] > W.tiny_area ? -aerotelic::Dot(free_stream, T.normal[t]) : 0.0;
				D.sigma[t] = {s, s, s};
			}
			T.source_patch.assign(nt, {-1, -1, -1});
			D.source_patches = 0;
		} else {
			int next_patch = 0;
			T.source_patch = FanComponents(T, [&](int e) {
				if (T.shedding[e]) return true;
				const int t0 = T.edge_tris[e][0], t1 = T.edge_tris[e][1];
				if (t0 < 0 || t1 < 0) return false;
				return aerotelic::Dot(T.normal[t0], T.normal[t1]) < cos_crease;
			}, next_patch, nullptr);
			D.source_patches = next_patch;
			T.patch_sum.assign(next_patch, Vec3{0.0, 0.0, 0.0});
			for (size_t t = 0; t < nt; ++t) {
				if (!(T.area[t] > W.tiny_area)) continue;
				const auto& tr = pb.mesh.triangles[t];
				const V3<double> v[3] = {V3<double>(pb.mesh.vertices[tr[0]]), V3<double>(pb.mesh.vertices[tr[1]]), V3<double>(pb.mesh.vertices[tr[2]])};
				for (int k = 0; k < 3; ++k) {
					double ang; V3<double> nrm;
					CornerAngleAndNormal(v, k, ang, nrm);
					T.patch_sum[T.source_patch[t][k]] += ToVec3(nrm) * ang;
				}
			}
			T.patch_normal.resize(next_patch);
			for (int p = 0; p < next_patch; ++p) T.patch_normal[p] = Normalized(T.patch_sum[p]);
			for (size_t t = 0; t < nt; ++t) {
				for (int k = 0; k < 3; ++k) D.sigma[t][k] = T.area[t] > W.tiny_area ? -aerotelic::Dot(free_stream, T.patch_normal[T.source_patch[t][k]]) : 0.0;
			}
		}
	}
	W.N = next_dof;
	res.unknowns = W.N;
	if (W.N > options.max_unknowns) throw std::invalid_argument("galerkin: " + std::to_string(W.N) + " unknowns exceed the limit of " + std::to_string(options.max_unknowns) + ": coarsen the grids on the Mesh tab");

	// Net source and the shift.
	double Q = 0.0, S_total = 0.0;
	for (size_t bi = 0; bi < W.plan.bodies.size(); ++bi) {
		const BodyTopology& T = W.topo[bi];
		for (size_t t = 0; t < T.area.size(); ++t) {
			if (!(T.area[t] > W.tiny_area)) continue;
			Q += T.area[t] / 3.0 * (res.dofs[bi].sigma[t][0] + res.dofs[bi].sigma[t][1] + res.dofs[bi].sigma[t][2]);
			S_total += T.area[t];
		}
	}
	W.Q_before = Q;
	W.S_total = S_total;
	res.net_source = S_total > 0.0 ? Q / (W.vinf * S_total) : 0.0;
	W.source_shift = 0.0;
	if (options.zero_net_source && S_total > 0.0) {
		W.source_shift = Q / S_total;
		for (size_t bi = 0; bi < W.plan.bodies.size(); ++bi) {
			const BodyTopology& T = W.topo[bi];
			for (size_t t = 0; t < T.area.size(); ++t) if (T.area[t] > W.tiny_area) for (int k = 0; k < 3; ++k) res.dofs[bi].sigma[t][k] -= W.source_shift;
		}
		double Q2 = 0.0;
		for (size_t bi = 0; bi < W.plan.bodies.size(); ++bi) {
			const BodyTopology& T = W.topo[bi];
			for (size_t t = 0; t < T.area.size(); ++t) if (T.area[t] > W.tiny_area) Q2 += T.area[t] / 3.0 * (res.dofs[bi].sigma[t][0] + res.dofs[bi].sigma[t][1] + res.dofs[bi].sigma[t][2]);
		}
		res.net_source_after = Q2 / (W.vinf * S_total);
	} else {
		res.net_source_after = res.net_source;
	}

	// The source panels (bodies, images).
	W.panels.clear();
	W.panels.reserve(static_cast<size_t>(n_tri_total) * (mirrored ? 2 : 1));
	W.panel_of_tri.clear();
	W.panel_of_tri.reserve(n_tri_total);
	for (size_t bi = 0; bi < W.plan.bodies.size(); ++bi) {
		const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[bi];
		const BodyDofs& D = res.dofs[bi];
		for (size_t t = 0; t < pb.mesh.triangles.size(); ++t) {
			const auto& tr = pb.mesh.triangles[t];
			const V3<double> v[3] = {V3<double>(pb.mesh.vertices[tr[0]]), V3<double>(pb.mesh.vertices[tr[1]]), V3<double>(pb.mesh.vertices[tr[2]])};
			SourcePanel sp;
			sp.body = static_cast<int>(bi);
			sp.tri = static_cast<int>(t);
			sp.fp = MakePanelT(v, 3);
			if (sp.fp.area <= W.tiny_area) sp.fp.degenerate = true;
			for (int k = 0; k < 6; ++k) sp.dof[k] = D.doublet[t][k];
			for (int k = 0; k < 3; ++k) sp.s[k] = D.sigma[t][k];
			if (!sp.fp.degenerate) {
				const V3<double> nodes[6] = {v[0], v[1], v[2], (v[0] + v[1]) * 0.5, (v[1] + v[2]) * 0.5, (v[2] + v[0]) * 0.5};
				if (!DoubletMap(sp.fp, nodes, sp.C)) sp.fp.degenerate = true;
				double Bk[3][3];
				SourceCoefficients(sp.fp, sp.s, sp.sig, Bk);
			}
			W.panel_of_tri.push_back(static_cast<int>(W.panels.size()));
			W.panels.push_back(sp);
			if (mirrored) {
				SourcePanel im;
				im.body = sp.body; im.tri = sp.tri; im.image = true;
				const V3<double> w[3] = {V3<double>(mirror(ToVec3(v[0]))), V3<double>(mirror(ToVec3(v[2]))), V3<double>(mirror(ToVec3(v[1])))};
				im.fp = MakePanelT(w, 3);
				if (im.fp.area <= W.tiny_area || sp.fp.degenerate) im.fp.degenerate = true;
				const int order[6] = {0, 2, 1, 5, 4, 3};
				for (int k = 0; k < 6; ++k) im.dof[k] = D.doublet[t][order[k]];
				if (!im.fp.degenerate) {
					const V3<double> nodes[6] = {w[0], w[1], w[2], (w[0] + w[1]) * 0.5, (w[1] + w[2]) * 0.5, (w[2] + w[0]) * 0.5};
					if (!DoubletMap(im.fp, nodes, im.C)) im.fp.degenerate = true;
					if (options.source == SourceMode::FacetConstant) {
						const double sv = -aerotelic::Dot(free_stream, mirror_dir(W.topo[bi].normal[t])) - W.source_shift;
						im.s[0] = im.s[1] = im.s[2] = sv;
					} else {
						const int corner_of[3] = {0, 2, 1};
						for (int k = 0; k < 3; ++k) {
							const Vec3 n = W.topo[bi].patch_normal[W.topo[bi].source_patch[t][corner_of[k]]];
							im.s[k] = -aerotelic::Dot(free_stream, mirror_dir(n)) - W.source_shift;
						}
					}
					double Bk[3][3];
					SourceCoefficients(im.fp, im.s, im.sig, Bk);
				}
				W.panels.push_back(im);
			}
		}
	}
	// Wake quads.
	W.wakes.clear();
	for (size_t k = 0; k < W.plan.strips.size(); ++k) {
		const tripanel::WakeStrip& w = W.plan.strips[k];
		const int bi = w.body;
		const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[bi];
		const BodyDofs& D = res.dofs[bi];
		const int tu = w.upper - pb.first_panel, tl = w.lower - pb.first_panel;
		const int va = W.plan.strip_vertices[k][0], vb = W.plan.strip_vertices[k][1];
		auto dofs_of = [&](int t, int* out) {
			const auto& tr = pb.mesh.triangles[t];
			int ca = -1, cb = -1;
			for (int c = 0; c < 3; ++c) { if (tr[c] == va) ca = c; if (tr[c] == vb) cb = c; }
			if (ca < 0 || cb < 0) return false;
			out[0] = D.doublet[t][ca];
			out[1] = D.doublet[t][cb];
			const int e = (cb == (ca + 1) % 3) ? ca : cb;
			out[2] = D.doublet[t][3 + e];
			return true;
		};
		int up[3], lo[3];
		if (!dofs_of(tu, up) || !dofs_of(tl, lo)) continue;
		const Vec3 a = pb.mesh.vertices[va], b = pb.mesh.vertices[vb];
		for (size_t s = 0; s + 1 < w.a_path.size(); ++s) {
			const Vec3 off0 = w.a_path[s] - a, off1 = w.a_path[s + 1] - a;
			const V3<double> c[4] = {V3<double>(b + off0), V3<double>(a + off0), V3<double>(a + off1), V3<double>(b + off1)};
			const double sv[4] = {1.0, 0.0, 0.0, 1.0};
			WakePanel wp;
			wp.fp = MakePanelT(c, 4);
			if (wp.fp.degenerate || !WakeMap(wp.fp, c, sv, wp.c)) continue;
			for (int i = 0; i < 3; ++i) { wp.up[i] = up[i]; wp.lo[i] = lo[i]; }
			wp.body = bi; wp.va = va; wp.vb = vb; wp.off0 = off0; wp.off1 = off1;
			W.wakes.push_back(wp);
			if (mirrored) {
				const V3<double> m[4] = {V3<double>(mirror(b + off0)), V3<double>(mirror(b + off1)), V3<double>(mirror(a + off1)), V3<double>(mirror(a + off0))};
				const double sm[4] = {1.0, 1.0, 0.0, 0.0};
				WakePanel wm = wp;
				wm.image = true;
				wm.fp = MakePanelT(m, 4);
				if (wm.fp.degenerate || !WakeMap(wm.fp, m, sm, wm.c)) continue;
				W.wakes.push_back(wm);
			}
		}
	}
	W.lhat = Vec3{0.0, 0.0, 1.0};
	if (options.base.lift_direction) W.lhat = Normalized(*options.base.lift_direction);
	else {
		W.lhat = Vec3{0.0, 0.0, 1.0} - W.d * W.d.z;
		W.lhat = aerotelic::LengthSq(W.lhat) > 1e-24 ? Normalized(W.lhat) : Vec3{0.0, 0.0, 1.0};
	}
}

// ---- assembly ----

void Assemble(Workspace& W, Result& res) {
	const int N = W.N;
	const size_t NN = static_cast<size_t>(N);
	const int threads = W.options.base.threads;
	try { W.A.assign(NN * NN, 0.0); } catch (const std::bad_alloc&) {
		throw std::runtime_error("galerkin: out of memory for " + std::to_string(N) + " x " + std::to_string(N) + " influence coefficients: coarsen the grids");
	}
	W.rhs.assign(NN, 0.0);
	std::vector<std::mutex> locks(NN);
	const TriangleRule& rule_mass = TriangleQuadrature(5);
	std::mutex count_lock;
	long long counts[4] = {0, 0, 0, 0};
	const int n_tests = static_cast<int>(W.panel_of_tri.size());
	const double far_ratio = W.options.far_ratio;
	const double blend = std::max(W.options.blend_width, 0.0);
	W.mass.assign(static_cast<size_t>(n_tests), MassBlock{});

	ParallelFor(static_cast<size_t>(n_tests), [&](size_t ti) {
		const SourcePanel& test = W.panels[W.panel_of_tri[ti]];
		MassBlock& mb = W.mass[ti];
		for (int a = 0; a < 6; ++a) { mb.dof[a] = test.dof[a]; for (int b = 0; b < 6; ++b) mb.M[a][b] = 0.0; }
		if (test.fp.degenerate) return;
		thread_local std::vector<double> rows;
		rows.assign(6 * NN, 0.0);
		double rhs6[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
		const double area_i = test.fp.area;
		long long local[4] = {0, 0, 0, 0};
		struct QPoint { Vec3 P; double w; std::array<double, 6> N; };
		thread_local std::vector<QPoint> qpts;
		// The points of a rule, their weights scaled by `scale` (the blend).
		auto points_of = [&](const TriangleRule& r, double scale) {
			qpts.resize(r.points.size());
			for (size_t q = 0; q < r.points.size(); ++q) {
				const auto& l = r.points[q];
				qpts[q].P = ToVec3(test.fp.corner[0] * l[0] + test.fp.corner[1] * l[1] + test.fp.corner[2] * l[2]);
				qpts[q].w = r.weights[q] * area_i * scale;
				qpts[q].N = P2Basis(l);
			}
		};
		for (size_t q = 0; q < rule_mass.points.size(); ++q) {
			const std::array<double, 6> Nq = P2Basis(rule_mass.points[q]);
			const double w = rule_mass.weights[q] * area_i;
			for (int a = 0; a < 6; ++a) for (int b = 0; b < 6; ++b) { rows[static_cast<size_t>(a) * NN + test.dof[b]] += -0.5 * w * Nq[a] * Nq[b]; mb.M[a][b] += w * Nq[a] * Nq[b]; }
		}
		auto source_points = [&](const SourcePanel& src) {
			for (const QPoint& qp : qpts) {
				const PotT<double> pot = PotentialsAtT(src.fp, V3<double>(qp.P), far_ratio, blend);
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
		};
		auto wake_points = [&](const WakePanel& wk) {
			for (const QPoint& qp : qpts) {
				const PotT<double> pot = PotentialsAtT(wk.fp, V3<double>(qp.P), far_ratio, blend);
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
		};
		for (const SourcePanel& src : W.panels) {
			if (src.fp.degenerate) continue;
			const RuleChoice rc = ChooseRule(W, test.fp, src.fp, local);
			points_of(*rc.a, rc.b ? 1.0 - rc.w : 1.0);
			source_points(src);
			if (rc.b) { points_of(*rc.b, rc.w); source_points(src); }
		}
		for (const WakePanel& wk : W.wakes) {
			const RuleChoice rc = ChooseRule(W, test.fp, wk.fp, local);
			points_of(*rc.a, rc.b ? 1.0 - rc.w : 1.0);
			wake_points(wk);
			if (rc.b) { points_of(*rc.b, rc.w); wake_points(wk); }
		}
		for (int a = 0; a < 6; ++a) {
			const int r = test.dof[a];
			std::lock_guard<std::mutex> guard(locks[r]);
			double* dst = &W.A[static_cast<size_t>(r) * NN];
			const double* src = &rows[static_cast<size_t>(a) * NN];
			for (size_t j = 0; j < NN; ++j) dst[j] += src[j];
			W.rhs[r] += rhs6[a];
		}
		std::lock_guard<std::mutex> guard(count_lock);
		for (int k = 0; k < 4; ++k) counts[k] += local[k];
	}, threads, 2);
	W.pairs_self = counts[0]; W.pairs_near = counts[1]; W.pairs_mid = counts[2]; W.pairs_far = counts[3];
	res.pairs_self = counts[0]; res.pairs_near = counts[1]; res.pairs_mid = counts[2]; res.pairs_far = counts[3];
	for (size_t r = 0; r < NN; ++r) if (W.A[r * NN + r] == 0.0) { W.A[r * NN + r] = 1.0; W.rhs[r] = 0.0; }
	W.mass_diag.assign(NN, 0.0);
	for (const MassBlock& b : W.mass) for (int a = 0; a < 6; ++a) if (b.dof[a] >= 0) W.mass_diag[b.dof[a]] += b.M[a][a];
	W.mass_csr = BuildMassCsr(W.mass, static_cast<int>(NN));
}

void SolveSystem(Workspace& W, Result& res, bool keep_for_adjoint) {
	tripanel::Solution& sol = res.solution;
	const int N = W.N;
	const int threads = W.options.base.threads;
	W.mu.assign(static_cast<size_t>(N), 0.0);
	if (N <= W.options.direct_max_unknowns) {
		W.direct = true;
		W.mu = W.rhs;
		W.lu = FactorLu(std::move(W.A), N, threads);   // the factors replace the matrix (the adjoint solves on them)
		W.A.clear(); W.A.shrink_to_fit();
		sol.pivot_ratio = W.lu.pivot_ratio;
		LuSolve(W.lu, W.mu);
		sol.direct = true;
		if (!keep_for_adjoint) { W.lu.lu.clear(); W.lu.lu.shrink_to_fit(); }
	} else {
		W.direct = false;
		sol.direct = false;
		const Precond P = W.options.preconditioner == Options::Preconditioner::Mass ? MassPreconditioner(&W.mass_csr, W.options) : JacobiPreconditioner(W.A, N);
		sol.residual = SolveGmres(W.A, W.rhs, W.mu, N, threads, W.options.base.gmres_tolerance, W.options.base.gmres_restart, W.options.base.gmres_max_iterations, sol.iterations, P);
		if (!(sol.residual < 1e-4)) throw std::runtime_error("galerkin: GMRES did not converge (relative residual " + std::to_string(sol.residual) + " after " + std::to_string(sol.iterations) + " iterations)");
		if (!keep_for_adjoint) { W.A.clear(); W.A.shrink_to_fit(); }
	}
	res.mu = W.mu;
	sol.unknowns = N;
}

// ---------------------------------------------------------------------------
// The Trefftz-plane induced drag, over T
// ---------------------------------------------------------------------------
//
// Far downstream every shed edge's sheet is a straight trace in the plane
// normal to the stream: the projection of the strip's far end (a_end, b_end)
// along d. The doublet jump Gamma(s) is the edge's quadratic (nodes a, b,
// midpoint), so the trailing vorticity density along +d is kappa(s) =
// sigma dGamma/ds, sigma = (n_w x s_hat) . d the sheet's orientation (-1 for
// a strip built as (b, a, a', b'), +1 for its image: vorticity is axial). The
// kinetic energy per unit length of the two-dimensional flow of these
// filaments is T = -(rho / 4 pi) INT INT kappa kappa' ln|r - r'| (Kelvin:
// sum kappa ds = 0), and T is the induced drag: C_Di = -(1 / (2 pi V^2 S))
// INT INT kappa(s) kappa(s') ln|r(s) - r(s')| ds ds'. The inner integral
// over a straight trace with linear kappa is closed form (a 2-D source
// panel of linear strength), the outer by Gauss-Legendre on four
// sub-intervals of each trace (the integrand has x ln x ends at a shared
// endpoint).

template <class T> struct TStrip {
	T p0x, p0y, p1x, p1y;   // the trace's ends in the Trefftz plane (e1, e2)
	T gamma[3];             // Gamma at a, at b, at the midpoint
	double sign = -1.0;
};

template <class T> void TrefftzTrace(const V3<T>& a_end, const V3<T>& b_end, const Vec3& e1, const Vec3& e2, TStrip<T>& s) {
	const V3<T> E1(e1), E2(e2);
	s.p0x = Dot(a_end, E1); s.p0y = Dot(a_end, E2);
	s.p1x = Dot(b_end, E1); s.p1y = Dot(b_end, E2);
}

// INT_0^L (k0 + k1 s') ln|r - p(s')| ds' for the trace of `j` and the point (rx, ry).
template <class T> T TrefftzInnerT(const TStrip<T>& j, const T& k0, const T& k1, const T& rx, const T& ry) {
	const T tx0 = j.p1x - j.p0x, ty0 = j.p1y - j.p0y;
	const T L = sqrt(tx0 * tx0 + ty0 * ty0);
	const T tx = tx0 / L, ty = ty0 / L;
	const T nx = -ty, ny = tx;
	const T x = (rx - j.p0x) * tx + (ry - j.p0y) * ty;
	const T h = (rx - j.p0x) * nx + (ry - j.p0y) * ny;
	const bool flat = std::fabs(Value(h)) < 1e-13 * Value(L);
	auto F0 = [&](const T& u) {
		const T q = FloorAt(u * u + h * h, 1e-300);
		T f = u * log(q) * 0.5 - u;
		if (!flat) f += h * atan(u / h);
		return f;
	};
	auto F1 = [&](const T& u) {
		const T q = FloorAt(u * u + h * h, 1e-300);
		return (q * log(q) - u * u) * 0.25;
	};
	const T u1 = -x, u2 = L - x;
	return (k0 + k1 * x) * (F0(u2) - F0(u1)) + k1 * (F1(u2) - F1(u1));
}

template <class T> T TrefftzDragT(const std::vector<TStrip<T>>& S, double vinf, double area) {
	static const double gx[6] = {-0.9324695142031521, -0.6612093864662645, -0.2386191860831969, 0.2386191860831969, 0.6612093864662645, 0.9324695142031521};
	static const double gw[6] = {0.1713244923791704, 0.3607615730481386, 0.4679139345726910, 0.4679139345726910, 0.3607615730481386, 0.1713244923791704};
	T E(0.0);
	for (const TStrip<T>& i : S) {
		const T dx = i.p1x - i.p0x, dy = i.p1y - i.p0y;
		const T Li = sqrt(dx * dx + dy * dy);
		const T c0 = i.gamma[0] * (-3.0) - i.gamma[1] + i.gamma[2] * 4.0;
		const T c1 = i.gamma[0] * 4.0 + i.gamma[1] * 4.0 - i.gamma[2] * 8.0;
		for (int sub = 0; sub < 4; ++sub) {
			for (int q = 0; q < 6; ++q) {
				const double sh = (sub + 0.5 * (gx[q] + 1.0)) / 4.0;   // s_hat in [0, 1]
				const double w = 0.5 * gw[q] / 4.0;                     // over s_hat
				const T kappa = (c0 + c1 * sh) * (i.sign / 1.0) / Li;  // per unit s
				const T rx = i.p0x + dx * sh, ry = i.p0y + dy * sh;
				T phi(0.0);
				for (const TStrip<T>& j : S) {
					const T djx = j.p1x - j.p0x, djy = j.p1y - j.p0y;
					const T Lj = sqrt(djx * djx + djy * djy);
					const T cj0 = j.gamma[0] * (-3.0) - j.gamma[1] + j.gamma[2] * 4.0;
					const T cj1 = j.gamma[0] * 4.0 + j.gamma[1] * 4.0 - j.gamma[2] * 8.0;
					const T k0 = cj0 * (j.sign) / Lj, k1 = cj1 * (j.sign) / (Lj * Lj);
					phi += TrefftzInnerT(j, k0, k1, rx, ry);
				}
				E += kappa * phi * (w * Li);   // ds = L ds_hat
			}
		}
	}
	return E * (-1.0 / (2.0 * kPi * vinf * vinf * std::max(area, 1e-300)));
}

// The Trefftz-plane basis normal to the stream.
void TrefftzBasis(const Vec3& d, Vec3& e1, Vec3& e2) {
	Vec3 up{0.0, 0.0, 1.0};
	if (std::fabs(aerotelic::Dot(d, up)) > 0.9) up = Vec3{0.0, 1.0, 0.0};
	e1 = Normalized(aerotelic::Cross(d, up));
	e2 = aerotelic::Cross(d, e1);
}

// The strips of a solved case as TStrip<double>: the originals and, with
// the plane, their images. `strip_index` says which plan strip each is
// (the image's the same index) and `image` which are images.
void TrefftzStrips(const Workspace& W, const std::vector<double>& mu, const Result& res, std::vector<TStrip<double>>& out, std::vector<int>& strip_index, std::vector<char>& image) {
	out.clear(); strip_index.clear(); image.clear();
	Vec3 e1, e2;
	TrefftzBasis(W.d, e1, e2);
	for (size_t k = 0; k < W.plan.strips.size(); ++k) {
		const tripanel::WakeStrip& w = W.plan.strips[k];
		const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[w.body];
		const BodyDofs& D = res.dofs[w.body];
		const int tu = w.upper - pb.first_panel, tl = w.lower - pb.first_panel;
		const int va = W.plan.strip_vertices[k][0], vb = W.plan.strip_vertices[k][1];
		auto nodes = [&](int t, int* o) {
			const auto& tr = pb.mesh.triangles[t];
			int ca = -1, cb = -1;
			for (int c = 0; c < 3; ++c) { if (tr[c] == va) ca = c; if (tr[c] == vb) cb = c; }
			if (ca < 0 || cb < 0) return false;
			o[0] = D.doublet[t][ca]; o[1] = D.doublet[t][cb]; o[2] = D.doublet[t][3 + ((cb == (ca + 1) % 3) ? ca : cb)];
			return true;
		};
		int up[3], lo[3];
		if (!nodes(tu, up) || !nodes(tl, lo) || w.a_path.size() < 2) continue;
		TStrip<double> s;
		for (int i = 0; i < 3; ++i) s.gamma[i] = mu[up[i]] - mu[lo[i]];
		// The orientation from the first quad (b, a, a', b').
		const Vec3 a = w.a_path[0], b = w.b_path[0];
		const Vec3 nw = Normalized(aerotelic::Cross(a - b, w.a_path[1] - b));
		const Vec3 sh = Normalized(b - a);
		s.sign = aerotelic::Dot(aerotelic::Cross(nw, sh), W.d) < 0.0 ? -1.0 : 1.0;
		TrefftzTrace(V3<double>(w.a_path.back()), V3<double>(w.b_path.back()), e1, e2, s);
		out.push_back(s); strip_index.push_back(static_cast<int>(k)); image.push_back(0);
		if (W.mirrored) {
			TStrip<double> m = s;
			m.sign = -s.sign;
			auto mirror = [&](Vec3 p) { p.y = 2.0 * W.y0 - p.y; return p; };
			TrefftzTrace(V3<double>(mirror(w.a_path.back())), V3<double>(mirror(w.b_path.back())), e1, e2, m);
			out.push_back(m); strip_index.push_back(static_cast<int>(k)); image.push_back(1);
		}
	}
}

// ---- post-processing ----

void Post(Workspace& W, Result& res) {
	tripanel::Solution& sol = res.solution;
	const Vec3 ref = W.options.base.moment_reference;
	const double inv_s = 1.0 / std::max(W.options.base.reference_area, 1e-300);
	const double vinf = W.vinf;
	const double vmax = W.options.base.max_speed_ratio > 0.0 ? W.options.base.max_speed_ratio * vinf : 0.0;
	W.caps.assign(W.plan.bodies.size(), {});
	sol.bodies.clear();
	sol.bodies.reserve(W.plan.bodies.size());
	sol.force_coefficient = Vec3{0.0, 0.0, 0.0};
	sol.moment_coefficient = Vec3{0.0, 0.0, 0.0};
	sol.notes.clear();
	for (size_t bi = 0; bi < W.plan.bodies.size(); ++bi) {
		const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[bi];
		const BodyDofs& D = res.dofs[bi];
		const BodyTopology& T = W.topo[bi];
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
		W.caps[bi].resize(pb.mesh.triangles.size());
		Vec3 F{0.0, 0.0, 0.0}, M{0.0, 0.0, 0.0};
		double capped_area = 0.0, body_area = 0.0;
		for (size_t t = 0; t < pb.mesh.triangles.size(); ++t) {
			const auto& tr = pb.mesh.triangles[t];
			const V3<double> v[3] = {V3<double>(pb.mesh.vertices[tr[0]]), V3<double>(pb.mesh.vertices[tr[1]]), V3<double>(pb.mesh.vertices[tr[2]])};
			tripanel::PanelResult& r = br.panels[t];
			r.centre = ToVec3((v[0] + v[1] + v[2]) * (1.0 / 3.0));
			r.normal = T.normal[t];
			r.area = T.area[t] > W.tiny_area ? T.area[t] : 0.0;
			r.sigma = (D.sigma[t][0] + D.sigma[t][1] + D.sigma[t][2]) / 3.0;
			if (!(r.area > 0.0)) { r.cp = 0.0; r.velocity = W.free_stream; r.mu = 0.0; continue; }
			double mu_n[6];
			for (int k = 0; k < 6; ++k) mu_n[k] = W.mu[D.doublet[t][k]];
			// Centroid values.
			{
				const Vec3& n = T.normal[t];
				Vec3 gl[3];
				for (int i = 0; i < 3; ++i) gl[i] = aerotelic::Cross(n, ToVec3(v[(i + 2) % 3] - v[(i + 1) % 3])) * (1.0 / (2.0 * T.area[t]));
				Vec3 g{0.0, 0.0, 0.0};
				for (int i = 0; i < 3; ++i) g += gl[i] * ((4.0 / 3.0 - 1.0) * mu_n[i]);
				const int ei[3] = {0, 1, 2}, ej[3] = {1, 2, 0};
				for (int k = 0; k < 3; ++k) g += (gl[ei[k]] + gl[ej[k]]) * (4.0 / 3.0 * mu_n[3 + k]);
				Vec3 vc = W.free_stream - n * aerotelic::Dot(W.free_stream, n) + g;
				if (vmax > 0.0) {
					const double v2 = aerotelic::LengthSq(vc);
					if (v2 > vmax * vmax) vc = vc * (vmax / std::sqrt(v2));
				}
				r.velocity = vc;
				r.grad_mu = g;
				r.cp = 1.0 - aerotelic::LengthSq(vc) / (vinf * vinf);
				const std::array<double, 6> Nc = P2Basis({1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0});
				r.mu = 0.0;
				for (int k = 0; k < 6; ++k) r.mu += Nc[k] * mu_n[k];
			}
			V3<double> f, m;
			ElementCapInfo cap;
			ElementLoads<double>(v, mu_n, W.free_stream, vinf, ref, W.mirrored, W.y0, nullptr, vmax, &cap, f, m);
			W.caps[bi][t] = cap;
			const bool any_capped = cap.capped[0] || cap.capped[1] || cap.capped[2] || aerotelic::LengthSq(r.velocity) >= 0.999 * vmax * vmax * (vmax > 0.0 ? 1.0 : 0.0);
			if (any_capped && vmax > 0.0) { if (br.capped_panels == 0) br.first_capped_at = r.centre; ++br.capped_panels; capped_area += T.area[t]; }
			body_area += T.area[t];
			F += ToVec3(f);
			M += ToVec3(m);
		}
		if (br.capped_panels > 0) {
			const Vec3& c = br.first_capped_at;
			char pct[32];
			std::snprintf(pct, sizeof pct, "%.3f%%", 100.0 * capped_area / std::max(body_area, 1e-300));
			br.notes.push_back(br.name + ": " + std::to_string(br.capped_panels) + " panel(s), " + pct + " of the area, had a surface speed beyond " + std::to_string(W.options.base.max_speed_ratio)
				+ " times the free stream, capped there (a quadratic's gradient across a needle triangle, first at (" + std::to_string(c.x) + ", " + std::to_string(c.y) + ", " + std::to_string(c.z) + ")): the pressures on them are not to be trusted");
		}
		br.force_coefficient = F * inv_s;
		br.moment_coefficient = M * inv_s;
		sol.force_coefficient += br.force_coefficient;
		sol.moment_coefficient += br.moment_coefficient;
		for (const std::string& nn : br.notes) sol.notes.push_back(nn);
		sol.bodies.push_back(std::move(br));
	}
	// The wake: each strip's circulation (Simpson over the quadratic).
	sol.wakes = W.plan.strips;
	double lift = 0.0;
	bool any = false;
	for (size_t k = 0; k < sol.wakes.size(); ++k) {
		tripanel::WakeStrip& w = sol.wakes[k];
		const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[w.body];
		const BodyDofs& D = res.dofs[w.body];
		const int tu = w.upper - pb.first_panel, tl = w.lower - pb.first_panel;
		const int va = W.plan.strip_vertices[k][0], vb = W.plan.strip_vertices[k][1];
		auto nodes = [&](int t, int* out) {
			const auto& tr = pb.mesh.triangles[t];
			int ca = -1, cb = -1;
			for (int c = 0; c < 3; ++c) { if (tr[c] == va) ca = c; if (tr[c] == vb) cb = c; }
			if (ca < 0 || cb < 0) return false;
			out[0] = D.doublet[t][ca]; out[1] = D.doublet[t][cb];
			out[2] = D.doublet[t][3 + ((cb == (ca + 1) % 3) ? ca : cb)];
			return true;
		};
		int up[3], lo[3];
		if (!nodes(tu, up) || !nodes(tl, lo)) { w.mu = 0.0; continue; }
		const double ga = W.mu[up[0]] - W.mu[lo[0]], gb = W.mu[up[1]] - W.mu[lo[1]], gm = W.mu[up[2]] - W.mu[lo[2]];
		w.mu = (ga + 4.0 * gm + gb) / 6.0;
		any = true;
		const Vec3 dl = w.corners[0] - w.corners[1];
		lift += w.mu * aerotelic::Dot(aerotelic::Cross(W.d, dl), W.lhat);
		if (W.mirrored) {
			const Vec3 dli{-dl.x, dl.y, -dl.z};
			lift += w.mu * aerotelic::Dot(aerotelic::Cross(W.d, dli), W.lhat);
		}
	}
	if (any) sol.lift_from_wake = 2.0 / (vinf * std::max(W.options.base.reference_area, 1e-300)) * lift;
	res.has_trefftz_drag = false;
	if (any && W.options.trefftz_drag) {
		std::vector<TStrip<double>> strips;
		std::vector<int> idx;
		std::vector<char> img;
		TrefftzStrips(W, W.mu, res, strips, idx, img);
		if (!strips.empty()) {
			res.induced_drag_trefftz = TrefftzDragT(strips, vinf, W.options.base.reference_area);
			res.has_trefftz_drag = true;
		}
	}
	sol.seconds_influence = res.seconds_influence;
	sol.seconds_solve = res.seconds_solve;
}

Result SolveInto(Workspace& W, const std::vector<tripanel::Body>& bodies, const Vec3& free_stream, const Options& options, bool keep_for_adjoint) {
	using Clock = std::chrono::steady_clock;
	const auto t0 = Clock::now();
	Result res;
	res.solution.free_stream = free_stream;
	Prepare(W, bodies, free_stream, options, res);
	res.seconds_prepare = std::chrono::duration<double>(Clock::now() - t0).count();
	const auto t1 = Clock::now();
	Assemble(W, res);
	res.seconds_influence = std::chrono::duration<double>(Clock::now() - t1).count();
	if (options.keep_matrix) { res.matrix = W.A; res.rhs = W.rhs; }
	const auto t2 = Clock::now();
	SolveSystem(W, res, keep_for_adjoint);
	res.seconds_solve = std::chrono::duration<double>(Clock::now() - t2).count();
	const auto t3 = Clock::now();
	Post(W, res);
	res.seconds_post = std::chrono::duration<double>(Clock::now() - t3).count();
	return res;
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
	V3<double> cv[4];
	for (int i = 0; i < n; ++i) cv[i] = V3<double>(c[i]);
	const PanelT<double> p = MakePanelT(cv, n);
	FlatPanel out;
	out.n = n;
	out.degenerate = p.degenerate;
	for (int i = 0; i < n; ++i) out.corner[i] = c[i];
	out.o = ToVec3(p.o); out.ex = ToVec3(p.ex); out.ey = ToVec3(p.ey); out.ez = ToVec3(p.ez);
	out.area = p.area; out.extent = p.extent;
	for (int i = 0; i < 4; ++i) { out.xi[i] = p.xi[i]; out.eta[i] = p.eta[i]; out.nu_xi[i] = p.nu_xi[i]; out.nu_eta[i] = p.nu_eta[i]; out.len[i] = p.len[i]; }
	for (int i = 0; i < 4; ++i) { const int k = std::min(i, n - 1); out.local.xi[i] = p.xi[k]; out.local.eta[i] = p.eta[k]; }
	out.local.a = out.local.b = 0.0;
	if (!p.degenerate) out.local.ComputeMoments();
	return out;
}

namespace {
PanelT<double> ToPanelT(const FlatPanel& p) {
	V3<double> cv[4];
	for (int i = 0; i < p.n; ++i) cv[i] = V3<double>(p.corner[i]);
	return MakePanelT(cv, p.n);
}
}

Potentials NearPotentials(const FlatPanel& p, double x, double y, double h, double on_plane_h) {
	const PotT<double> r = NearPotentialsT(ToPanelT(p), x, y, h, on_plane_h);
	Potentials out;
	for (int c = 0; c < 3; ++c) out.source[c] = r.source[c];
	for (int c = 0; c < 6; ++c) out.doublet[c] = r.doublet[c];
	return out;
}

Potentials FarPotentials(const FlatPanel& p, const Vec3& P) {
	const PanelT<double> pt = ToPanelT(p);
	const PotT<double> r = FarPotentialsT(pt, pt.ToLocal(V3<double>(P)));
	Potentials out;
	for (int c = 0; c < 3; ++c) out.source[c] = r.source[c];
	for (int c = 0; c < 6; ++c) out.doublet[c] = r.doublet[c];
	return out;
}

double TrefftzInducedDrag(const std::vector<TrefftzStrip>& strips, const Vec3& free_stream, double reference_area) {
	const double vinf = aerotelic::Length(free_stream);
	if (!(vinf > 0.0) || strips.empty()) return 0.0;
	Vec3 e1, e2;
	TrefftzBasis(free_stream * (1.0 / vinf), e1, e2);
	std::vector<TStrip<double>> S(strips.size());
	for (size_t k = 0; k < strips.size(); ++k) {
		for (int i = 0; i < 3; ++i) S[k].gamma[i] = strips[k].gamma[i];
		S[k].sign = strips[k].sign;
		TrefftzTrace(V3<double>(strips[k].a), V3<double>(strips[k].b), e1, e2, S[k]);
	}
	return TrefftzDragT(S, vinf, reference_area);
}

Potentials PanelPotentials(const FlatPanel& p, const Vec3& P, double far_ratio) {
	const PotT<double> r = PotentialsAtT(ToPanelT(p), V3<double>(P), far_ratio, 0.0);
	Potentials out;
	for (int c = 0; c < 3; ++c) out.source[c] = r.source[c];
	for (int c = 0; c < 6; ++c) out.doublet[c] = r.doublet[c];
	return out;
}

KernelJacobian PanelNodalJacobian(const Vec3* corners, const Vec3& P, double far_ratio) {
	using D = Dual<12>;
	V3<D> v[3];
	for (int k = 0; k < 3; ++k) v[k] = V3<D>{D::Var(corners[k].x, 3 * k), D::Var(corners[k].y, 3 * k + 1), D::Var(corners[k].z, 3 * k + 2)};
	const PanelT<D> p = MakePanelT(v, 3);
	const V3<D> nodes[6] = {v[0], v[1], v[2], (v[0] + v[1]) * 0.5, (v[1] + v[2]) * 0.5, (v[2] + v[0]) * 0.5};
	D C[6][6];
	DoubletMap(p, nodes, C);
	const V3<D> Pd{D::Var(P.x, 9), D::Var(P.y, 10), D::Var(P.z, 11)};
	const PotT<D> r = PotentialsAtT(p, Pd, far_ratio, 0.0);
	KernelJacobian out;
	for (int b = 0; b < 6; ++b) {
		D g(0.0);
		for (int c = 0; c < 6; ++c) g += r.doublet[c] * C[b][c];
		out.value[b] = g.v;
		for (int s = 0; s < 12; ++s) out.d[b][s] = g.d[s];
	}
	for (int k = 0; k < 3; ++k) {
		double s[3] = {0.0, 0.0, 0.0};
		s[k] = 1.0;
		D sig[3], Bk[3][3];
		SourceCoefficients(p, s, sig, Bk);
		D g(0.0);
		for (int c = 0; c < 3; ++c) g += r.source[c] * sig[c];
		out.value[6 + k] = g.v;
		for (int sl = 0; sl < 12; ++sl) out.d[6 + k][sl] = g.d[sl];
	}
	return out;
}

std::array<double, 9> PanelNodalValues(const Vec3* corners, const Vec3& P, double far_ratio) {
	V3<double> v[3];
	for (int k = 0; k < 3; ++k) v[k] = V3<double>(corners[k]);
	const PanelT<double> p = MakePanelT(v, 3);
	const V3<double> nodes[6] = {v[0], v[1], v[2], (v[0] + v[1]) * 0.5, (v[1] + v[2]) * 0.5, (v[2] + v[0]) * 0.5};
	double C[6][6];
	DoubletMap(p, nodes, C);
	const PotT<double> r = PotentialsAtT(p, V3<double>(P), far_ratio, 0.0);
	std::array<double, 9> out{};
	for (int b = 0; b < 6; ++b) { double g = 0.0; for (int c = 0; c < 6; ++c) g += r.doublet[c] * C[b][c]; out[b] = g; }
	for (int k = 0; k < 3; ++k) {
		double s[3] = {0.0, 0.0, 0.0};
		s[k] = 1.0;
		double sig[3], Bk[3][3];
		SourceCoefficients(p, s, sig, Bk);
		double g = 0.0;
		for (int c = 0; c < 3; ++c) g += r.source[c] * sig[c];
		out[6 + k] = g;
	}
	return out;
}

KernelJacobian PanelPotentialsJacobian(const Vec3* corners, const Vec3& P, double far_ratio) {
	using D = Dual<12>;
	V3<D> v[3];
	for (int k = 0; k < 3; ++k) v[k] = V3<D>{D::Var(corners[k].x, 3 * k), D::Var(corners[k].y, 3 * k + 1), D::Var(corners[k].z, 3 * k + 2)};
	const PanelT<D> p = MakePanelT(v, 3);
	const V3<D> Pd{D::Var(P.x, 9), D::Var(P.y, 10), D::Var(P.z, 11)};
	const PotT<D> r = PotentialsAtT(p, Pd, far_ratio, 0.0);
	KernelJacobian out;
	for (int c = 0; c < 3; ++c) { out.value[c] = r.source[c].v; for (int s = 0; s < 12; ++s) out.d[c][s] = r.source[c].d[s]; }
	for (int c = 0; c < 6; ++c) { out.value[3 + c] = r.doublet[c].v; for (int s = 0; s < 12; ++s) out.d[3 + c][s] = r.doublet[c].d[s]; }
	return out;
}

// ---------------------------------------------------------------------------
// Solve
// ---------------------------------------------------------------------------

Result Solve(const std::vector<tripanel::Body>& bodies, const Vec3& free_stream, const Options& options) {
	Workspace W;
	return SolveInto(W, bodies, free_stream, options, false);
}

// ---------------------------------------------------------------------------
// The discrete adjoint
// ---------------------------------------------------------------------------

namespace {

constexpr int kSlotsTri = 12;    // 9 source corner coordinates + 3 of the field point
constexpr int kSlotsWake = 9;    // 6 (the shed edge's two vertices) + 3

using D12 = Dual<kSlotsTri>;
using D9 = Dual<kSlotsWake>;

// The source panel with its corners seeded (slots 0-8 in corner order of
// the panel: for an image, the mirrored corner order 0, 2, 1 maps back to
// the original vertices 0, 2, 1), the doublet map and the source rows in D12.
struct SourcePanelAD {
	PanelT<D12> fp;
	D12 C[6][6];
	D12 sig[3];
	D12 Bk[3][3];     // coef_c = sum_k Bk[k][c] s_k
	int vert[3] = {-1, -1, -1};   // prepared-mesh vertex index of the slot triple k (3k..3k+2)
};

struct WakePanelAD {
	PanelT<D9> fp;
	D9 c[3][6];
};

} // namespace

Sensitivity Adjoint(const std::vector<tripanel::Body>& bodies, const Vec3& free_stream, const Options& options, Result* forward, AdjointDebug* debug) {
	using Clock = std::chrono::steady_clock;
	Workspace W;
	Result res = SolveInto(W, bodies, free_stream, options, true);
	const int threads = options.base.threads;
	const int N = W.N;
	const size_t NN = static_cast<size_t>(N);
	Sensitivity S;
	const bool have_wake = res.solution.lift_from_wake.has_value();
	const bool have_drag = have_wake && res.has_trefftz_drag;
	const int NF = 6 + (have_wake ? 1 : 0) + (have_drag ? 1 : 0);
	S.names = {"CFx", "CFy", "CFz", "CMx", "CMy", "CMz"};
	if (have_wake) S.names.push_back("CL_wake");
	if (have_drag) S.names.push_back("CDi_trefftz");
	S.values = {res.solution.force_coefficient.x, res.solution.force_coefficient.y, res.solution.force_coefficient.z,
		res.solution.moment_coefficient.x, res.solution.moment_coefficient.y, res.solution.moment_coefficient.z};
	if (have_wake) S.values.push_back(*res.solution.lift_from_wake);
	if (have_drag) S.values.push_back(res.induced_drag_trefftz);
	const size_t NB = W.plan.bodies.size();
	S.d_vertex.assign(NF, std::vector<std::vector<Vec3>>(NB));
	for (int f = 0; f < NF; ++f) for (size_t bi = 0; bi < NB; ++bi) S.d_vertex[f][bi].assign(W.plan.bodies[bi].mesh.vertices.size(), Vec3{0.0, 0.0, 0.0});
	const double inv_s = 1.0 / std::max(options.base.reference_area, 1e-300);
	const Vec3 ref = options.base.moment_reference;
	const double vinf = W.vinf;

	// ---- 1. the functionals' explicit derivatives: dJ/dX and dJ/dmu ----
	const auto t_post0 = Clock::now();
	std::vector<std::vector<double>> dJ_dmu(NF, std::vector<double>(NN, 0.0));
	for (size_t bi = 0; bi < NB; ++bi) {
		const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[bi];
		const BodyDofs& D = res.dofs[bi];
		const BodyTopology& T = W.topo[bi];
		for (size_t t = 0; t < pb.mesh.triangles.size(); ++t) {
			if (!(T.area[t] > W.tiny_area)) continue;
			const auto& tr = pb.mesh.triangles[t];
			using D15 = Dual<15>;
			V3<D15> v[3];
			for (int k = 0; k < 3; ++k) {
				const Vec3& p = pb.mesh.vertices[tr[k]];
				v[k] = V3<D15>{D15::Var(p.x, 3 * k), D15::Var(p.y, 3 * k + 1), D15::Var(p.z, 3 * k + 2)};
			}
			D15 mu_n[6];
			for (int a = 0; a < 6; ++a) mu_n[a] = D15::Var(W.mu[D.doublet[t][a]], 9 + a);
			V3<D15> F, M;
			ElementLoads<D15>(v, mu_n, free_stream, vinf, ref, W.mirrored, W.y0, &W.caps[bi][t], 0.0, nullptr, F, M);
			const D15* comps[6] = {&F.x, &F.y, &F.z, &M.x, &M.y, &M.z};
			for (int f = 0; f < 6; ++f) {
				const D15& c = *comps[f];
				for (int k = 0; k < 3; ++k) S.d_vertex[f][bi][tr[k]] += Vec3{c.d[3 * k], c.d[3 * k + 1], c.d[3 * k + 2]} * inv_s;
				for (int a = 0; a < 6; ++a) dJ_dmu[f][D.doublet[t][a]] += c.d[9 + a] * inv_s;
			}
		}
	}
	if (have_wake) {
		const int f = 6;
		const double scale = 2.0 / (vinf * std::max(options.base.reference_area, 1e-300));
		const Vec3 ld = aerotelic::Cross(W.lhat, W.d);   // d(Cross(d, dl) . lhat) / d(dl)
		for (size_t k = 0; k < W.plan.strips.size(); ++k) {
			const tripanel::WakeStrip& w = res.solution.wakes[k];
			const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[w.body];
			const BodyDofs& D = res.dofs[w.body];
			const int tu = w.upper - pb.first_panel, tl = w.lower - pb.first_panel;
			const int va = W.plan.strip_vertices[k][0], vb = W.plan.strip_vertices[k][1];
			auto nodes = [&](int t, int* out) {
				const auto& trr = pb.mesh.triangles[t];
				int ca = -1, cb = -1;
				for (int c = 0; c < 3; ++c) { if (trr[c] == va) ca = c; if (trr[c] == vb) cb = c; }
				if (ca < 0 || cb < 0) return false;
				out[0] = D.doublet[t][ca]; out[1] = D.doublet[t][cb];
				out[2] = D.doublet[t][3 + ((cb == (ca + 1) % 3) ? ca : cb)];
				return true;
			};
			int up[3], lo[3];
			if (!nodes(tu, up) || !nodes(tl, lo)) continue;
			const Vec3 dl = w.corners[0] - w.corners[1];
			double geom = aerotelic::Dot(aerotelic::Cross(W.d, dl), W.lhat);
			Vec3 dgeom_ddl = ld;
			if (W.mirrored) {
				const Vec3 dli{-dl.x, dl.y, -dl.z};
				geom += aerotelic::Dot(aerotelic::Cross(W.d, dli), W.lhat);
				dgeom_ddl += Vec3{-ld.x, ld.y, -ld.z};
			}
			// lift += Gamma_mean * geom, Gamma_mean = (ga + 4 gm + gb) / 6.
			const double wts[3] = {1.0 / 6.0, 1.0 / 6.0, 4.0 / 6.0};
			for (int i = 0; i < 3; ++i) { dJ_dmu[f][up[i]] += scale * geom * wts[i]; dJ_dmu[f][lo[i]] -= scale * geom * wts[i]; }
			// dl = b - a.
			S.d_vertex[f][w.body][vb] += dgeom_ddl * (scale * w.mu);
			S.d_vertex[f][w.body][va] -= dgeom_ddl * (scale * w.mu);
		}
	}
	if (have_drag) {
		// The Trefftz drag: every ordered pair of traces over Dual<18> (the
		// first strip's three circulations in slots 0-2 and its edge's two
		// vertices in 6-11; the second's in 3-5 and 12-17; the same strip in
		// both roles for the self pair), the frozen far-wake offsets added
		// after seeding, the image's points mirrored from the seeded vertices.
		const int f = 6 + (have_wake ? 1 : 0);
		using D18 = Dual<18>;
		std::vector<TStrip<double>> strips;
		std::vector<int> idx;
		std::vector<char> img;
		TrefftzStrips(W, W.mu, res, strips, idx, img);
		Vec3 e1, e2;
		TrefftzBasis(W.d, e1, e2);
		struct Ends { Vec3 a, b, off_a, off_b; int va, vb, body; int up[3], lo[3]; };
		std::vector<Ends> ends(strips.size());
		for (size_t s = 0; s < strips.size(); ++s) {
			const tripanel::WakeStrip& w = W.plan.strips[idx[s]];
			const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[w.body];
			const BodyDofs& D = res.dofs[w.body];
			Ends& e = ends[s];
			e.body = w.body;
			e.va = W.plan.strip_vertices[idx[s]][0]; e.vb = W.plan.strip_vertices[idx[s]][1];
			e.a = pb.mesh.vertices[e.va]; e.b = pb.mesh.vertices[e.vb];
			e.off_a = w.a_path.back() - w.a_path[0]; e.off_b = w.b_path.back() - w.b_path[0];
			const int tu = w.upper - pb.first_panel, tl = w.lower - pb.first_panel;
			auto nodes = [&](int t, int* o) {
				const auto& tr = pb.mesh.triangles[t];
				int ca = -1, cb = -1;
				for (int c = 0; c < 3; ++c) { if (tr[c] == e.va) ca = c; if (tr[c] == e.vb) cb = c; }
				o[0] = D.doublet[t][ca]; o[1] = D.doublet[t][cb]; o[2] = D.doublet[t][3 + ((cb == (ca + 1) % 3) ? ca : cb)];
			};
			nodes(tu, e.up); nodes(tl, e.lo);
		}
		auto seeded = [&](size_t s, int gslot, int vslot) {
			TStrip<D18> t;
			for (int i = 0; i < 3; ++i) t.gamma[i] = D18::Var(strips[s].gamma[i], gslot + i);
			const Ends& e = ends[s];
			V3<D18> a{D18::Var(e.a.x, vslot), D18::Var(e.a.y, vslot + 1), D18::Var(e.a.z, vslot + 2)};
			V3<D18> b{D18::Var(e.b.x, vslot + 3), D18::Var(e.b.y, vslot + 4), D18::Var(e.b.z, vslot + 5)};
			Vec3 oa = e.off_a, ob = e.off_b;
			if (img[s]) { a.y = D18(2.0 * W.y0) - a.y; b.y = D18(2.0 * W.y0) - b.y; oa.y = -oa.y; ob.y = -ob.y; }
			t.sign = strips[s].sign;
			TrefftzTrace(a + V3<D18>(oa), b + V3<D18>(ob), e1, e2, t);
			return t;
		};
		const double scale_drag = -1.0 / (2.0 * kPi * vinf * vinf * std::max(options.base.reference_area, 1e-300));
		std::vector<double> dG(3 * strips.size(), 0.0), dV(6 * strips.size(), 0.0);
		std::mutex drag_lock;
		ParallelFor(strips.size(), [&](size_t i) {
			std::vector<double> dGl(3 * strips.size(), 0.0), dVl(6 * strips.size(), 0.0);
			for (size_t j = 0; j < strips.size(); ++j) {
				std::vector<TStrip<D18>> pair;
				pair.push_back(seeded(i, 0, 6));
				if (j != i) pair.push_back(seeded(j, 3, 12));
				// The energy of i's trace against j's (and, for the self pair, against itself):
				// E_ij = INT_i kappa_i phi_j, taken from TrefftzDragT on the two-strip set minus the two self terms? No:
				// evaluate directly: kappa_i against the inner of j only.
				const TStrip<D18>& si = pair[0];
				const TStrip<D18>& sj = pair[j != i ? 1 : 0];
				static const double gx[6] = {-0.9324695142031521, -0.6612093864662645, -0.2386191860831969, 0.2386191860831969, 0.6612093864662645, 0.9324695142031521};
				static const double gw[6] = {0.1713244923791704, 0.3607615730481386, 0.4679139345726910, 0.4679139345726910, 0.3607615730481386, 0.1713244923791704};
				const D18 dx = si.p1x - si.p0x, dy = si.p1y - si.p0y;
				const D18 Li = sqrt(dx * dx + dy * dy);
				const D18 c0 = si.gamma[0] * (-3.0) - si.gamma[1] + si.gamma[2] * 4.0;
				const D18 c1 = si.gamma[0] * 4.0 + si.gamma[1] * 4.0 - si.gamma[2] * 8.0;
				const D18 djx = sj.p1x - sj.p0x, djy = sj.p1y - sj.p0y;
				const D18 Lj = sqrt(djx * djx + djy * djy);
				const D18 cj0 = sj.gamma[0] * (-3.0) - sj.gamma[1] + sj.gamma[2] * 4.0;
				const D18 cj1 = sj.gamma[0] * 4.0 + sj.gamma[1] * 4.0 - sj.gamma[2] * 8.0;
				const D18 k0 = cj0 * sj.sign / Lj, k1 = cj1 * sj.sign / (Lj * Lj);
				D18 E(0.0);
				for (int sub = 0; sub < 4; ++sub) for (int q = 0; q < 6; ++q) {
					const double sh = (sub + 0.5 * (gx[q] + 1.0)) / 4.0, w = 0.5 * gw[q] / 4.0;
					const D18 kappa = (c0 + c1 * sh) * si.sign / Li;
					const D18 rx = si.p0x + dx * sh, ry = si.p0y + dy * sh;
					E += kappa * TrefftzInnerT(sj, k0, k1, rx, ry) * (w * Li);
				}
				for (int k = 0; k < 3; ++k) dGl[3 * i + k] += E.d[k] * scale_drag;
				for (int k = 0; k < 6; ++k) dVl[6 * i + k] += E.d[6 + k] * scale_drag;
				if (j != i) {
					for (int k = 0; k < 3; ++k) dGl[3 * j + k] += E.d[3 + k] * scale_drag;
					for (int k = 0; k < 6; ++k) dVl[6 * j + k] += E.d[12 + k] * scale_drag;
				}
			}
			std::lock_guard<std::mutex> guard(drag_lock);
			for (size_t k = 0; k < dG.size(); ++k) dG[k] += dGl[k];
			for (size_t k = 0; k < dV.size(); ++k) dV[k] += dVl[k];
		}, threads, 1);
		for (size_t s = 0; s < strips.size(); ++s) {
			const Ends& e = ends[s];
			for (int k = 0; k < 3; ++k) { dJ_dmu[f][e.up[k]] += dG[3 * s + k]; dJ_dmu[f][e.lo[k]] -= dG[3 * s + k]; }
			S.d_vertex[f][e.body][e.va] += Vec3{dV[6 * s], dV[6 * s + 1], dV[6 * s + 2]};
			S.d_vertex[f][e.body][e.vb] += Vec3{dV[6 * s + 3], dV[6 * s + 4], dV[6 * s + 5]};
		}
	}
	S.seconds_post = std::chrono::duration<double>(Clock::now() - t_post0).count();

	// ---- 2. the adjoint solves: A^T lambda_f = dJ_f/dmu ----
	const auto t_solve0 = Clock::now();
	std::vector<std::vector<double>> lambda(NF, std::vector<double>(NN, 0.0));
	if (W.direct) {
		for (int f = 0; f < NF; ++f) { lambda[f] = dJ_dmu[f]; LuSolveTransposed(W.lu, lambda[f]); }
		W.lu.lu.clear(); W.lu.lu.shrink_to_fit();
	} else {
		TransposeInPlace(W.A, N, threads);
		const Precond P = options.preconditioner == Options::Preconditioner::Mass ? MassPreconditioner(&W.mass_csr, options) : JacobiPreconditioner(W.A, N);
		for (int f = 0; f < NF; ++f) {
			int iters = 0;
			const double resid = SolveGmres(W.A, dJ_dmu[f], lambda[f], N, threads, options.base.gmres_tolerance, options.base.gmres_restart, options.base.gmres_max_iterations, iters, P);
			S.adjoint_iterations = std::max(S.adjoint_iterations, iters);
			S.adjoint_residual = std::max(S.adjoint_residual, resid);
			if (!(resid < 1e-4)) throw std::runtime_error("galerkin adjoint: GMRES on the transposed system did not converge for " + S.names[f]);
		}
		W.A.clear(); W.A.shrink_to_fit();
	}
	S.seconds_adjoint_solve = std::chrono::duration<double>(Clock::now() - t_solve0).count();

	// ---- 3. the pair loop: - lambda^T dR/dX ----
	const auto t_pair0 = Clock::now();
	// The seeded source panels.
	std::vector<SourcePanelAD> pad(W.panels.size());
	ParallelFor(W.panels.size(), [&](size_t j) {
		const SourcePanel& sp = W.panels[j];
		SourcePanelAD& a = pad[j];
		if (sp.fp.degenerate) { a.fp.degenerate = true; return; }
		const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[sp.body];
		const auto& tr = pb.mesh.triangles[sp.tri];
		const int order[3] = {0, 2, 1};
		V3<D12> v[3];
		for (int k = 0; k < 3; ++k) {
			const int vi = tr[sp.image ? order[k] : k];
			a.vert[k] = vi;
			const Vec3& p = pb.mesh.vertices[vi];
			D12 x = D12::Var(p.x, 3 * k), y = D12::Var(p.y, 3 * k + 1), z = D12::Var(p.z, 3 * k + 2);
			if (sp.image) y = D12(2.0 * W.y0) - y;
			v[k] = V3<D12>{x, y, z};
		}
		a.fp = MakePanelT(v, 3);
		const V3<D12> nodes[6] = {v[0], v[1], v[2], (v[0] + v[1]) * 0.5, (v[1] + v[2]) * 0.5, (v[2] + v[0]) * 0.5};
		if (!DoubletMap(a.fp, nodes, a.C)) { a.fp.degenerate = true; return; }
		SourceCoefficients(a.fp, sp.s, a.sig, a.Bk);
	}, threads, 16);
	std::vector<WakePanelAD> wad(W.wakes.size());
	for (size_t j = 0; j < W.wakes.size(); ++j) {
		const WakePanel& wk = W.wakes[j];
		const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[wk.body];
		const Vec3& a0 = pb.mesh.vertices[wk.va];
		const Vec3& b0 = pb.mesh.vertices[wk.vb];
		V3<D9> a{D9::Var(a0.x, 0), D9::Var(a0.y, 1), D9::Var(a0.z, 2)}, b{D9::Var(b0.x, 3), D9::Var(b0.y, 4), D9::Var(b0.z, 5)};
		if (wk.image) { a.y = D9(2.0 * W.y0) - a.y; b.y = D9(2.0 * W.y0) - b.y; }
		const V3<D9> o0(wk.off0), o1(wk.off1);
		V3<D9> c[4];
		double sv[4];
		if (!wk.image) { c[0] = b + o0; c[1] = a + o0; c[2] = a + o1; c[3] = b + o1; sv[0] = 1.0; sv[1] = 0.0; sv[2] = 0.0; sv[3] = 1.0; }
		else {
			// mirrored offsets: the image rails are the mirrored a + off; a, b already mirrored here, the offsets mirror in y
			const V3<D9> m0{D9(wk.off0.x), D9(-wk.off0.y), D9(wk.off0.z)}, m1{D9(wk.off1.x), D9(-wk.off1.y), D9(wk.off1.z)};
			c[0] = b + m0; c[1] = b + m1; c[2] = a + m1; c[3] = a + m0; sv[0] = 1.0; sv[1] = 1.0; sv[2] = 0.0; sv[3] = 0.0;
		}
		wad[j].fp = MakePanelT(c, 4);
		if (wad[j].fp.degenerate || !WakeMap(wad[j].fp, c, sv, wad[j].c)) wad[j].fp.degenerate = true;
	}

	// Per-thread accumulators: dJ_f/dX over all prepared vertices (flat), and
	// the sensitivity to each panel's three source values.
	std::vector<size_t> vert_base(NB + 1, 0);
	for (size_t bi = 0; bi < NB; ++bi) vert_base[bi + 1] = vert_base[bi] + W.plan.bodies[bi].mesh.vertices.size();
	const size_t NV = vert_base[NB];
	const int n_threads = threads > 0 ? threads : DefaultThreadCount();
	std::vector<std::vector<double>> acc_x(n_threads, std::vector<double>(static_cast<size_t>(NF) * 3 * NV, 0.0));
	std::vector<std::vector<double>> acc_s(n_threads, std::vector<double>(static_cast<size_t>(NF) * 3 * W.panels.size(), 0.0));
	std::vector<std::vector<double>> acc_xm(debug ? n_threads : 0, std::vector<double>(static_cast<size_t>(NF) * 3 * NV, 0.0));   // the doublet-matrix part alone
	std::vector<std::vector<double>> acc_xmass(debug ? n_threads : 0, std::vector<double>(static_cast<size_t>(NF) * 3 * NV, 0.0));   // the mass term alone
	// A per-thread accumulator slot, keyed to THIS call (a thread of an
	// earlier call, the main thread included, must not keep its old slot).
	static std::atomic<long> call_counter{0};
	const long call_id = ++call_counter;
	std::atomic<int> next_thread{0};
	const double far_ratio = options.far_ratio;
	const double blend = std::max(options.blend_width, 0.0);
	const TriangleRule& rule_mass = TriangleQuadrature(5);
	const int n_tests = static_cast<int>(W.panel_of_tri.size());
	// The tangent assembly along a direction (diagnostics).
	const bool tangent = debug && !debug->direction.empty();
	std::mutex tangent_lock;
	if (tangent) { debug->dA_dir.assign(NN * NN, 0.0); debug->drhs_dir.assign(NN, 0.0); }
	auto dir_of = [&](int body, int vertex) -> Vec3 { return debug->direction[body][vertex]; };

	ParallelFor(static_cast<size_t>(n_tests), [&](size_t ti) {
		thread_local long slot_call = -1;
		thread_local int slot = -1;
		if (slot_call != call_id) { slot_call = call_id; slot = next_thread.fetch_add(1) % n_threads; }
		std::vector<double>& ax = acc_x[slot];
		std::vector<double>& as = acc_s[slot];
		std::vector<double>* axm = debug ? &acc_xm[slot] : nullptr;
		std::vector<double>* axmass = debug ? &acc_xmass[slot] : nullptr;
		const SourcePanel& test = W.panels[W.panel_of_tri[ti]];
		if (test.fp.degenerate) return;
		const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[test.body];
		const auto& tr = pb.mesh.triangles[test.tri];
		const size_t vbase = vert_base[test.body];
		const double area_i = test.fp.area;
		// The test element's area derivative (its 9 coordinates).
		double dA[9];
		{
			using D9b = Dual<9>;
			V3<D9b> v[3];
			for (int k = 0; k < 3; ++k) { const Vec3& p = pb.mesh.vertices[tr[k]]; v[k] = V3<D9b>{D9b::Var(p.x, 3 * k), D9b::Var(p.y, 3 * k + 1), D9b::Var(p.z, 3 * k + 2)}; }
			const D9b A = Length(Cross(v[1] - v[0], v[2] - v[0])) * 0.5;
			for (int i = 0; i < 9; ++i) dA[i] = A.d[i];
		}
		// Lambda at the test element's nodes, per functional.
		double lam_n[8][6];
		for (int f = 0; f < NF; ++f) for (int a = 0; a < 6; ++a) lam_n[f][a] = lambda[f][test.dof[a]];
		auto add_x = [&](int f, int vertex_global, int comp, double value) { ax[(static_cast<size_t>(f) * NV + vertex_global) * 3 + comp] += value; };
		auto add_xm = [&](int f, int vertex_global, int comp, double value) { if (axm) (*axm)[(static_cast<size_t>(f) * NV + vertex_global) * 3 + comp] += value; };
		// Tangent assembly: this element's rows of dA.v and drhs.v.
		thread_local std::vector<double> trows;
		double trhs[6] = {0, 0, 0, 0, 0, 0};
		double dA_dir_i = 0.0;   // dA_i . v
		if (tangent) {
			trows.assign(6 * NN, 0.0);
			for (int k = 0; k < 3; ++k) { const Vec3 dv = dir_of(test.body, tr[k]); dA_dir_i += dA[3 * k] * dv.x + dA[3 * k + 1] * dv.y + dA[3 * k + 2] * dv.z; }
		}
		// The mass term: -1/2 A_i INT N_a N_b mu_b -> derivative via A_i.
		{
			if (tangent) {
				for (size_t q = 0; q < rule_mass.points.size(); ++q) {
					const std::array<double, 6> Nq = P2Basis(rule_mass.points[q]);
					for (int a = 0; a < 6; ++a) for (int b = 0; b < 6; ++b) trows[static_cast<size_t>(a) * NN + test.dof[b]] += -0.5 * rule_mass.weights[q] * dA_dir_i * Nq[a] * Nq[b];
				}
			}
			double mass_sum[8] = {0, 0, 0, 0, 0, 0, 0, 0};
			for (size_t q = 0; q < rule_mass.points.size(); ++q) {
				const std::array<double, 6> Nq = P2Basis(rule_mass.points[q]);
				double muq = 0.0;
				for (int b = 0; b < 6; ++b) muq += Nq[b] * W.mu[test.dof[b]];
				for (int f = 0; f < NF; ++f) {
					double L = 0.0;
					for (int a = 0; a < 6; ++a) L += Nq[a] * lam_n[f][a];
					mass_sum[f] += rule_mass.weights[q] * L * muq;
				}
			}
			for (int f = 0; f < NF; ++f) for (int k = 0; k < 3; ++k) for (int c = 0; c < 3; ++c) {
				add_x(f, static_cast<int>(vbase + tr[k]), c, -(-0.5 * dA[3 * k + c] * mass_sum[f]));
				add_xm(f, static_cast<int>(vbase + tr[k]), c, -(-0.5 * dA[3 * k + c] * mass_sum[f]));
				if (axmass) (*axmass)[(static_cast<size_t>(f) * NV + vbase + tr[k]) * 3 + c] += -(-0.5 * dA[3 * k + c] * mass_sum[f]);
			}
		}
		struct QPoint { Vec3 P; std::array<double, 3> lam; double w; std::array<double, 6> N; };
		thread_local std::vector<QPoint> qpts;
		auto points_of = [&](const TriangleRule& r, double scale) {
			qpts.resize(r.points.size());
			for (size_t q = 0; q < r.points.size(); ++q) {
				const auto& l = r.points[q];
				qpts[q].P = ToVec3(test.fp.corner[0] * l[0] + test.fp.corner[1] * l[1] + test.fp.corner[2] * l[2]);
				qpts[q].lam = l;
				qpts[q].w = r.weights[q] * scale;
				qpts[q].N = P2Basis(l);
			}
		};
		// The blend weight's own derivative for a pair in a band: the test corners in
		// slots 0-8, the source corners (3 or 4, or the wake quad through its edge's
		// two vertices in slots 9-14 with the frozen offsets) after them.
		auto blend_term = [&](const RuleChoice& rc, const SourcePanel* src, const WakePanel* wk, const double* Sa, const double* Sb) {
			using D21 = Dual<21>;
			V3<D21> tc[3];
			for (int k = 0; k < 3; ++k) { const Vec3& p = pb.mesh.vertices[tr[k]]; tc[k] = V3<D21>{D21::Var(p.x, 3 * k), D21::Var(p.y, 3 * k + 1), D21::Var(p.z, 3 * k + 2)}; }
			V3<D21> sc[4];
			int n = 3, src_vg[4] = {-1, -1, -1, -1};
			if (src) {
				const tripanel::WakePlan::PreparedBody& sb = W.plan.bodies[src->body];
				const auto& str = sb.mesh.triangles[src->tri];
				const int order[3] = {0, 2, 1};
				for (int k = 0; k < 3; ++k) {
					const int vi = str[src->image ? order[k] : k];
					src_vg[k] = static_cast<int>(vert_base[src->body] + vi);
					const Vec3& p = sb.mesh.vertices[vi];
					D21 y = D21::Var(p.y, 9 + 3 * k + 1);
					if (src->image) y = D21(2.0 * W.y0) - y;
					sc[k] = V3<D21>{D21::Var(p.x, 9 + 3 * k), y, D21::Var(p.z, 9 + 3 * k + 2)};
				}
			} else {
				n = 4;
				const tripanel::WakePlan::PreparedBody& sb = W.plan.bodies[wk->body];
				const Vec3& a0 = sb.mesh.vertices[wk->va];
				const Vec3& b0 = sb.mesh.vertices[wk->vb];
				src_vg[0] = static_cast<int>(vert_base[wk->body] + wk->va);
				src_vg[1] = static_cast<int>(vert_base[wk->body] + wk->vb);
				V3<D21> a{D21::Var(a0.x, 9), D21::Var(a0.y, 10), D21::Var(a0.z, 11)}, b{D21::Var(b0.x, 12), D21::Var(b0.y, 13), D21::Var(b0.z, 14)};
				Vec3 o0 = wk->off0, o1 = wk->off1;
				if (wk->image) { a.y = D21(2.0 * W.y0) - a.y; b.y = D21(2.0 * W.y0) - b.y; o0.y = -o0.y; o1.y = -o1.y; }
				if (!wk->image) { sc[0] = b + V3<D21>(o0); sc[1] = a + V3<D21>(o0); sc[2] = a + V3<D21>(o1); sc[3] = b + V3<D21>(o1); }
				else { sc[0] = b + V3<D21>(o0); sc[1] = b + V3<D21>(o1); sc[2] = a + V3<D21>(o1); sc[3] = a + V3<D21>(o0); }
			}
			const D21 w = BlendWeightT(W, tc, sc, n, rc.threshold);
			for (int f = 0; f < NF; ++f) {
				const double coef = -area_i * (Sb[f] - Sa[f]);   // - lambda^T dR/dw
				if (coef == 0.0) continue;
				for (int k = 0; k < 3; ++k) for (int c = 0; c < 3; ++c) add_x(f, static_cast<int>(vbase + tr[k]), c, coef * w.d[3 * k + c]);
				const int nsrc = src ? 3 : 2;
				for (int k = 0; k < nsrc; ++k) for (int c = 0; c < 3; ++c) add_x(f, src_vg[k], c, coef * w.d[9 + 3 * k + c]);
			}
		};
		// lambda^T dR/dX for a point: E = (sum_b g_b mu_b + phi_s) in duals; the
		// term is  Lambda_q [ w A_i dE/dX + E d(w A_i)/dX ].
		auto accumulate = [&](const QPoint& qp, const double* dE, double E, int nslots_src, const int* src_vertex_global, double Lq_f, int f, size_t src_panel, const double* dE_ds, bool matrix_part) {
			const double wA = qp.w * area_i;
			auto add = [&](int vg, int c, double value) { add_x(f, vg, c, value); if (matrix_part) add_xm(f, vg, c, value); };
			// source-side slots
			for (int k = 0; k < nslots_src / 3; ++k) for (int c = 0; c < 3; ++c) add(src_vertex_global[k], c, -(Lq_f * wA * dE[3 * k + c]));
			// field point slots -> the test element's corners by the barycentrics
			for (int k = 0; k < 3; ++k) for (int c = 0; c < 3; ++c) add(static_cast<int>(vbase + tr[k]), c, -(Lq_f * wA * dE[nslots_src + c] * qp.lam[k]));
			// the weight's area
			for (int k = 0; k < 3; ++k) for (int c = 0; c < 3; ++c) add(static_cast<int>(vbase + tr[k]), c, -(Lq_f * qp.w * dA[3 * k + c] * E));
			if (dE_ds) for (int k = 0; k < 3; ++k) as[(static_cast<size_t>(f) * W.panels.size() + src_panel) * 3 + k] += -(Lq_f * wA * dE_ds[k]);
		};
		for (size_t j = 0; j < W.panels.size(); ++j) {
			const SourcePanel& src = W.panels[j];
			const SourcePanelAD& ad = pad[j];
			if (src.fp.degenerate || ad.fp.degenerate) continue;
			const RuleChoice rc = ChooseRule(W, test.fp, src.fp, nullptr);
			const size_t sbase = vert_base[src.body];
			int src_vg[3];
			for (int k = 0; k < 3; ++k) src_vg[k] = static_cast<int>(sbase + ad.vert[k]);
			bool skip_kernel = false;
			if (debug) {
				const bool self = (&src == &test);
				bool touching = self;
				if (!self && src.body == test.body) for (int k = 0; k < 3 && !touching; ++k) for (int l = 0; l < 3; ++l) if (ad.vert[k] == tr[l]) { touching = true; break; }
				skip_kernel = (debug->skip_self_pairs && self) || (debug->skip_touching_pairs && touching);
			}
			double Sa[8] = {0, 0, 0, 0, 0, 0, 0, 0}, Sb[8] = {0, 0, 0, 0, 0, 0, 0, 0};   // the pair's lambda-weighted integrals per rule, for the blend's derivative
			for (int pass = 0; pass < (rc.b ? 2 : 1); ++pass) {
			points_of(pass == 0 ? *rc.a : *rc.b, rc.b ? (pass == 0 ? 1.0 - rc.w : rc.w) : 1.0);
			double* Spass = pass == 0 ? Sa : Sb;
			for (const QPoint& qp : qpts) {
				const V3<D12> P{D12::Var(qp.P.x, 9), D12::Var(qp.P.y, 10), D12::Var(qp.P.z, 11)};
				const PotT<D12> pot = PotentialsAtT(ad.fp, P, far_ratio, blend);
				D12 Ed(0.0), Es(0.0);
				for (int b = 0; b < 6; ++b) {
					D12 g(0.0);
					for (int c = 0; c < 6; ++c) g += pot.doublet[c] * ad.C[b][c];
					Ed += g * W.mu[src.dof[b]];
					if (tangent) {
						// dg_b . v: the source corners' and the field point's parts.
						double dg = 0.0;
						for (int k = 0; k < 3; ++k) { const Vec3 dv = dir_of(src.body, ad.vert[k]); dg += g.d[3 * k] * dv.x + g.d[3 * k + 1] * dv.y + g.d[3 * k + 2] * dv.z; }
						Vec3 dP{0.0, 0.0, 0.0};
						for (int k = 0; k < 3; ++k) dP += dir_of(test.body, tr[k]) * qp.lam[k];
						dg += g.d[9] * dP.x + g.d[10] * dP.y + g.d[11] * dP.z;
						for (int a = 0; a < 6; ++a) trows[static_cast<size_t>(a) * NN + src.dof[b]] += qp.N[a] * (qp.w * area_i * dg + qp.w * dA_dir_i * g.v);
					}
				}
				for (int c = 0; c < 3; ++c) Es += pot.source[c] * ad.sig[c];
				if (tangent) {
					double ds = 0.0;
					for (int k = 0; k < 3; ++k) { const Vec3 dv = dir_of(src.body, ad.vert[k]); ds += Es.d[3 * k] * dv.x + Es.d[3 * k + 1] * dv.y + Es.d[3 * k + 2] * dv.z; }
					Vec3 dP{0.0, 0.0, 0.0};
					for (int k = 0; k < 3; ++k) dP += dir_of(test.body, tr[k]) * qp.lam[k];
					ds += Es.d[9] * dP.x + Es.d[10] * dP.y + Es.d[11] * dP.z;
					for (int a = 0; a < 6; ++a) trhs[a] -= qp.N[a] * (qp.w * area_i * ds + qp.w * dA_dir_i * Es.v);   // the source values themselves held fixed
				}
				// dE/ds_k = sum_c pot.source[c] Bk[k][c] (values)
				double dE_ds[3];
				for (int k = 0; k < 3; ++k) { double s = 0.0; for (int c = 0; c < 3; ++c) s += pot.source[c].v * ad.Bk[k][c].v; dE_ds[k] = s; }
				for (int f = 0; f < NF; ++f) {
					double Lq = 0.0;
					for (int a = 0; a < 6; ++a) Lq += qp.N[a] * lam_n[f][a];
					if (Lq == 0.0) continue;
					if (!skip_kernel) accumulate(qp, Ed.d.data(), Ed.v, 9, src_vg, Lq, f, j, nullptr, true);
					accumulate(qp, Es.d.data(), Es.v, 9, src_vg, Lq, f, j, dE_ds, false);
					// the unscaled rule integral of this pass (qp.w carries the blend weight)
					Spass[f] += (qp.w / (rc.b ? (pass == 0 ? 1.0 - rc.w : rc.w) : 1.0)) * Lq * (Ed.v + Es.v);
				}
			}
			}
			if (rc.b && blend > 0.0) blend_term(rc, &src, nullptr, Sa, Sb);
		}
		for (size_t j = 0; j < W.wakes.size(); ++j) {
			const WakePanel& wk = W.wakes[j];
			const WakePanelAD& ad = wad[j];
			if (ad.fp.degenerate) continue;
			const RuleChoice rc = ChooseRule(W, test.fp, wk.fp, nullptr);
			const size_t sbase = vert_base[wk.body];
			const int src_vg[2] = {static_cast<int>(sbase + wk.va), static_cast<int>(sbase + wk.vb)};
			double Sa[8] = {0, 0, 0, 0, 0, 0, 0, 0}, Sb[8] = {0, 0, 0, 0, 0, 0, 0, 0};
			for (int pass = 0; pass < (rc.b ? 2 : 1); ++pass) {
			points_of(pass == 0 ? *rc.a : *rc.b, rc.b ? (pass == 0 ? 1.0 - rc.w : rc.w) : 1.0);
			double* Spass = pass == 0 ? Sa : Sb;
			for (const QPoint& qp : qpts) {
				const V3<D9> P{D9::Var(qp.P.x, 6), D9::Var(qp.P.y, 7), D9::Var(qp.P.z, 8)};
				const PotT<D9> pot = PotentialsAtT(ad.fp, P, far_ratio, blend);
				D9 E(0.0);
				for (int k = 0; k < 3; ++k) {
					D9 g(0.0);
					for (int c = 0; c < 6; ++c) g += pot.doublet[c] * ad.c[k][c];
					E += g * (W.mu[wk.up[k]] - W.mu[wk.lo[k]]);
				}
				for (int f = 0; f < NF; ++f) {
					double Lq = 0.0;
					for (int a = 0; a < 6; ++a) Lq += qp.N[a] * lam_n[f][a];
					if (Lq == 0.0) continue;
					accumulate(qp, E.d.data(), E.v, 6, src_vg, Lq, f, j, nullptr, true);
					Spass[f] += (qp.w / (rc.b ? (pass == 0 ? 1.0 - rc.w : rc.w) : 1.0)) * Lq * E.v;
				}
			}
			}
			if (rc.b && blend > 0.0) blend_term(rc, nullptr, &wk, Sa, Sb);
		}
		if (tangent) {
			std::lock_guard<std::mutex> guard(tangent_lock);
			for (int a = 0; a < 6; ++a) {
				double* dst = &debug->dA_dir[static_cast<size_t>(test.dof[a]) * NN];
				for (size_t jj = 0; jj < NN; ++jj) dst[jj] += trows[static_cast<size_t>(a) * NN + jj];
				debug->drhs_dir[test.dof[a]] += trhs[a];
			}
		}
	}, threads, 2);

	// Reduce the thread accumulators.
	std::vector<double> gx(static_cast<size_t>(NF) * 3 * NV, 0.0), gs(static_cast<size_t>(NF) * 3 * W.panels.size(), 0.0);
	std::vector<double> gxm(debug ? gx.size() : 0, 0.0), gxmass(debug ? gx.size() : 0, 0.0);
	for (int t = 0; t < n_threads; ++t) {
		for (size_t i = 0; i < gx.size(); ++i) gx[i] += acc_x[t][i];
		for (size_t i = 0; i < gs.size(); ++i) gs[i] += acc_s[t][i];
		if (debug) for (size_t i = 0; i < gx.size(); ++i) { gxm[i] += acc_xm[t][i]; gxmass[i] += acc_xmass[t][i]; }
	}
	acc_x.clear(); acc_s.clear(); acc_xm.clear(); acc_xmass.clear();

	// ---- 4. the source values' own dependence on the geometry ----
	// s_jk = -V . n_patch - shift (VertexLinear) or -V . n_T - shift (P0);
	// the image's s is the same with the mirrored normal. shift = Q / S with
	// Q = sum_T (A_T / 3) sum_k s0_Tk, S = sum_T A_T (s0: before the shift).
	{
		const bool p1 = options.source == SourceMode::VertexLinear;
		// G[f][body][patch or (t,k)]: the summed sensitivity to each patch's value.
		std::vector<double> total_s(NF, 0.0);   // sum over all corner values: the shift's weight
		std::vector<std::vector<std::vector<double>>> Gp(NF);
		for (int f = 0; f < NF; ++f) {
			Gp[f].resize(NB);
			for (size_t bi = 0; bi < NB; ++bi) Gp[f][bi].assign(p1 ? std::max(1, res.dofs[bi].source_patches) : 3 * W.topo[bi].area.size(), 0.0);
		}
		// per panel sensitivities -> per patch (own normal for the body panel, mirrored for the image: the
		// derivative of -V.mirror(n) w.r.t. n is -mirror(V)).
		struct PatchWeight { double own = 0.0, image = 0.0; };
		std::vector<std::vector<std::vector<PatchWeight>>> PW(NF);
		for (int f = 0; f < NF; ++f) { PW[f].resize(NB); for (size_t bi = 0; bi < NB; ++bi) PW[f][bi].assign(p1 ? std::max(1, res.dofs[bi].source_patches) : 3 * W.topo[bi].area.size(), PatchWeight{}); }
		for (size_t j = 0; j < W.panels.size(); ++j) {
			const SourcePanel& sp = W.panels[j];
			if (sp.fp.degenerate) continue;
			const BodyTopology& T = W.topo[sp.body];
			const int order[3] = {0, 2, 1};
			for (int k = 0; k < 3; ++k) {
				const int corner = sp.image ? order[k] : k;
				const int id = p1 ? T.source_patch[sp.tri][corner] : static_cast<int>(3 * sp.tri + corner);
				for (int f = 0; f < NF; ++f) {
					const double g = gs[(static_cast<size_t>(f) * W.panels.size() + j) * 3 + k];
					total_s[f] += g;
					if (sp.image) PW[f][sp.body][id].image += g; else PW[f][sp.body][id].own += g;
				}
			}
		}
		const Vec3 Vm{free_stream.x, -free_stream.y, free_stream.z};
		// The shift: shift = Q / S, Q = sum_T (A_T / 3) sum_k s0_Tk over the
		// body panels (the unshifted values), S = sum_T A_T; every value, the
		// images' included, carries -shift, so dJ/d(shift) = -total_s and
		// d(shift)/dX = (dQ/dX S - Q dS/dX) / S^2. dQ/dX has the areas' part
		// and the values' part; the latter through the patch normals is
		// AW_id x ds0_id/dX with AW_id = sum over the corners carrying the
		// value of A_T / 3.
		const bool shifting = options.zero_net_source && W.S_total > 0.0;
		const double Sx = W.S_total, Qx = W.Q_before;
		std::vector<std::vector<double>> AW(NB);
		for (size_t bi = 0; bi < NB; ++bi) {
			const BodyTopology& T = W.topo[bi];
			AW[bi].assign(PW[0][bi].size(), 0.0);
			for (size_t t = 0; t < T.area.size(); ++t) {
				if (!(T.area[t] > W.tiny_area)) continue;
				for (int k = 0; k < 3; ++k) AW[bi][p1 ? T.source_patch[t][k] : static_cast<int>(3 * t + k)] += T.area[t] / 3.0;
			}
		}
		for (size_t bi = 0; bi < NB; ++bi) {
			const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[bi];
			const BodyTopology& T = W.topo[bi];
			const size_t vb = vert_base[bi];
			for (size_t t = 0; t < pb.mesh.triangles.size(); ++t) {
				if (!(T.area[t] > W.tiny_area)) continue;
				const auto& tr = pb.mesh.triangles[t];
				using D9b = Dual<9>;
				V3<D9b> v[3];
				for (int k = 0; k < 3; ++k) { const Vec3& p = pb.mesh.vertices[tr[k]]; v[k] = V3<D9b>{D9b::Var(p.x, 3 * k), D9b::Var(p.y, 3 * k + 1), D9b::Var(p.z, 3 * k + 2)}; }
				const D9b A = Length(Cross(v[1] - v[0], v[2] - v[0])) * 0.5;
				for (int k = 0; k < 3; ++k) {
					D9b ang; V3<D9b> nrm;
					CornerAngleAndNormal(v, k, ang, nrm);
					// dn: the derivative of the value's normal (the patch's, or the
					// facet's) with respect to this triangle's nine coordinates.
					double dn[3][9];
					int id;
					if (p1) {
						id = T.source_patch[t][k];
						// n_patch = m / |m|, m = sum over the patch of (ang n); this
						// corner's term is (ang n) of THIS triangle, the rest constants:
						// d n_patch = (I - nh nh^T) d(ang n) / |m|.
						const V3<D9b> dm = nrm * ang;
						const Vec3 m = T.patch_sum[id];
						const double ml = aerotelic::Length(m);
						const Vec3 nh = m * (1.0 / ml);
						for (int s = 0; s < 9; ++s) {
							const double dmd[3] = {dm.x.d[s], dm.y.d[s], dm.z.d[s]};
							const double proj = dmd[0] * nh.x + dmd[1] * nh.y + dmd[2] * nh.z;
							dn[0][s] = (dmd[0] - proj * nh.x) / ml;
							dn[1][s] = (dmd[1] - proj * nh.y) / ml;
							dn[2][s] = (dmd[2] - proj * nh.z) / ml;
						}
					} else {
						id = static_cast<int>(3 * t + k);
						for (int s = 0; s < 9; ++s) { dn[0][s] = nrm.x.d[s]; dn[1][s] = nrm.y.d[s]; dn[2][s] = nrm.z.d[s]; }
					}
					for (int f = 0; f < NF; ++f) {
						const PatchWeight& pw = PW[f][bi][id];
						const double wshift = shifting ? -total_s[f] * AW[bi][id] / Sx : 0.0;   // dJ/d(shift) x d(shift)/d(s0_id)
						for (int kk = 0; kk < 3; ++kk) for (int c = 0; c < 3; ++c) {
							const int s = 3 * kk + c;
							const double own = -(free_stream.x * dn[0][s] + free_stream.y * dn[1][s] + free_stream.z * dn[2][s]);
							const double img = -(Vm.x * dn[0][s] + Vm.y * dn[1][s] + Vm.z * dn[2][s]);
							gx[(static_cast<size_t>(f) * NV + vb + tr[kk]) * 3 + c] += pw.own * own + pw.image * img + wshift * own;
						}
					}
				}
				if (shifting) {
					// The areas' part of d(shift)/dX.
					double s0sum = 0.0;
					for (int k = 0; k < 3; ++k) s0sum += res.dofs[bi].sigma[t][k] + W.source_shift;
					for (int f = 0; f < NF; ++f) {
						const double wshift = -total_s[f];
						for (int kk = 0; kk < 3; ++kk) for (int c = 0; c < 3; ++c) {
							const double dQ = A.d[3 * kk + c] / 3.0 * s0sum, dS = A.d[3 * kk + c];
							gx[(static_cast<size_t>(f) * NV + vb + tr[kk]) * 3 + c] += wshift * (dQ * Sx - Qx * dS) / (Sx * Sx);
						}
					}
				}
			}
		}
	}
	S.seconds_pair_loop = std::chrono::duration<double>(Clock::now() - t_pair0).count();

	// ---- 5. sum into the output ----
	if (debug) {
		debug->lambda = lambda;
		debug->dJ_dmu = dJ_dmu;
		debug->explicit_term = S.d_vertex;
		debug->pair_term = S.d_vertex;
		debug->pair_matrix_term = S.d_vertex;
		debug->pair_mass_term = S.d_vertex;
		for (int f = 0; f < NF; ++f) for (size_t bi = 0; bi < NB; ++bi) for (size_t v = 0; v < debug->pair_term[f][bi].size(); ++v) { debug->pair_term[f][bi][v] = Vec3{0.0, 0.0, 0.0}; debug->pair_matrix_term[f][bi][v] = Vec3{0.0, 0.0, 0.0}; debug->pair_mass_term[f][bi][v] = Vec3{0.0, 0.0, 0.0}; }
	}
	for (int f = 0; f < NF; ++f) for (size_t bi = 0; bi < NB; ++bi) {
		const size_t vb = vert_base[bi];
		for (size_t v = 0; v < W.plan.bodies[bi].mesh.vertices.size(); ++v) {
			const size_t at = (static_cast<size_t>(f) * NV + vb + v) * 3;
			const Vec3 g{gx[at], gx[at + 1], gx[at + 2]};
			S.d_vertex[f][bi][v] += g;
			if (debug) { debug->pair_term[f][bi][v] = g; debug->pair_matrix_term[f][bi][v] = Vec3{gxm[at], gxm[at + 1], gxm[at + 2]}; debug->pair_mass_term[f][bi][v] = Vec3{gxmass[at], gxmass[at + 1], gxmass[at + 2]}; }
		}
	}
	// ---- 6. through the symmetry-plane cut, to the INPUT vertices ----
	S.d_input_vertex.assign(NF, std::vector<std::vector<Vec3>>(NB));
	for (size_t bi = 0; bi < NB; ++bi) {
		const tripanel::WakePlan::PreparedBody& pb = W.plan.bodies[bi];
		const std::vector<MeshCutVertexSource>& src = pb.vertex_source;
		const size_t n_in = bodies[bi].mesh.vertices.size();
		for (int f = 0; f < NF; ++f) {
			std::vector<Vec3>& out = S.d_input_vertex[f][bi];
			if (src.empty()) { out = S.d_vertex[f][bi]; continue; }
			std::vector<Vec3> work = S.d_vertex[f][bi];
			// A crossing's record names lower indices: from the top down, hand its
			// derivative to its edge's ends. P = v_a + t (v_b - v_a), t = (y0 - y_a) / (y_b - y_a):
			// dP = (1 - t) dv_a + t dv_b + (v_b - v_a) [dt/dy_a dy_a + dt/dy_b dy_b].
			for (size_t v = work.size(); v-- > 0;) {
				const MeshCutVertexSource& r = src[v];
				if (r.a == r.b) continue;
				const Vec3 g = work[v];
				const Vec3 va = pb.mesh.vertices[r.a], vb = pb.mesh.vertices[r.b];
				const Vec3 e = vb - va;
				const double dy = vb.y - va.y;
				const double ge = aerotelic::Dot(g, e);
				const double dt_dya = std::fabs(dy) > 0.0 ? -(1.0 - r.t) / dy : 0.0;
				const double dt_dyb = std::fabs(dy) > 0.0 ? -r.t / dy : 0.0;
				work[r.a] += g * (1.0 - r.t) + Vec3{0.0, ge * dt_dya, 0.0};
				work[r.b] += g * r.t + Vec3{0.0, ge * dt_dyb, 0.0};
				work[v] = Vec3{0.0, 0.0, 0.0};
			}
			out.assign(n_in, Vec3{0.0, 0.0, 0.0});
			for (size_t v = 0; v < work.size(); ++v) {
				const MeshCutVertexSource& r = src[v];
				if (r.a != r.b || r.a < 0 || static_cast<size_t>(r.a) >= n_in) continue;
				Vec3 g = work[v];
				if (r.snapped) g.y = 0.0;   // put onto the plane: its y is not the input's any more
				out[r.a] += g;
			}
		}
	}
	S.seconds_forward = res.seconds_prepare + res.seconds_influence + res.seconds_solve + res.seconds_post;
	if (forward) *forward = std::move(res);
	return S;
}

} // namespace aerotelic::galerkin
