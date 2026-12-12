#include "aerotelic/rib_discs.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <stdexcept>

#include "aerotelic/cdt2.hpp"

namespace aerotelic {

namespace {

using P2 = std::array<double, 2>;

std::string Fmt(const char* fmt, double a, double b = 0.0, double c = 0.0) {
	char buf[300];
	std::snprintf(buf, sizeof buf, fmt, a, b, c);
	return buf;
}

// Newell's normal of a closed loop of 3-D points and its offset.
Vec3 LoopNormal(const std::vector<Vec3>& pts, const std::vector<int>& loop) {
	Vec3 n{0.0, 0.0, 0.0};
	for (size_t i = 0; i < loop.size(); ++i) {
		const Vec3& a = pts[loop[i]];
		const Vec3& b = pts[loop[(i + 1) % loop.size()]];
		n.x += (a.y - b.y) * (a.z + b.z);
		n.y += (a.z - b.z) * (a.x + b.x);
		n.z += (a.x - b.x) * (a.y + b.y);
	}
	return Normalized(n);
}

// An orthonormal basis (u, v) of the plane with normal n.
void PlaneBasis(const Vec3& n, Vec3& u, Vec3& v) {
	Vec3 a = std::fabs(n.x) < 0.9 ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0};
	u = Normalized(Cross(n, a));
	v = Cross(n, u);
}

double SignedArea2(const std::vector<P2>& ring) {
	double a = 0.0;
	for (size_t i = 0; i < ring.size(); ++i) {
		const P2& p = ring[i];
		const P2& q = ring[(i + 1) % ring.size()];
		a += p[0] * q[1] - q[0] * p[1];
	}
	return 0.5 * a;
}

bool PointInRing(const P2& p, const std::vector<P2>& ring) {
	bool in = false;
	for (size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
		const P2& a = ring[i];
		const P2& b = ring[j];
		if ((a[1] > p[1]) != (b[1] > p[1])) {
			const double x = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
			if (p[0] < x) in = !in;
		}
	}
	return in;
}

double DistToSegment2(const P2& p, const P2& a, const P2& b) {
	const double dx = b[0] - a[0], dy = b[1] - a[1];
	const double l2 = dx * dx + dy * dy;
	double t = l2 > 0.0 ? ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2 : 0.0;
	t = std::clamp(t, 0.0, 1.0);
	const double ex = a[0] + t * dx - p[0], ey = a[1] + t * dy - p[1];
	return std::sqrt(ex * ex + ey * ey);
}

// Segments a-b and c-d cross strictly (no shared endpoints counted).
bool SegmentsCross2(const P2& a, const P2& b, const P2& c, const P2& d, double& t_ab, double& t_cd) {
	const double dx = b[0] - a[0], dy = b[1] - a[1], ex = d[0] - c[0], ey = d[1] - c[1];
	const double den = dx * ey - dy * ex;
	if (std::fabs(den) <= 1e-14 * std::max(1.0, std::sqrt((dx * dx + dy * dy) * (ex * ex + ey * ey)))) return false;
	const double wx = c[0] - a[0], wy = c[1] - a[1];
	t_ab = (wx * ey - wy * ex) / den;
	t_cd = (wx * dy - wy * dx) / den;
	const double eps = 1e-9;
	return t_ab > eps && t_ab < 1.0 - eps && t_cd > eps && t_cd < 1.0 - eps;
}

// Mean-value coordinates of p with respect to the polygon(s) `loops` (each a
// closed ring of 2-D points, the outer counter-clockwise and the holes
// clockwise): Hormann & Floater's formula, summed over every loop. Returns
// the weights per (loop, vertex) normalised to one; false if p sits on a
// vertex (the caller never asks: interior points are kept clear of the rims).
bool MeanValueWeights(const P2& p, const std::vector<std::vector<P2>>& loops, std::vector<std::vector<double>>& w) {
	double total = 0.0;
	w.assign(loops.size(), {});
	for (size_t L = 0; L < loops.size(); ++L) {
		const std::vector<P2>& ring = loops[L];
		const size_t m = ring.size();
		std::vector<double> r(m), A(m), D(m);
		std::vector<P2> s(m);
		for (size_t i = 0; i < m; ++i) {
			s[i] = {ring[i][0] - p[0], ring[i][1] - p[1]};
			r[i] = std::sqrt(s[i][0] * s[i][0] + s[i][1] * s[i][1]);
			if (r[i] <= 1e-300) return false;
		}
		for (size_t i = 0; i < m; ++i) {
			const size_t j = (i + 1) % m;
			A[i] = 0.5 * (s[i][0] * s[j][1] - s[j][0] * s[i][1]);
			D[i] = s[i][0] * s[j][0] + s[i][1] * s[j][1];
		}
		w[L].assign(m, 0.0);
		for (size_t i = 0; i < m; ++i) {
			const size_t j = (i + 1) % m, h = (i + m - 1) % m;
			// tan(alpha_i / 2) = (r_i r_j - D_i) / (2 A_i)
			const double t_i = std::fabs(A[i]) > 1e-300 ? (r[i] * r[j] - D[i]) / (2.0 * A[i]) : 0.0;
			const double t_h = std::fabs(A[h]) > 1e-300 ? (r[h] * r[i] - D[h]) / (2.0 * A[h]) : 0.0;
			w[L][i] = (t_h + t_i) / r[i];
			total += w[L][i];
		}
	}
	if (std::fabs(total) <= 1e-300) return false;
	for (auto& ring : w) for (double& x : ring) x /= total;
	return true;
}

// The inward offset of a closed ring (counter-clockwise: inward is to the
// left of each edge) by `height`, each vertex moved along its bisector with
// the mitre limited to twice the height; `sign` -1 offsets outward (a hole,
// clockwise, grows into the material by the same rule). Empty if the offset
// polygon turns inside out (an edge reverses, the area changes sign).
std::vector<P2> OffsetRing(const std::vector<P2>& ring, double height, bool grows) {
	const size_t m = ring.size();
	std::vector<P2> out(m);
	for (size_t i = 0; i < m; ++i) {
		const P2& a = ring[(i + m - 1) % m];
		const P2& b = ring[i];
		const P2& c = ring[(i + 1) % m];
		// unit left normals of the two edges at b
		auto left = [](const P2& p, const P2& q) {
			const double dx = q[0] - p[0], dy = q[1] - p[1];
			const double l = std::sqrt(dx * dx + dy * dy);
			return l > 0.0 ? P2{{-dy / l, dx / l}} : P2{{0.0, 0.0}};
		};
		const P2 n1 = left(a, b), n2 = left(b, c);
		P2 bis{{n1[0] + n2[0], n1[1] + n2[1]}};
		const double bl = std::sqrt(bis[0] * bis[0] + bis[1] * bis[1]);
		if (bl <= 1e-12) { out[i] = {{b[0] + n2[0] * height, b[1] + n2[1] * height}}; continue; }
		bis = {{bis[0] / bl, bis[1] / bl}};
		// the mitre length: height / cos(theta/2), limited to 2 x height
		const double cos_half = std::clamp(0.5 * bl, 0.05, 1.0);
		const double len = std::min(height / cos_half, 2.0 * height);
		out[i] = {{b[0] + bis[0] * len, b[1] + bis[1] * len}};
	}
	// Where the offset is more than the local radius of curvature (a tight
	// nose, a sharp corner) edges reverse and the offset polygon folds over
	// itself. Those vertices are dropped, and the check repeated, until every
	// edge keeps its direction -- a poor man's buffer that is good enough for
	// a frame's band; the offset polygon's edge is then a little inside the
	// true offset there. Then: the signed area must keep its sign, and shrink
	// (a rim's inward offset) or grow (a hole's outward one).
	std::vector<P2> src = ring, dst = out;
	for (int round = 0; round < 64 && dst.size() >= 3; ++round) {
		std::vector<char> keep(dst.size(), 1);
		bool any = false;
		for (size_t i = 0; i < dst.size(); ++i) {
			const size_t j = (i + 1) % dst.size();
			const double ex = src[j][0] - src[i][0], ey = src[j][1] - src[i][1];
			const double fx = dst[j][0] - dst[i][0], fy = dst[j][1] - dst[i][1];
			if (ex * fx + ey * fy < 0.0) { keep[i] = 0; keep[j] = 0; any = true; }
		}
		if (!any) break;
		std::vector<P2> s2, d2;
		for (size_t i = 0; i < dst.size(); ++i) if (keep[i]) { s2.push_back(src[i]); d2.push_back(dst[i]); }
		src = std::move(s2);
		dst = std::move(d2);
	}
	if (dst.size() < 3) return {};
	const double a0 = SignedArea2(ring), a1 = SignedArea2(dst);
	if (a0 * a1 <= 0.0) return {};
	if (grows ? std::fabs(a1) <= std::fabs(a0) : std::fabs(a1) >= std::fabs(a0)) return {};
	// Still self-crossing? give up (the caller keeps the whole disc).
	for (size_t i = 0; i < dst.size(); ++i) for (size_t j = i + 2; j < dst.size(); ++j) {
		if (i == 0 && j == dst.size() - 1) continue;
		double t, s;
		if (SegmentsCross2(dst[i], dst[(i + 1) % dst.size()], dst[j], dst[(j + 1) % dst.size()], t, s)) return {};
	}
	return dst;
}

std::vector<P2> ResampleRing(const std::vector<P2>& ring, double max_len) {
	std::vector<P2> out;
	const size_t m = ring.size();
	for (size_t k = 0; k < m; ++k) {
		const P2& a = ring[k];
		const P2& b = ring[(k + 1) % m];
		out.push_back(a);
		const double l = std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]));
		const int parts = max_len > 0.0 ? static_cast<int>(std::ceil(l / max_len)) : 1;
		for (int s = 1; s < parts; ++s) out.push_back({{a[0] + (b[0] - a[0]) * s / parts, a[1] + (b[1] - a[1]) * s / parts}});
	}
	return out;
}

bool RingsCross(const std::vector<P2>& a, const std::vector<P2>& b) {
	for (size_t i = 0; i < a.size(); ++i) for (size_t j = 0; j < b.size(); ++j) {
		double t, s;
		if (SegmentsCross2(a[i], a[(i + 1) % a.size()], b[j], b[(j + 1) % b.size()], t, s)) return true;
	}
	return false;
}

} // namespace

RibDiscsResult MeshRibDiscs(const TriMesh& surface, const std::vector<RibDiscSpec>& ribs, double size) {
	if (surface.vertices.empty()) throw std::invalid_argument("MeshRibDiscs: no surface");
	RibDiscsResult R;
	R.nodes = surface.vertices;
	R.surface_nodes = static_cast<int>(surface.vertices.size());
	const int nv = R.surface_nodes;
	Box3 box;
	for (const Vec3& v : surface.vertices) box.Add(v);
	const double diagonal = std::max(box.Diagonal(), 1e-300);
	if (!(size > 0.0)) {
		std::vector<double> e;
		for (const auto& t : surface.triangles) for (int k = 0; k < 3; ++k) e.push_back(Distance(surface.vertices[t[k]], surface.vertices[t[(k + 1) % 3]]));
		if (!e.empty()) { std::sort(e.begin(), e.end()); size = e[e.size() / 2]; }
		if (!(size > 0.0)) size = 0.01 * diagonal;
	}

	// Chord stations are made once per chord (keyed on the feet and the
	// parameter) and shared by every disc carrying the chord.
	std::map<std::tuple<int, int, long long>, int> chord_nodes;
	auto chord_node = [&](int a, int b, double t) -> int {
		if (a > b) { std::swap(a, b); t = 1.0 - t; }
		const auto key = std::make_tuple(a, b, static_cast<long long>(std::llround(t * 1e9)));
		auto it = chord_nodes.find(key);
		if (it != chord_nodes.end()) return it->second;
		const int idx = static_cast<int>(R.nodes.size());
		R.nodes.push_back(Lerp(surface.vertices[a], surface.vertices[b], t));
		RibDiscsResult::Added ad;
		ad.kind = RibDiscsResult::Added::Kind::Chord;
		ad.a = a; ad.b = b; ad.t = t;
		R.added.push_back(ad);
		chord_nodes.emplace(key, idx);
		return idx;
	};
	// The crossings a chord picks up from bands, per chord (so the chord's
	// stations include them in every disc).
	std::map<std::pair<int, int>, std::vector<double>> chord_crossings;

	for (const RibDiscSpec& rib : ribs) {
		const std::string tag = "rib " + std::to_string(rib.id) + ": ";
		// ---- the loops, in the plane ----
		std::vector<int> rim = rib.rim;
		if (rim.size() > 1 && rim.back() == rim.front()) rim.pop_back();
		bool ok = rim.size() >= 3;
		for (int v : rim) if (v < 0 || v >= nv) ok = false;
		if (!ok) { R.notes.push_back(tag + "its rim is not a loop of the surface's vertices"); continue; }
		const Vec3 n = LoopNormal(surface.vertices, rim);
		if (Length(n) < 0.5) { R.notes.push_back(tag + "its rim has no plane"); continue; }
		Vec3 U, V;
		PlaneBasis(n, U, V);
		const Vec3 origin = surface.vertices[rim[0]];
		auto to2 = [&](const Vec3& p) { const Vec3 d = p - origin; return P2{{Dot(d, U), Dot(d, V)}}; };
		auto to3 = [&](const P2& q) { return origin + U * q[0] + V * q[1]; };
		std::vector<std::vector<int>> loops{rim};
		int bad_holes = 0;
		for (const std::vector<int>& h : rib.holes) {
			std::vector<int> hole = h;
			if (hole.size() > 1 && hole.back() == hole.front()) hole.pop_back();
			bool hok = hole.size() >= 3;
			for (int v : hole) if (v < 0 || v >= nv) hok = false;
			if (!hok) { ++bad_holes; continue; }
			loops.push_back(hole);
		}
		if (bad_holes > 0) R.notes.push_back(tag + std::to_string(bad_holes) + " hole loop(s) are not loops of the surface's vertices; left out");
		std::vector<std::vector<P2>> rings(loops.size());
		for (size_t L = 0; L < loops.size(); ++L) {
			for (int v : loops[L]) rings[L].push_back(to2(surface.vertices[v]));
			const double a = SignedArea2(rings[L]);
			const bool want_ccw = L == 0;
			if ((a > 0.0) != want_ccw) { std::reverse(loops[L].begin(), loops[L].end()); std::reverse(rings[L].begin(), rings[L].end()); }
		}
		// Distinct rim vertices (a loop may visit a vertex twice at a pinch): refuse.
		{
			std::vector<int> all;
			for (const auto& L : loops) all.insert(all.end(), L.begin(), L.end());
			std::sort(all.begin(), all.end());
			if (std::adjacent_find(all.begin(), all.end()) != all.end()) { R.notes.push_back(tag + "a vertex appears twice on its rims; the disc is not meshed"); continue; }
		}

		// ---- the band's inner rings ----
		std::vector<std::vector<P2>> inner;         // the core's boundary: the rim's inward offset, the holes' outward offsets
		if (rib.height > 0.0) {
			bool band_ok = true;
			for (size_t L = 0; L < rings.size() && band_ok; ++L) {
				std::vector<P2> off = OffsetRing(rings[L], rib.height, /*grows*/ L > 0);
				if (off.empty()) {
					if (L == 0) { band_ok = false; break; }   // the rim's offset vanished: the band is the whole disc
					continue;                                   // a hole's offset vanished: that hole's band fills to the rim's
				}
				inner.push_back(ResampleRing(off, 1.5 * size));
			}
			for (size_t i = 0; i < inner.size() && band_ok; ++i) for (size_t j = i + 1; j < inner.size() && band_ok; ++j) if (RingsCross(inner[i], inner[j])) band_ok = false;
			if (!band_ok) inner.clear();
		}
		// Without an offset ring (the offset folded, or the rims' offsets met)
		// the band is still the band: triangles whose centroid is farther than
		// the height from every rim are dropped, the inner edge then following
		// the triangles rather than a ring of its own.
		const bool distance_band = rib.height > 0.0 && inner.empty();

		// ---- the chords of this disc ----
		struct Chord { int a, b, n; std::vector<double> ts; };
		std::vector<Chord> chords;
		for (const auto& c : rib.chords) {
			const int a = c[0], b = c[1];
			if (a < 0 || a >= nv || b < 0 || b >= nv || a == b) { R.notes.push_back(tag + "a chord's feet are not surface vertices"); continue; }
			bool on = false, on_b = false;
			for (const auto& L : loops) for (int v : L) { if (v == a) on = true; if (v == b) on_b = true; }
			if (!on || !on_b) { R.notes.push_back(tag + Fmt("the chord between vertices %.0f and %.0f does not end on its rims; left out", a, b)); continue; }
			// A chord leaving the disc (through a hole, or outside the rim) is not embedded.
			const P2 pa = to2(surface.vertices[a]), pb = to2(surface.vertices[b]);
			bool leaves = false;
			for (int k = 1; k < 32 && !leaves; ++k) {
				const double t = k / 32.0;
				const P2 p{{pa[0] + (pb[0] - pa[0]) * t, pa[1] + (pb[1] - pa[1]) * t}};
				if (!PointInRing(p, rings[0])) leaves = true;
				for (size_t L = 1; L < rings.size() && !leaves; ++L) if (PointInRing(p, rings[L])) leaves = true;
			}
			if (leaves) { R.notes.push_back(tag + Fmt("the chord between vertices %.0f and %.0f leaves the rib's section (a spar web through a flap's hinge cavity?); not embedded, the web will not share this rib's nodes", a, b)); continue; }
			Chord ch{a, b, std::max(c[2], 2), {}};
			for (int k = 1; k < ch.n - 1; ++k) ch.ts.push_back(static_cast<double>(k) / (ch.n - 1));
			// crossings with the band's inner rings: the chord and the ring share the point
			for (std::vector<P2>& ring : inner) {
				std::vector<std::pair<size_t, std::pair<double, P2>>> inserts;
				for (size_t k = 0; k < ring.size(); ++k) {
					double t_ab, t_cd;
					if (SegmentsCross2(pa, pb, ring[k], ring[(k + 1) % ring.size()], t_ab, t_cd)) {
						ch.ts.push_back(t_ab);
						inserts.push_back({k, {t_cd, P2{{pa[0] + (pb[0] - pa[0]) * t_ab, pa[1] + (pb[1] - pa[1]) * t_ab}}}});
					}
				}
				if (!inserts.empty()) {
					std::vector<P2> out;
					for (size_t k = 0; k < ring.size(); ++k) {
						out.push_back(ring[k]);
						std::vector<std::pair<double, P2>> here;
						for (const auto& ins : inserts) if (ins.first == k) here.push_back(ins.second);
						std::sort(here.begin(), here.end(), [](const auto& x, const auto& y) { return x.first < y.first; });
						for (const auto& h : here) out.push_back(h.second);
					}
					ring = std::move(out);
				}
			}
			// the stations: the even ones not within 1e-6 of a crossing, plus the crossings
			std::vector<double> ts;
			std::vector<double> cross(ch.ts.begin() + std::min<size_t>(ch.ts.size(), static_cast<size_t>(std::max(ch.n - 2, 0))), ch.ts.end());
			std::sort(cross.begin(), cross.end());
			for (int k = 1; k < ch.n - 1; ++k) {
				const double e = static_cast<double>(k) / (ch.n - 1);
				bool near = false;
				for (double t : cross) if (std::fabs(e - t) <= 1e-6) near = true;
				if (!near) ts.push_back(e);
			}
			for (double t : cross) if (ts.empty() || std::fabs(t - ts.back()) > 1e-6) ts.push_back(t);
			std::sort(ts.begin(), ts.end());
			ch.ts = ts;
			chords.push_back(ch);
		}

		// ---- the points of the triangulation ----
		// Node ids: body vertices (their own index), then R.nodes indices for
		// everything added. `local` maps a point of the CDT to a node index.
		std::vector<int> local;          // CDT point -> node index (>= 0), or -1 for a point not yet a node
		std::vector<P2> pts;
		std::map<int, int> cdt_of_node;  // node index -> CDT point
		auto add_node_point = [&](int node, const P2& p) {
			auto it = cdt_of_node.find(node);
			if (it != cdt_of_node.end()) return it->second;
			const int k = static_cast<int>(pts.size());
			pts.push_back(p);
			local.push_back(node);
			cdt_of_node.emplace(node, k);
			return k;
		};
		std::vector<std::array<int, 2>> constraints;
		for (size_t L = 0; L < loops.size(); ++L) {
			for (size_t i = 0; i < loops[L].size(); ++i) {
				const int k0 = add_node_point(loops[L][i], rings[L][i]);
				const int k1 = add_node_point(loops[L][(i + 1) % loops[L].size()], rings[L][(i + 1) % loops[L].size()]);
				constraints.push_back({{k0, k1}});
			}
		}
		for (const Chord& ch : chords) {
			int prev = add_node_point(ch.a, to2(surface.vertices[ch.a]));
			for (double t : ch.ts) {
				const int node = chord_node(ch.a, ch.b, t);
				const int k = add_node_point(node, to2(R.nodes[node]));
				constraints.push_back({{prev, k}});
				prev = k;
			}
			constraints.push_back({{prev, add_node_point(ch.b, to2(surface.vertices[ch.b]))}});
		}
		// the inner rings: new nodes with the Inner formula (a rim vertex offset), resampled points marked Interior-like
		std::vector<std::vector<int>> inner_cdt(inner.size());
		for (size_t r = 0; r < inner.size(); ++r) {
			const std::vector<P2>& ring = inner[r];
			std::vector<int> ks;
			for (size_t i = 0; i < ring.size(); ++i) {
				// shared with a chord station? (a crossing point was given to both)
				int node = -1;
				for (const Chord& ch : chords) for (double t : ch.ts) {
					const int cn = chord_node(ch.a, ch.b, t);
					const P2 q = to2(R.nodes[cn]);
					if (std::fabs(q[0] - ring[i][0]) <= 1e-9 * diagonal && std::fabs(q[1] - ring[i][1]) <= 1e-9 * diagonal) node = cn;
				}
				if (node < 0) {
					node = static_cast<int>(R.nodes.size());
					R.nodes.push_back(to3(ring[i]));
					RibDiscsResult::Added ad;
					ad.kind = RibDiscsResult::Added::Kind::Inner;
					ad.height = rib.height;
					R.added.push_back(ad);
				}
				ks.push_back(add_node_point(node, ring[i]));
			}
			for (size_t i = 0; i < ks.size(); ++i) constraints.push_back({{ks[i], ks[(i + 1) % ks.size()]}});
			inner_cdt[r] = ks;
		}
		// the lattice of interior points, clear of every constraint
		const int n_fixed = static_cast<int>(pts.size());
		// The lattice spacing. gmsh's discs at MeshSizeMax = size came out with
		// edges well under the size (2.3 x the triangles of a lattice at the
		// size on my_drone), and the structural results had been validated on
		// them; 0.7 x the size puts the disc's element count near gmsh's, so
		// the shells' stiffness does not move with the mesher.
		double factor = 0.7;
		if (const char* env = std::getenv("AEROTELIC_RIB_LATTICE")) { const double f = std::atof(env); if (f > 0.05 && f < 5.0) factor = f; }   // a refinement study's knob
		const double h = factor * size;
		std::vector<std::pair<P2, P2>> segs;
		for (const auto& c : constraints) segs.push_back({pts[c[0]], pts[c[1]]});
		{
			double lo0 = 1e300, lo1 = 1e300, hi0 = -1e300, hi1 = -1e300;
			for (const P2& p : rings[0]) { lo0 = std::min(lo0, p[0]); hi0 = std::max(hi0, p[0]); lo1 = std::min(lo1, p[1]); hi1 = std::max(hi1, p[1]); }
			const double clear = 0.55 * h;
			for (double x = lo0 + 0.37 * h; x < hi0; x += h) {
				for (double y = lo1 + 0.61 * h; y < hi1; y += h) {
					const P2 p{{x, y}};
					if (!PointInRing(p, rings[0])) continue;
					bool skip = false;
					for (size_t L = 1; L < rings.size() && !skip; ++L) if (PointInRing(p, rings[L])) skip = true;
					for (size_t s = 0; s < segs.size() && !skip; ++s) if (DistToSegment2(p, segs[s].first, segs[s].second) < clear) skip = true;
					if (skip) continue;
					pts.push_back(p);
					local.push_back(-1);
				}
			}
		}

		// ---- the triangulation ----
		Cdt2 cdt;
		cdt.pts = pts;
		std::vector<std::vector<P2>> core_rings = inner;
		const std::function<bool(const P2&)> outside = [&](const P2& cen) {
			if (!PointInRing(cen, rings[0])) return true;
			for (size_t L = 1; L < rings.size(); ++L) if (PointInRing(cen, rings[L])) return true;
			if (!core_rings.empty()) {
				// inside the core: inside the rim's offset and outside every hole's offset
				bool in_core = PointInRing(cen, core_rings[0]);
				for (size_t r = 1; r < core_rings.size() && in_core; ++r) if (PointInRing(cen, core_rings[r])) in_core = false;
				if (in_core) return true;
			} else if (distance_band) {
				double d = 1e300;
				for (const std::vector<P2>& ring : rings) for (size_t i = 0; i < ring.size(); ++i) d = std::min(d, DistToSegment2(cen, ring[i], ring[(i + 1) % ring.size()]));
				if (d > rib.height) return true;
			}
			return false;
		};
		try {
			cdt.Build(constraints, outside);
			// Ruppert's refinement of thin triangles: the circumcentre of a
			// triangle with an angle under 10 degrees is inserted when it lies in
			// the domain and clear of every fixed edge (a rim or chord edge cannot
			// be split: it is the skin's or the web's). A thin triangle at a tight
			// rim corner, whose circumcentre falls outside or on the rim, stays and
			// is counted below.
			for (int round = 0; round < 8; ++round) {
				std::vector<P2> adds;
				for (const auto& t : cdt.tris) {
					const P2& a = cdt.pts[t[0]];
					const P2& b = cdt.pts[t[1]];
					const P2& c = cdt.pts[t[2]];
					const double la = std::hypot(b[0] - c[0], b[1] - c[1]), lb = std::hypot(a[0] - c[0], a[1] - c[1]), lc = std::hypot(a[0] - b[0], a[1] - b[1]);
					auto ang = [](double x, double y, double z) { return std::acos(std::clamp((y * y + z * z - x * x) / std::max(2.0 * y * z, 1e-300), -1.0, 1.0)); };
					const double m = std::min({ang(la, lb, lc), ang(lb, la, lc), ang(lc, la, lb)}) * 180.0 / 3.14159265358979323846;
					if (m >= 10.0) continue;
					const double d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
					if (std::fabs(d) < 1e-300) continue;
					const double a2 = a[0] * a[0] + a[1] * a[1], b2 = b[0] * b[0] + b[1] * b[1], c2 = c[0] * c[0] + c[1] * c[1];
					const P2 cc{{(a2 * (b[1] - c[1]) + b2 * (c[1] - a[1]) + c2 * (a[1] - b[1])) / d, (a2 * (c[0] - b[0]) + b2 * (a[0] - c[0]) + c2 * (b[0] - a[0])) / d}};
					if (outside(cc)) continue;
					bool near = false;
					for (const auto& s : segs) if (DistToSegment2(cc, s.first, s.second) < 0.3 * h) { near = true; break; }
					for (const P2& p : cdt.pts) if (!near && std::hypot(p[0] - cc[0], p[1] - cc[1]) < 0.3 * h) near = true;
					for (const P2& p : adds) if (!near && std::hypot(p[0] - cc[0], p[1] - cc[1]) < 0.3 * h) near = true;
					if (near) continue;
					adds.push_back(cc);
				}
				if (adds.empty()) break;
				for (const P2& p : adds) { pts.push_back(p); local.push_back(-1); }
				cdt.pts = pts;
				cdt.tris.clear();
				cdt.Build(constraints, outside);
			}
		} catch (const std::exception& e) {
			R.notes.push_back(tag + std::string("the disc could not be triangulated: ") + e.what());
			continue;
		}
		if (cdt.tris.empty()) { R.notes.push_back(tag + "no triangle in its disc"); continue; }

		// ---- a few smoothing passes on the lattice points, boundary fixed ----
		{
			std::vector<std::vector<int>> nb(pts.size());
			for (const auto& t : cdt.tris) for (int k = 0; k < 3; ++k) { nb[t[k]].push_back(t[(k + 1) % 3]); nb[t[k]].push_back(t[(k + 2) % 3]); }
			for (int pass = 0; pass < 4; ++pass) {
				std::vector<P2> moved = cdt.pts;
				for (size_t i = n_fixed; i < pts.size(); ++i) {
					if (nb[i].empty()) continue;
					P2 c{{0.0, 0.0}};
					for (int j : nb[i]) { c[0] += cdt.pts[j][0]; c[1] += cdt.pts[j][1]; }
					moved[i] = {{c[0] / nb[i].size(), c[1] / nb[i].size()}};
				}
				bool ok_move = true;
				std::vector<P2> keep = cdt.pts;
				cdt.pts = moved;
				for (const auto& t : cdt.tris) if (cdt.Orient(t[0], t[1], t[2]) <= 0.0) { ok_move = false; break; }
				if (!ok_move) { cdt.pts = keep; break; }
			}
		}

		// ---- the interior nodes: mean-value coordinates over the rims ----
		for (size_t i = n_fixed; i < cdt.pts.size(); ++i) {
			std::vector<std::vector<double>> w;
			RibDiscsResult::Added ad;
			ad.kind = RibDiscsResult::Added::Kind::Interior;
			if (MeanValueWeights(cdt.pts[i], rings, w)) {
				for (size_t L = 0; L < loops.size(); ++L) for (size_t k = 0; k < loops[L].size(); ++k) if (w[L][k] != 0.0) ad.weights.push_back({loops[L][k], w[L][k]});
			}
			local[i] = static_cast<int>(R.nodes.size());
			R.nodes.push_back(to3(cdt.pts[i]));
			R.added.push_back(ad);
		}
		// Inner-ring nodes: their formula is the rim vertex they offset (the
		// resampled points between two offsets are a lerp of those); recorded
		// as mean-value combinations too, which is exact for a planar point.
		for (size_t r = 0; r < inner_cdt.size(); ++r) {
			for (int k : inner_cdt[r]) {
				const int node = local[k];
				if (node < nv) continue;
				RibDiscsResult::Added& ad = R.added[node - nv];
				if (ad.kind != RibDiscsResult::Added::Kind::Inner || !ad.weights.empty()) continue;
				std::vector<std::vector<double>> w;
				if (MeanValueWeights(cdt.pts[k], rings, w)) for (size_t L = 0; L < loops.size(); ++L) for (size_t q = 0; q < loops[L].size(); ++q) if (w[L][q] != 0.0) ad.weights.push_back({loops[L][q], w[L][q]});
			}
		}

		// ---- the faces, and a word on their quality ----
		double min_angle = 180.0;
		int thin = 0, n_faces = 0;
		for (const auto& t : cdt.tris) {
			std::array<int, 3> f{{local[t[0]], local[t[1]], local[t[2]]}};
			if (f[0] == f[1] || f[1] == f[2] || f[0] == f[2]) continue;
			R.faces.push_back(f);
			R.face_rib.push_back(rib.id);
			++n_faces;
			const P2& a = cdt.pts[t[0]];
			const P2& b = cdt.pts[t[1]];
			const P2& c = cdt.pts[t[2]];
			const double la = std::hypot(b[0] - c[0], b[1] - c[1]), lb = std::hypot(a[0] - c[0], a[1] - c[1]), lc = std::hypot(a[0] - b[0], a[1] - b[1]);
			auto ang = [](double x, double y, double z) { return std::acos(std::clamp((y * y + z * z - x * x) / std::max(2.0 * y * z, 1e-300), -1.0, 1.0)) * 180.0 / 3.14159265358979323846; };
			const double m = std::min({ang(la, lb, lc), ang(lb, la, lc), ang(lc, la, lb)});
			min_angle = std::min(min_angle, m);
			if (m < 5.0) ++thin;
		}
		if (thin > 0) R.notes.push_back(tag + Fmt("%.0f of %.0f triangles are thinner than 5 degrees (the least %.1f)", thin, n_faces, min_angle));
	}

	// Only the added nodes a face uses stay (a core's lattice points go).
	{
		std::vector<char> used(R.nodes.size(), 0);
		for (int i = 0; i < nv; ++i) used[i] = 1;
		for (const auto& f : R.faces) for (int k : f) used[k] = 1;
		std::vector<int> remap(R.nodes.size(), -1);
		std::vector<Vec3> nodes;
		std::vector<RibDiscsResult::Added> added;
		for (size_t i = 0; i < R.nodes.size(); ++i) {
			if (!used[i]) continue;
			remap[i] = static_cast<int>(nodes.size());
			nodes.push_back(R.nodes[i]);
			if (static_cast<int>(i) >= nv) added.push_back(R.added[i - nv]);
		}
		for (auto& f : R.faces) for (int& k : f) k = remap[k];
		R.nodes = std::move(nodes);
		R.added = std::move(added);
	}
	R.rib_area = 0.0;
	for (const auto& f : R.faces) R.rib_area += 0.5 * Length(Cross(R.nodes[f[1]] - R.nodes[f[0]], R.nodes[f[2]] - R.nodes[f[0]]));
	return R;
}

} // namespace aerotelic
