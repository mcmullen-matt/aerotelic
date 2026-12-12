#include "aerotelic/cdt2.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include "../third_party/predicates/predicates.h"

namespace aerotelic {

namespace {

void EnsureExact() {
	static std::once_flag flag;
	std::call_once(flag, [] { exactinit(); });
}

uint64_t Key(int a, int b) {
	return (static_cast<uint64_t>(static_cast<uint32_t>(std::min(a, b))) << 32) | static_cast<uint32_t>(std::max(a, b));
}

} // namespace

double Cdt2::Orient(int a, int b, int c) const { return orient2d(pts[a].data(), pts[b].data(), pts[c].data()); }

bool Cdt2::HasEdge(int a, int b) const {
	for (const auto& t : tris) {
		if (t[0] < 0) continue;
		for (int k = 0; k < 3; ++k) if ((t[k] == a && t[(k + 1) % 3] == b) || (t[k] == b && t[(k + 1) % 3] == a)) return true;
	}
	return false;
}

void Cdt2::Insert(int p) {
	// The cavity: every live triangle whose circumcircle holds p.
	std::vector<int> cavity;
	for (size_t t = 0; t < tris.size(); ++t) {
		const auto& tr = tris[t];
		if (tr[0] < 0) continue;
		if (incircle(pts[tr[0]].data(), pts[tr[1]].data(), pts[tr[2]].data(), pts[p].data()) > 0.0) cavity.push_back(static_cast<int>(t));
	}
	if (cavity.empty()) throw std::invalid_argument("cdt2: a point lies in no circumcircle (a duplicate point?)");
	std::unordered_map<uint64_t, int> use;
	for (int t : cavity) for (int k = 0; k < 3; ++k) ++use[Key(tris[t][k], tris[t][(k + 1) % 3])];
	std::vector<std::array<int, 2>> boundary;
	for (int t : cavity) for (int k = 0; k < 3; ++k) {
		const int a = tris[t][k], b = tris[t][(k + 1) % 3];
		if (use[Key(a, b)] == 1) boundary.push_back({{a, b}});
	}
	for (int t : cavity) tris[t] = {{-1, -1, -1}};
	for (const auto& e : boundary) {
		const double o = Orient(e[0], e[1], p);
		if (o > 0.0) tris.push_back({{e[0], e[1], p}});
		else if (o < 0.0) tris.push_back({{e[1], e[0], p}});
		else throw std::invalid_argument("cdt2: a point lies exactly on an edge of the triangulation");
	}
}

bool Cdt2::Flip(int c, int d) {
	int t1 = -1, t2 = -1, e = -1, f = -1;
	for (size_t t = 0; t < tris.size(); ++t) {
		const auto& tr = tris[t];
		if (tr[0] < 0) continue;
		for (int k = 0; k < 3; ++k) {
			if (tr[k] == c && tr[(k + 1) % 3] == d) { t1 = static_cast<int>(t); e = tr[(k + 2) % 3]; }
			if (tr[k] == d && tr[(k + 1) % 3] == c) { t2 = static_cast<int>(t); f = tr[(k + 2) % 3]; }
		}
	}
	if (t1 < 0 || t2 < 0) return false;
	if (Orient(e, f, c) * Orient(e, f, d) >= 0.0) return false;
	const std::array<int, 3> n1{{e, c, f}}, n2{{e, f, d}};
	if (Orient(n1[0], n1[1], n1[2]) <= 0.0 || Orient(n2[0], n2[1], n2[2]) <= 0.0) return false;
	tris[t1] = n1;
	tris[t2] = n2;
	return true;
}

void Cdt2::Recover(int a, int b) {
	for (int guard = 0; guard < 100000; ++guard) {
		if (HasEdge(a, b)) return;
		bool flipped = false;
		for (size_t t = 0; t < tris.size() && !flipped; ++t) {
			const auto& tr = tris[t];
			if (tr[0] < 0) continue;
			for (int k = 0; k < 3 && !flipped; ++k) {
				const int c = tr[k], d = tr[(k + 1) % 3];
				if (c == a || c == b || d == a || d == b) continue;
				if (Orient(a, b, c) * Orient(a, b, d) >= 0.0) continue;
				if (Orient(c, d, a) * Orient(c, d, b) >= 0.0) continue;
				flipped = Flip(c, d);
			}
		}
		if (!flipped) throw std::runtime_error("cdt2: a constraint edge could not be recovered (crossing constraints, or a point on it)");
	}
	throw std::runtime_error("cdt2: constraint recovery did not converge");
}

void Cdt2::Build(const std::vector<std::array<int, 2>>& constraints, const std::function<bool(const std::array<double, 2>&)>& outside) {
	EnsureExact();
	tris.clear();
	const int n = static_cast<int>(pts.size());
	if (n < 3) throw std::invalid_argument("cdt2: fewer than three points");
	double lo = std::numeric_limits<double>::infinity(), hi = -lo;
	for (const auto& p : pts) { lo = std::min({lo, p[0], p[1]}); hi = std::max({hi, p[0], p[1]}); }
	const double span = std::max(hi - lo, 1e-300), c = 0.5 * (lo + hi);
	pts.push_back({{c - 20.0 * span, c - 20.0 * span}});
	pts.push_back({{c + 20.0 * span, c - 20.0 * span}});
	pts.push_back({{c, c + 20.0 * span}});
	tris.push_back({{n, n + 1, n + 2}});
	for (int i = 0; i < n; ++i) Insert(i);
	std::unordered_set<uint64_t> locked;
	for (const auto& e : constraints) {
		if (e[0] == e[1]) continue;
		Recover(e[0], e[1]);
		locked.insert(Key(e[0], e[1]));
	}
	// Outside: flood from the super vertices' triangles across unlocked edges.
	std::vector<std::array<int, 3>> live;
	for (const auto& t : tris) if (t[0] >= 0) live.push_back(t);
	tris = std::move(live);
	std::unordered_map<uint64_t, std::array<int, 2>> on_edge;
	for (size_t t = 0; t < tris.size(); ++t) for (int k = 0; k < 3; ++k) {
		auto& e = on_edge.try_emplace(Key(tris[t][k], tris[t][(k + 1) % 3]), std::array<int, 2>{{-1, -1}}).first->second;
		if (e[0] < 0) e[0] = static_cast<int>(t); else e[1] = static_cast<int>(t);
	}
	std::vector<char> out(tris.size(), 0);
	std::vector<int> stack;
	for (size_t t = 0; t < tris.size(); ++t) if (tris[t][0] >= n || tris[t][1] >= n || tris[t][2] >= n) { out[t] = 1; stack.push_back(static_cast<int>(t)); }
	while (!stack.empty()) {
		const int t = stack.back();
		stack.pop_back();
		for (int k = 0; k < 3; ++k) {
			const uint64_t ek = Key(tris[t][k], tris[t][(k + 1) % 3]);
			if (locked.count(ek)) continue;
			const auto& e = on_edge[ek];
			const int o = e[0] == t ? e[1] : e[0];
			if (o >= 0 && !out[o]) { out[o] = 1; stack.push_back(o); }
		}
	}
	std::vector<std::array<int, 3>> kept;
	for (size_t t = 0; t < tris.size(); ++t) {
		if (out[t]) continue;
		if (outside) {
			const auto& tr = tris[t];
			const std::array<double, 2> cen{{(pts[tr[0]][0] + pts[tr[1]][0] + pts[tr[2]][0]) / 3.0, (pts[tr[0]][1] + pts[tr[1]][1] + pts[tr[2]][1]) / 3.0}};
			if (outside(cen)) continue;
		}
		kept.push_back(tris[t]);
	}
	tris = std::move(kept);
	pts.resize(n);
}

} // namespace aerotelic
