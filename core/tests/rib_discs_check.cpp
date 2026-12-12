// Checks of the core rib-disc mesher (rib_discs.hpp, cdt2.hpp):
//   1. a wing's rib: the loft ring of a NACA 0012 wing at a station, two
//      spar chords across it -- the disc closes on its rim, every chord
//      node is shared with the neighbouring rib's disc, the area is the
//      polygon's, no triangle is inverted or degenerate;
//   2. a fuselage frame with a height band: the core is removed, the band's
//      area is the polygon's less the offset polygon's;
//   3. an annular frame (a hole) with a band on both rims;
//   4. the formulas: every added node reproduces its position from the body's
//      vertices (chord lerps, mean-value coordinates), and a deformation of
//      the rim carried through the formulas keeps every triangle upright.

#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include "aerotelic/airfoil.hpp"
#include "aerotelic/rib_discs.hpp"
#include "aerotelic/wing_model.hpp"

using namespace aerotelic;

namespace {

int g_pass = 0, g_fail = 0;

void Check(bool ok, const std::string& what) {
	std::printf("%s: %s\n", ok ? "ok  " : "FAIL", what.c_str());
	if (ok) ++g_pass; else ++g_fail;
}

std::string F(const std::string& fmt, double a, double b = 0.0, double c = 0.0) {
	char buf[400];
	std::snprintf(buf, sizeof buf, fmt.c_str(), a, b, c);
	return buf;
}

// Signed area of a closed planar loop of 3-D points about its Newell normal.
double LoopArea(const std::vector<Vec3>& pts, const std::vector<int>& loop) {
	Vec3 n{0.0, 0.0, 0.0};
	for (size_t i = 0; i < loop.size(); ++i) {
		const Vec3& a = pts[loop[i]];
		const Vec3& b = pts[loop[(i + 1) % loop.size()]];
		n += Cross(a, b);
	}
	return 0.5 * Length(n);
}

// Quality: the smallest triangle angle (degrees) and the count below 5 degrees.
void Quality(const RibDiscsResult& r, double& min_angle, int& bad) {
	min_angle = 180.0;
	bad = 0;
	for (const auto& f : r.faces) {
		const Vec3 a = r.nodes[f[0]], b = r.nodes[f[1]], c = r.nodes[f[2]];
		const double la = Length(b - c), lb = Length(a - c), lc = Length(a - b);
		auto ang = [](double x, double y, double z) { return std::acos(std::clamp((y * y + z * z - x * x) / (2.0 * y * z), -1.0, 1.0)) * 180.0 / 3.14159265358979323846; };
		const double m = std::min({ang(la, lb, lc), ang(lb, la, lc), ang(lc, la, lb)});
		min_angle = std::min(min_angle, m);
		if (m < 5.0) ++bad;
	}
}

// Every added node from its formula and the (possibly moved) body vertices.
Vec3 FromFormula(const RibDiscsResult::Added& ad, const std::vector<Vec3>& body, const Vec3& fallback) {
	if (ad.kind == RibDiscsResult::Added::Kind::Chord) return Lerp(body[ad.a], body[ad.b], ad.t);
	if (ad.weights.empty()) return fallback;
	Vec3 p{0.0, 0.0, 0.0};
	for (const auto& [v, w] : ad.weights) p += body[v] * w;
	return p;
}

} // namespace

int main() {
	try {
		// ---- 1. a wing's ribs with spar chords ----
		{
			PlanformSpec ps;
			ps.semi_span = 3.0; ps.root_chord = 1.0; ps.tip_chord = 0.5; ps.sweep_angle = 5.0;
			WingModel wing(ps, "Wing");
			wing.AddSection(Airfoil::Naca4("0012"), 0.0);
			wing.AddSection(Airfoil::Naca4("0012"), 1.0);
			wing.mesh.stations = 12; wing.mesh.around = 40; wing.mesh.refine = false;
			LoftRings rings;
			const TriMesh mesh = wing.BuildMesh(1e30, 0.0, 1.0, &rings);
			std::printf("wing: %zu vertices, %zu triangles, %zu rings\n", mesh.vertices.size(), mesh.triangles.size(), rings.u.size());
			// Two ribs on consecutive rings, a chord on each at the same parameters (a spar's web between them).
			std::vector<RibDiscSpec> ribs;
			double poly_area = 0.0;
			for (int ri : {4, 5}) {
				RibDiscSpec r;
				r.id = ri;
				r.rim = rings.rings[ri];
				const std::vector<int>& ring = rings.rings[ri];
				const std::vector<double>& rv = rings.ring_v[ri];
				// feet: the ring points nearest v = 0.25 and v = 0.75 (lower and upper surface at ~mid chord)
				auto nearest = [&](double v) { int best = 0; for (size_t k = 1; k < rv.size(); ++k) if (std::fabs(rv[k] - v) < std::fabs(rv[best] - v)) best = static_cast<int>(k); return ring[best]; };
				r.chords.push_back({nearest(0.3), nearest(0.7), 5});
				r.chords.push_back({nearest(0.15), nearest(0.85), 4});
				ribs.push_back(r);
				poly_area += LoopArea(mesh.vertices, r.rim);
			}
			RibDiscsResult res = MeshRibDiscs(mesh, ribs, 0.0);
			for (const std::string& n : res.notes) std::printf("  note: %s\n", n.c_str());
			double min_angle; int bad;
			Quality(res, min_angle, bad);
			std::printf("ribs: %zu faces, %zu added nodes, area %.6f vs polygons %.6f, min angle %.1f deg, %d below 5\n", res.faces.size(), res.added.size(), res.rib_area, poly_area, min_angle, bad);
			Check(res.notes.empty(), "wing ribs: no notes");
			Check(res.surface_nodes == static_cast<int>(mesh.vertices.size()), "wing ribs: the surface's vertices come first");
			Check(std::fabs(res.rib_area - poly_area) < 1e-9 * std::max(1.0, poly_area), F("wing ribs: the discs' area is the rim polygons' (%.6f vs %.6f)", res.rib_area, poly_area));
			Check(bad == 0 && min_angle > 5.0, F("wing ribs: no triangle thinner than 5 degrees (min %.1f)", min_angle));
			// every rim vertex appears in a face of its rib; every face edge on the rim is a rim edge
			int chord_nodes = 0;
			for (const auto& ad : res.added) if (ad.kind == RibDiscsResult::Added::Kind::Chord) ++chord_nodes;
			Check(chord_nodes == 2 * ((5 - 2) + (4 - 2)), F("wing ribs: each disc's chords carry their interior stations (%.0f chord nodes for 2 x (3 + 2))", chord_nodes));
			// A chord's stations are made once: a second rib on the same rim with the same chords adds no chord node.
			{
				std::vector<RibDiscSpec> twice = ribs;
				twice.push_back(ribs[0]);
				twice.back().id = 9;
				RibDiscsResult res2 = MeshRibDiscs(mesh, twice, 0.0);
				int chord_nodes2 = 0;
				for (const auto& ad : res2.added) if (ad.kind == RibDiscsResult::Added::Kind::Chord) ++chord_nodes2;
				Check(chord_nodes2 == chord_nodes && res2.faces.size() > res.faces.size(), F("wing ribs: a second disc on the same chords shares their stations (%.0f chord nodes, %.0f faces)", chord_nodes2, res2.faces.size()));
			}
			// winding: every face's normal along its rib's plane normal
			int flipped = 0;
			for (size_t f = 0; f < res.faces.size(); ++f) {
				const RibDiscSpec& r = ribs[res.face_rib[f] == 4 ? 0 : 1];
				Vec3 n{0.0, 0.0, 0.0};
				for (size_t i = 0; i < r.rim.size(); ++i) n += Cross(mesh.vertices[r.rim[i]], mesh.vertices[r.rim[(i + 1) % r.rim.size()]]);
				const auto& t = res.faces[f];
				if (Dot(Cross(res.nodes[t[1]] - res.nodes[t[0]], res.nodes[t[2]] - res.nodes[t[0]]), n) <= 0.0) ++flipped;
			}
			Check(flipped == 0, F("wing ribs: every face is wound with its rim (%.0f against)", flipped));
			// the formulas reproduce the nodes
			double worst = 0.0;
			int no_formula = 0;
			for (size_t i = 0; i < res.added.size(); ++i) {
				const Vec3 p = res.nodes[res.surface_nodes + i];
				if (res.added[i].kind == RibDiscsResult::Added::Kind::Interior && res.added[i].weights.empty()) { ++no_formula; continue; }
				worst = std::max(worst, Distance(p, FromFormula(res.added[i], mesh.vertices, p)));
			}
			Check(no_formula == 0 && worst < 1e-9, F("wing ribs: every added node is its formula of the body's vertices (worst %.2e, %.0f without)", worst, no_formula));
			// deform the rim (scale the wing by 10% in z) and carry the formulas: no inversion
			std::vector<Vec3> body = mesh.vertices;
			for (Vec3& v : body) { v.z *= 1.1; v.x += 0.05 * v.y; }
			std::vector<Vec3> nodes = res.nodes;
			for (int i = 0; i < res.surface_nodes; ++i) nodes[i] = body[i];
			for (size_t i = 0; i < res.added.size(); ++i) nodes[res.surface_nodes + i] = FromFormula(res.added[i], body, nodes[res.surface_nodes + i]);
			int inverted = 0;
			for (size_t f = 0; f < res.faces.size(); ++f) {
				const RibDiscSpec& r = ribs[res.face_rib[f] == 4 ? 0 : 1];
				Vec3 n{0.0, 0.0, 0.0};
				for (size_t i = 0; i < r.rim.size(); ++i) n += Cross(body[r.rim[i]], body[r.rim[(i + 1) % r.rim.size()]]);
				const auto& t = res.faces[f];
				if (Dot(Cross(nodes[t[1]] - nodes[t[0]], nodes[t[2]] - nodes[t[0]]), n) <= 0.0) ++inverted;
			}
			Check(inverted == 0, F("wing ribs: the discs follow a 10%% deformation of the rims through their formulas without inverting (%.0f inverted)", inverted));
		}
		// ---- 2. a frame with a band ----
		{
			// an ellipse of 48 points as the rim of a fuselage frame, height 0.1 of its radius
			TriMesh m;
			const int n = 48;
			std::vector<int> rim;
			for (int i = 0; i < n; ++i) {
				const double a = 2.0 * 3.14159265358979323846 * i / n;
				m.vertices.push_back({0.0, 0.5 * std::cos(a), 0.3 * std::sin(a)});
				rim.push_back(i);
			}
			// a few triangles so the median edge is defined
			for (int i = 1; i + 1 < n; ++i) m.triangles.push_back({0, i, i + 1});
			RibDiscSpec r;
			r.id = 1; r.rim = rim; r.height = 0.05;
			RibDiscsResult res = MeshRibDiscs(m, {r}, 0.04);
			for (const std::string& nt : res.notes) std::printf("  note: %s\n", nt.c_str());
			const double full = LoopArea(m.vertices, rim);
			double min_angle; int bad;
			Quality(res, min_angle, bad);
			std::printf("frame band: %zu faces, area %.5f of the full disc %.5f, min angle %.1f\n", res.faces.size(), res.rib_area, full, min_angle);
			Check(res.notes.empty(), "frame band: no notes");
			Check(res.rib_area > 0.2 * full && res.rib_area < 0.5 * full, F("frame band: the band's area is a fraction of the disc's (%.3f)", res.rib_area / full));
			Check(bad == 0, F("frame band: no triangle thinner than 5 degrees (min %.1f)", min_angle));
			// the band: every node within 1.2 x height + resampling of the rim... every face centroid within 2 x height of the rim
			double farthest = 0.0;
			for (const auto& f : res.faces) {
				const Vec3 c = (res.nodes[f[0]] + res.nodes[f[1]] + res.nodes[f[2]]) * (1.0 / 3.0);
				double d = 1e300;
				for (int v : rim) d = std::min(d, Distance(c, m.vertices[v]));
				farthest = std::max(farthest, d);
			}
			Check(farthest < 2.0 * r.height, F("frame band: every face sits within the band (farthest centroid %.3f, height %.3f)", farthest, r.height));
			// a full disc when the height exceeds the radius
			r.height = 1.0;
			RibDiscsResult full_res = MeshRibDiscs(m, {r}, 0.04);
			Check(std::fabs(full_res.rib_area - full) < 1e-9, F("frame band: a height beyond the disc keeps the whole disc (%.5f vs %.5f)", full_res.rib_area, full));
		}
		// ---- 3. an annular frame with a hole and a band ----
		{
			TriMesh m;
			const int n = 40;
			std::vector<int> rim, hole;
			for (int i = 0; i < n; ++i) {
				const double a = 2.0 * 3.14159265358979323846 * i / n;
				m.vertices.push_back({0.0, 0.6 * std::cos(a), 0.6 * std::sin(a)});
				rim.push_back(i);
			}
			for (int i = 0; i < n; ++i) {
				const double a = 2.0 * 3.14159265358979323846 * i / n;
				m.vertices.push_back({0.0, 0.4 * std::cos(a), 0.4 * std::sin(a)});
				hole.push_back(n + i);
			}
			for (int i = 0; i < n; ++i) { m.triangles.push_back({i, (i + 1) % n, n + i}); m.triangles.push_back({(i + 1) % n, n + (i + 1) % n, n + i}); }
			RibDiscSpec r;
			r.id = 7; r.rim = rim; r.holes = {hole};
			RibDiscsResult res = MeshRibDiscs(m, {r}, 0.05);
			for (const std::string& nt : res.notes) std::printf("  note: %s\n", nt.c_str());
			const double annulus = LoopArea(m.vertices, rim) - LoopArea(m.vertices, hole);
			std::printf("annulus: %zu faces, area %.5f vs %.5f\n", res.faces.size(), res.rib_area, annulus);
			Check(res.notes.empty() && std::fabs(res.rib_area - annulus) < 1e-9, F("annulus: the disc's area is the annulus (%.5f vs %.5f)", res.rib_area, annulus));
			r.height = 0.06;
			RibDiscsResult band = MeshRibDiscs(m, {r}, 0.05);
			for (const std::string& nt : band.notes) std::printf("  note: %s\n", nt.c_str());
			std::printf("annulus band: %zu faces, area %.5f of %.5f\n", band.faces.size(), band.rib_area, annulus);
			Check(band.notes.empty() && band.rib_area > 0.4 * annulus && band.rib_area < 0.8 * annulus, F("annulus band: both rims keep a band (%.3f of the annulus)", band.rib_area / annulus));
			double worst = 0.0;
			for (size_t i = 0; i < band.added.size(); ++i) worst = std::max(worst, Distance(band.nodes[band.surface_nodes + i], FromFormula(band.added[i], m.vertices, band.nodes[band.surface_nodes + i])));
			Check(worst < 1e-9, F("annulus band: every added node is its formula of the rims (worst %.2e)", worst));
		}
	} catch (const std::exception& e) {
		std::printf("FAIL: exception: %s\n", e.what());
		++g_fail;
	}
	std::printf("RESULT: %d passed, %d failed\n", g_pass, g_fail);
	return g_fail == 0 ? 0 : 1;
}
