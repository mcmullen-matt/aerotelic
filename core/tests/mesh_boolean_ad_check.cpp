// Checks the boolean's per-vertex PROVENANCE and the chain rule through it
// (mesh_boolean.hpp: MeshBooleanProvenance, MeshBooleanDerivative,
// MeshBooleanProvenanceCheck; core/docs/geometry_ad_survey.md section 5).
//
// A sphere and a box, overlapping, under every operation: every output
// vertex has a record, the records re-evaluate to the vertices to rounding,
// and the derivative of the result for a smooth motion of the operands'
// vertices matches a central difference of two complete booleans run on
// the moved operands (the combinatorics are checked to be the same). Then a
// chained fuse with a cylinder composes the derivative through two
// operations, and a refined cut reports the points that have no formula.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "aerotelic/mesh.hpp"
#include "aerotelic/mesh_boolean.hpp"

using namespace aerotelic;

namespace {

int g_passed = 0, g_failed = 0;
void Check(bool ok, const std::string& what) {
	std::printf("%s: %s\n", ok ? "ok  " : "FAIL", what.c_str());
	if (ok) ++g_passed; else ++g_failed;
}
std::string Fmt(const char* fmt, double a, double b = 0.0, double c = 0.0, double d = 0.0) {
	char buf[400];
	std::snprintf(buf, sizeof buf, fmt, a, b, c, d);
	return buf;
}

// The operands' motions: one direction per vertex, smooth over the body.
// The box's and the cylinder's are AFFINE in the position, so their planar
// faces (a quad as two triangles, a cap as a fan) stay planar and the
// plane representatives (PlaneRepresentatives) do not change under the
// motion -- a non-affine motion would crease a face and change the
// combinatorics, which no derivative describes. The sphere's is general.
std::vector<Vec3> SphereMotion(const TriMesh& m) {
	std::vector<Vec3> d(m.vertices.size());
	for (size_t i = 0; i < d.size(); ++i) { const Vec3& p = m.vertices[i]; d[i] = {0.10 + 0.20 * p.z * p.z, 0.05 * p.x * p.y, -0.10 * p.y + 0.3 * p.x * p.z}; }
	return d;
}
std::vector<Vec3> BoxMotion(const TriMesh& m) {
	std::vector<Vec3> d(m.vertices.size());
	for (size_t i = 0; i < d.size(); ++i) { const Vec3& p = m.vertices[i]; d[i] = {0.30 * p.x + 0.10, -0.20 * p.y + 0.05 * p.z, 0.15 * p.z + 0.05 * p.x}; }
	return d;
}
std::vector<Vec3> CylinderMotion(const TriMesh& m) {
	std::vector<Vec3> d(m.vertices.size());
	for (size_t i = 0; i < d.size(); ++i) { const Vec3& p = m.vertices[i]; d[i] = {0.02 - 0.1 * p.y, 0.10 + 0.10 * p.x, 0.05 * p.x + 0.2 * p.z}; }
	return d;
}
TriMesh Moved(const TriMesh& m, const std::vector<Vec3>& d, double h) {
	TriMesh out = m;
	for (size_t i = 0; i < out.vertices.size(); ++i) out.vertices[i] = out.vertices[i] + d[i] * h;
	return out;
}

// The vertex of `moved` within `tol` of each vertex of `base` (one to one),
// and whether the triangles agree under that map; empty if not. The boolean
// numbers its vertices in order of creation, and a point two formulas make
// to rounding at the base design (the halves of a planar quad) may be two
// points at the moved design, one of them unused -- the same mesh with its
// vertices relabelled.
std::vector<int> Correspond(const TriMesh& base, const TriMesh& moved, double tol) {
	std::vector<int> map(base.vertices.size(), -1);
	if (base.vertices.size() != moved.vertices.size() || base.triangles.size() != moved.triangles.size()) return {};
	std::vector<int> order(moved.vertices.size());
	for (size_t i = 0; i < order.size(); ++i) order[i] = static_cast<int>(i);
	std::sort(order.begin(), order.end(), [&](int p, int q) { return moved.vertices[p].x < moved.vertices[q].x; });
	std::vector<char> taken(moved.vertices.size(), 0);
	for (size_t i = 0; i < base.vertices.size(); ++i) {
		const Vec3& p = base.vertices[i];
		auto lo = std::lower_bound(order.begin(), order.end(), p.x - tol, [&](int q, double x) { return moved.vertices[q].x < x; });
		int found = -1;
		double best = tol;   // the nearest untaken vertex within tol; the triangle comparison below validates the map
		for (auto it = lo; it != order.end() && moved.vertices[*it].x <= p.x + tol; ++it) {
			if (taken[*it]) continue;
			const double dist = Distance(moved.vertices[*it], p);
			if (dist <= best) { best = dist; found = *it; }
		}
		if (found < 0) return {};
		map[i] = found;
		taken[found] = 1;
	}
	auto sorted = [](std::vector<std::array<int, 3>> tris) { for (auto& t : tris) std::sort(t.begin(), t.end()); std::sort(tris.begin(), tris.end()); return tris; };
	std::vector<std::array<int, 3>> mapped = base.triangles;
	for (auto& t : mapped) for (int k = 0; k < 3; ++k) t[k] = map[t[k]];
	if (sorted(mapped) != sorted(moved.triangles)) return {};
	return map;
}

// The central difference of two booleans against the chain rule, for one
// operation on (a, b) with motions (da, db). Returns false if the moved
// operands did not give the same combinatorics (then nothing is compared).
struct FdResult { bool same_combinatorics = false; double max_error = 0.0, max_derivative = 0.0, max_error_aliased = 0.0; int n_unknown = 0, n_aliased = 0; };
FdResult DifferenceCheck(const TriMesh& a, const TriMesh& b, MeshBooleanOp op, const MeshBooleanOptions& options, const std::vector<Vec3>& da, const std::vector<Vec3>& db, double h) {
	FdResult r;
	MeshBooleanProvenance prov;
	TriMesh base = MeshBoolean(a, b, op, nullptr, options, nullptr, &prov);
	TriMesh plus = MeshBoolean(Moved(a, da, h), Moved(b, db, h), op, nullptr, options);
	TriMesh minus = MeshBoolean(Moved(a, da, -h), Moved(b, db, -h), op, nullptr, options);
	const std::vector<int> mp = Correspond(base, plus, 20.0 * h), mm = Correspond(base, minus, 20.0 * h);   // vertices move by up to ~1.2 h; the mesh's spacing is ~1e-2
	r.same_combinatorics = !mp.empty() && !mm.empty();
	if (!r.same_combinatorics) return r;
	std::vector<Vec3> d = MeshBooleanDerivative(a, b, prov, da, db, &r.n_unknown);
	size_t worst_i = 0;
	for (size_t i = 0; i < d.size(); ++i) {
		const Vec3 fd = (plus.vertices[mp[i]] - minus.vertices[mm[i]]) / (2.0 * h);
		if (Length(fd - d[i]) > r.max_error) worst_i = i;
		r.max_error = std::max(r.max_error, Length(fd - d[i]));
		r.max_derivative = std::max(r.max_derivative, Length(d[i]));
		if (prov.out[i].aliased) { r.max_error_aliased = std::max(r.max_error_aliased, Length(fd - d[i])); ++r.n_aliased; }
	}
	std::printf("   %d aliased vertices, their worst error %.2e\n", r.n_aliased, r.max_error_aliased);
	if (r.max_error > 1e-6) {
		const auto& rec = prov.out[worst_i];
		const Vec3& p = base.vertices[worst_i];
		const Vec3 fd = (plus.vertices[mp[worst_i]] - minus.vertices[mm[worst_i]]) / (2.0 * h);
		std::printf("   worst vertex %zu at (%.9g %.9g %.9g): kind %d side %d index %d edge %d-%d plane %d %d %d s %.6g aliased %d; derivative (%.6g %.6g %.6g) vs difference (%.6g %.6g %.6g)\n",
			worst_i, p.x, p.y, p.z, static_cast<int>(rec.kind), rec.side, rec.index, rec.u, rec.v, rec.plane[0], rec.plane[1], rec.plane[2], rec.s, rec.aliased ? 1 : 0, d[worst_i].x, d[worst_i].y, d[worst_i].z, fd.x, fd.y, fd.z);
	}
	return r;
}

} // namespace

int main() {
	setvbuf(stdout, nullptr, _IONBF, 0);
	TriMesh sph = EllipsoidMesh(1.0, 1.0, 1.0, 2e-3);
	TriMesh box = BoxMesh(2.0, 1.0, 0.5);
	box.Translate({0.8, 0.1, 0.05});
	const std::vector<Vec3> dsph = SphereMotion(sph), dbox = BoxMotion(box);
	// The step: large enough that the crossings of an edge with the two
	// halves of a planar quad -- one point to rounding at the base design,
	// merged within the boolean's floor of 1e-9 of the diagonal -- separate
	// at the moved designs (they part by ~h x quad size^2 x the motion's
	// curvature), so the difference measures the containing triangle's
	// formula, which the record names, and not the floor's merge. Small
	// enough that the central difference's h^2 term stays under 1e-7.
	// What remains is a point within a hair (1e-3) of such a diagonal: its
	// two crossings part by less than the floor on one side of the step,
	// and the difference carries the merge, 1e-9 / 2h ~ 5e-6 of the
	// derivative. The tolerance allows it; the printout names the vertex.
	const double h = 1e-4;
	const double fd_tolerance = 2e-5;

	// ---- the records, and their values ----
	const MeshBooleanOp ops[3] = {MeshBooleanOp::Fuse, MeshBooleanOp::Cut, MeshBooleanOp::Common};
	for (MeshBooleanOp op : ops) {
		const std::string name = std::string("sphere+box ") + MeshBooleanOpName(op);
		try {
			MeshBooleanProvenance prov;
			TriMesh r = MeshBoolean(sph, box, op, nullptr, {}, nullptr, &prov);
			std::printf("%s: %zu vertices: %d operand, %d seam, %d midpoint, %d refined, %d lost, %d aliased\n", name.c_str(), r.vertices.size(), prov.n_operand, prov.n_seam, prov.n_midpoint, prov.n_refined, prov.n_lost, prov.n_aliased);
			Check(prov.out.size() == r.vertices.size(), name + ": one record per vertex of the result");
			Check(prov.n_seam > 0 && prov.n_operand + prov.n_seam == static_cast<int>(r.vertices.size()) && prov.n_refined == 0 && prov.n_lost == 0, name + ": every vertex is an operand's or a seam point (no refinement here)");
			Check(prov.n_aliased == 0, name + ": no point is left under two formulas (the planar quads' halves claimed by the triangle whose segment ends there)");
			// Every seam record names the plane the segment lies in: a triangle
			// of the other mesh that contains the point, or (a box face is two
			// triangles with one representative) one exactly coplanar with such
			// a triangle -- not a neighbour coplanar only to rounding.
			int n_outside = 0;
			double worst_margin = -1e300;
			for (size_t i = 0; i < prov.out.size(); ++i) {
				const auto& rec = prov.out[i];
				if (rec.kind != MeshBooleanProvenance::Kind::Seam) continue;
				const TriMesh& o = rec.side == 0 ? box : sph;
				const Vec3 c0[3] = {o.vertices[rec.plane[0]], o.vertices[rec.plane[1]], o.vertices[rec.plane[2]]};
				const Vec3 n0 = Normalized(Cross(c0[1] - c0[0], c0[2] - c0[0]));
				double best = 1e300;   // the smallest "outside" margin over the triangles exactly coplanar with the record's
				for (size_t t = 0; t < o.triangles.size(); ++t) {
					const auto& tr = o.triangles[t];
					const Vec3 c[3] = {o.vertices[tr[0]], o.vertices[tr[1]], o.vertices[tr[2]]};
					bool coplanar = true;
					for (int k = 0; k < 3 && coplanar; ++k) coplanar = std::fabs(Dot(c[k] - c0[0], n0)) <= 1e-15;
					if (!coplanar) continue;
					double margin = -1e300;
					for (int k = 0; k < 3; ++k) margin = std::max(margin, -Dot(Cross(c[(k + 1) % 3] - c[k], r.vertices[i] - c[k]), n0));
					best = std::min(best, margin);
				}
				worst_margin = std::max(worst_margin, best);
				if (best > 1e-9) ++n_outside;
			}
			Check(n_outside == 0, Fmt((name + ": every seam record's plane is that of a triangle containing its point (%.0f not, worst margin %.2e)").c_str(), n_outside, worst_margin));
			for (size_t i = 0, shown = 0; i < prov.out.size() && shown < 12; ++i) {
				const auto& rec = prov.out[i];
				if (!rec.aliased) continue;
				++shown;
				const Vec3& p = r.vertices[i];
				std::printf("   aliased vertex %zu at (%.9g %.9g %.9g): kind %d side %d index %d edge %d-%d plane %d %d %d s %.6g\n", i, p.x, p.y, p.z, static_cast<int>(rec.kind), rec.side, rec.index, rec.u, rec.v, rec.plane[0], rec.plane[1], rec.plane[2], rec.s);
				if (rec.kind == MeshBooleanProvenance::Kind::Seam) {
					// Which triangles of the other mesh pass through the point, and how far it is from each one's plane and interior.
					const TriMesh& o = rec.side == 0 ? box : sph;
					for (size_t t = 0; t < o.triangles.size(); ++t) {
						const auto& tr = o.triangles[t];
						const Vec3 a0 = o.vertices[tr[0]], a1 = o.vertices[tr[1]], a2 = o.vertices[tr[2]];
						const Vec3 n = Normalized(Cross(a1 - a0, a2 - a0));
						const double off = Dot(p - a0, n);
						if (std::fabs(off) > 1e-7) continue;
						// Inside test by edge normals in the plane.
						double worst_side = -1e300;
						const Vec3 c[3] = {a0, a1, a2};
						for (int k = 0; k < 3; ++k) worst_side = std::max(worst_side, Dot(Cross(c[(k + 1) % 3] - c[k], p - c[k]), n) * -1.0);
						std::printf("      on the plane of triangle %zu (%d %d %d) by %.2e; %s (margin %.2e)\n", t, tr[0], tr[1], tr[2], off, worst_side <= 1e-12 ? "inside" : "outside", worst_side);
					}
				}
			}
			int without = 0;
			const double worst = MeshBooleanProvenanceCheck(sph, box, r, prov, &without);
			Check(worst <= 1e-13 && without == 0, Fmt((name + ": the records re-evaluate to the vertices (worst %.2e, %.0f without a formula)").c_str(), worst, without));
			// The seam records: the fraction recomputed from plain determinants against the boolean's exact one.
			int n_s = 0;
			double worst_s = 0.0;
			for (const auto& rec : prov.out) {
				if (rec.kind != MeshBooleanProvenance::Kind::Seam) continue;
				++n_s;
				const TriMesh& m = rec.side == 0 ? sph : box;
				const TriMesh& o = rec.side == 0 ? box : sph;
				auto det = [&](const Vec3& pa, const Vec3& pb, const Vec3& pc, const Vec3& pd) { return Dot(pa - pd, Cross(pb - pd, pc - pd)); };
				const double du = det(o.vertices[rec.plane[0]], o.vertices[rec.plane[1]], o.vertices[rec.plane[2]], m.vertices[rec.u]);
				const double dv = det(o.vertices[rec.plane[0]], o.vertices[rec.plane[1]], o.vertices[rec.plane[2]], m.vertices[rec.v]);
				worst_s = std::max(worst_s, std::fabs(du / (du - dv) - rec.s));
			}
			Check(n_s == prov.n_seam && worst_s <= 1e-9, Fmt((name + ": the seam fractions from plain determinants match the exact ones (%.0f seam points, worst %.2e)").c_str(), n_s, worst_s));
		} catch (const std::exception& e) {
			Check(false, name + ": exception: " + e.what());
		}
	}

	// ---- the chain rule against central differences ----
	for (MeshBooleanOp op : ops) {
		const std::string name = std::string("sphere+box ") + MeshBooleanOpName(op);
		try {
			MeshBooleanOptions plain;
			plain.seam_sliver_deg = 0.0;   // no sliver pass: the combinatorics are the cut's alone
			FdResult r = DifferenceCheck(sph, box, op, plain, dsph, dbox, h);
			Check(r.same_combinatorics, name + " (no sliver pass): the operands moved by +-h give the same triangles");
			if (r.same_combinatorics) {
				Check(r.max_error <= fd_tolerance * std::max(1.0, r.max_derivative) && r.n_unknown == 0,
					Fmt((name + " (no sliver pass): the derivative matches the central difference (worst %.2e, derivatives up to %.3g, %.0f without a formula)").c_str(), r.max_error, r.max_derivative, r.n_unknown));
			}
			// With the sliver pass (the default): the collapses rewrite indices
			// and never move a vertex, so the records stand -- as long as the
			// pass takes the same decisions for the moved operands.
			FdResult s = DifferenceCheck(sph, box, op, {}, dsph, dbox, h);
			if (s.same_combinatorics) {
				Check(s.max_error <= fd_tolerance * std::max(1.0, s.max_derivative) && s.n_unknown == 0,
					Fmt((name + " (sliver pass): the derivative matches the central difference (worst %.2e, derivatives up to %.3g)").c_str(), s.max_error, s.max_derivative));
			} else {
				std::printf("note: %s (sliver pass): the moved operands gave different triangles, so no comparison (the pass's angle decisions sit on a threshold)\n", name.c_str());
			}
		} catch (const std::exception& e) {
			Check(false, name + ": exception: " + e.what());
		}
	}

	// ---- a chain: (sphere + box) + cylinder ----
	try {
		TriMesh cyl = CylinderMesh(0.3, 3.0, 2e-3);
		cyl.Translate({0.37, 0.013, 0.017});
		const std::vector<Vec3> dcyl = CylinderMotion(cyl);
		MeshBooleanOptions plain;
		plain.seam_sliver_deg = 0.0;
		MeshBooleanProvenance p1, p2;
		TriMesh f1 = MeshBoolean(sph, box, MeshBooleanOp::Fuse, nullptr, plain, nullptr, &p1);
		TriMesh f2 = MeshBoolean(f1, cyl, MeshBooleanOp::Fuse, nullptr, plain, nullptr, &p2);
		std::printf("chain: %zu then %zu vertices; second step %d operand, %d seam, %d aliased\n", f1.vertices.size(), f2.vertices.size(), p2.n_operand, p2.n_seam, p2.n_aliased);
		int unknown1 = 0, unknown2 = 0;
		std::vector<Vec3> d1 = MeshBooleanDerivative(sph, box, p1, dsph, dbox, &unknown1);
		std::vector<Vec3> d2 = MeshBooleanDerivative(f1, cyl, p2, d1, dcyl, &unknown2);
		// Two steps: the floor's merge (see above) shows as a residual falling
		// with 1/h, a wrong formula as one that does not.
		double worst_at[2] = {0.0, 0.0}, largest = 0.0;
		bool same_at[2] = {false, false};
		const double steps[2] = {h, 5.0 * h};
		for (int k = 0; k < 2; ++k) {
			const double hk = steps[k];
			TriMesh f1p = MeshBoolean(Moved(sph, dsph, hk), Moved(box, dbox, hk), MeshBooleanOp::Fuse, nullptr, plain);
			TriMesh f2p = MeshBoolean(f1p, Moved(cyl, dcyl, hk), MeshBooleanOp::Fuse, nullptr, plain);
			TriMesh f1m = MeshBoolean(Moved(sph, dsph, -hk), Moved(box, dbox, -hk), MeshBooleanOp::Fuse, nullptr, plain);
			TriMesh f2m = MeshBoolean(f1m, Moved(cyl, dcyl, -hk), MeshBooleanOp::Fuse, nullptr, plain);
			const std::vector<int> mp = Correspond(f2, f2p, 20.0 * hk), mm = Correspond(f2, f2m, 20.0 * hk);
			same_at[k] = !mp.empty() && !mm.empty();
			if (!same_at[k]) continue;
			for (size_t i = 0; i < d2.size(); ++i) {
				const Vec3 fd = (f2p.vertices[mp[i]] - f2m.vertices[mm[i]]) / (2.0 * hk);
				worst_at[k] = std::max(worst_at[k], Length(fd - d2[i]));
				largest = std::max(largest, Length(d2[i]));
			}
		}
		Check(same_at[0] && same_at[1], "chain: the operands moved by +-h and +-5h give the same mesh (up to the vertex order) through both operations");
		if (same_at[0] && same_at[1]) {
			std::printf("chain: residual %.2e at h, %.2e at 5h (derivatives up to %.3g)\n", worst_at[0], worst_at[1], largest);
			Check(worst_at[1] <= fd_tolerance * std::max(1.0, largest) && worst_at[1] < worst_at[0] && unknown1 == 0 && unknown2 == 0,
				Fmt("chain: the composed derivative matches the central difference of the whole chain, the residual falling with the step (%.2e at 5h, %.2e at h)", worst_at[1], worst_at[0]));
		}
		int without = 0;
		const double worst_v = MeshBooleanProvenanceCheck(f1, cyl, f2, p2, &without);
		Check(worst_v <= 1e-13 && without == 0, Fmt("chain: the second step's records re-evaluate to its vertices (worst %.2e)", worst_v));
	} catch (const std::exception& e) {
		Check(false, std::string("chain: exception: ") + e.what());
	}

	// ---- refinement: points without a formula are declared ----
	try {
		MeshBooleanOptions refine;
		refine.refine_min_angle_deg = 15.0;
		refine.seam_sliver_deg = 0.0;
		MeshBooleanProvenance prov;
		TriMesh r = MeshBoolean(sph, box, MeshBooleanOp::Fuse, nullptr, refine, nullptr, &prov);
		std::printf("refined fuse: %zu vertices: %d operand, %d seam, %d midpoint, %d refined, %d lost\n", r.vertices.size(), prov.n_operand, prov.n_seam, prov.n_midpoint, prov.n_refined, prov.n_lost);
		int without = 0;
		const double worst = MeshBooleanProvenanceCheck(sph, box, r, prov, &without);
		Check(prov.n_refined + prov.n_midpoint > 0, "refined fuse: refinement made points (midpoints or interior points)");
		Check(without == prov.n_refined + prov.n_lost && worst <= 1e-13, Fmt("refined fuse: every point with a formula re-evaluates (worst %.2e); %.0f declared without one", worst, without));
		int unknown = 0;
		std::vector<Vec3> d = MeshBooleanDerivative(sph, box, prov, dsph, dbox, &unknown);
		Check(unknown == prov.n_refined + prov.n_lost && d.size() == r.vertices.size(), Fmt("refined fuse: the derivative declares the same %.0f points unknown", unknown));
	} catch (const std::exception& e) {
		Check(false, std::string("refined fuse: exception: ") + e.what());
	}

	std::printf("RESULT: %d passed, %d failed\n", g_passed, g_failed);
	return g_failed == 0 ? 0 : 1;
}
