// Checks the mesh boolean (mesh_boolean.hpp): fuse / common / cut of a
// sphere and a box (volumes consistent with inclusion-exclusion, results
// closed), disjoint bodies, mirrored halves welded along their shared cap,
// refused coplanar overlaps, and the P-38's airframe fused into one body.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "aerotelic/fuselage_model.hpp"
#include "aerotelic/mesh.hpp"
#include "aerotelic/mesh_boolean.hpp"
#include "aerotelic/project_yaml.hpp"
#include "aerotelic/sdf.hpp"
#include "aerotelic/wing_model.hpp"

using namespace aerotelic;
using namespace aerotelic::project_yaml;

namespace {

int g_failures = 0;
void Check(bool ok, const std::string& what) {
	std::printf("%s: %s\n", ok ? "ok  " : "FAIL", what.c_str());
	if (!ok) ++g_failures;
}
template <class F>
void Case(const char* name, F&& fn) {
	try { fn(); } catch (const std::exception& e) { Check(false, std::string(name) + ": exception: " + e.what()); }
}
std::string Fmt(const char* fmt, double a, double b = 0.0, double c = 0.0) {
	char buf[300];
	std::snprintf(buf, sizeof buf, fmt, a, b, c);
	return buf;
}

void Report(const char* label, const MeshBooleanStats& s, const TriMesh& r) {
	std::printf("%s: %d coincident pairs, %d pairs tested, %d intersecting, %d segments, %d triangles cut into %d pieces (%d refinement points, %d sub-edge splits, %d rounds), kept %d + %d; seam slivers %d -> %d (%d collapses, %d flips, %d refused, max move %.3g); volumes %.6g op %.6g -> %.6g; result %zu vertices %zu triangles; %.3f s\n",
		label, s.n_coincident_pairs, s.n_pairs_tested, s.n_pairs_intersecting, s.n_segments, s.n_triangles_cut, s.n_pieces, s.n_refine_points, s.n_refine_splits, s.n_refine_rounds, s.n_kept_a, s.n_kept_b, s.n_seam_slivers, s.n_seam_slivers_left, s.n_seam_collapses, s.n_seam_flips, s.n_seam_refused, s.max_seam_move, s.volume_a, s.volume_b, s.volume_result, r.vertices.size(), r.triangles.size(), s.seconds);
}

// The smallest angle (degrees) over a mesh's triangles, and how many are under 1 degree.
double MinAngle(const TriMesh& m, int* n_under_1) {
	double worst = 180.0;
	int n = 0;
	for (const auto& tr : m.triangles) {
		Vec3 p[3] = {m.vertices[tr[0]], m.vertices[tr[1]], m.vertices[tr[2]]};
		double a = 180.0;
		for (int k = 0; k < 3; ++k) {
			Vec3 e1 = p[(k + 1) % 3] - p[k], e2 = p[(k + 2) % 3] - p[k];
			double l1 = Length(e1), l2 = Length(e2);
			if (l1 == 0.0 || l2 == 0.0) { a = 0.0; break; }
			a = std::min(a, std::acos(std::max(-1.0, std::min(1.0, Dot(e1, e2) / (l1 * l2)))) * 180.0 / 3.14159265358979323846);
		}
		worst = std::min(worst, a);
		if (a < 1.0) ++n;
	}
	if (n_under_1) *n_under_1 = n;
	return worst;
}

// Rotation about an axis by an angle, as the row-major 3x3 TriMesh::Transform takes.
std::array<double, 9> Rotation(const std::array<double, 3>& axis, double deg) {
	Vec3 u = Normalized(Vec3(axis));
	double c = std::cos(deg * 3.14159265358979323846 / 180.0), s = std::sin(deg * 3.14159265358979323846 / 180.0), t = 1.0 - c;
	if (LengthSq(u) == 0.0 || deg == 0.0) return {1, 0, 0, 0, 1, 0, 0, 0, 1};
	return {t * u.x * u.x + c, t * u.x * u.y - s * u.z, t * u.x * u.z + s * u.y,
		t * u.x * u.y + s * u.z, t * u.y * u.y + c, t * u.y * u.z - s * u.x,
		t * u.x * u.z - s * u.y, t * u.y * u.z + s * u.x, t * u.z * u.z + c};
}

} // namespace

int main() {
	setvbuf(stdout, nullptr, _IONBF, 0);

	// ---- sphere and box, overlapping ----
	Case("sphere+box", [] {
		TriMesh sph = EllipsoidMesh(1.0, 1.0, 1.0, 2e-3);
		TriMesh box = BoxMesh(2.0, 1.0, 0.5);
		box.Translate({0.8, 0.1, 0.05});
		MeshBooleanStats sf, sc, su;
		TriMesh fuse = MeshBoolean(sph, box, MeshBooleanOp::Fuse, &sf);
		TriMesh common = MeshBoolean(sph, box, MeshBooleanOp::Common, &sc);
		TriMesh cut = MeshBoolean(sph, box, MeshBooleanOp::Cut, &su);
		Report("sphere+box fuse", sf, fuse);
		Report("sphere+box common", sc, common);
		Report("sphere+box cut", su, cut);
		Check(fuse.IsClosedManifold() && common.IsClosedManifold() && cut.IsClosedManifold(), "sphere+box: all three results are closed manifolds");
		double va = sph.SignedVolume(), vb = box.SignedVolume();
		Check(std::fabs(fuse.SignedVolume() + common.SignedVolume() - va - vb) <= 1e-9 * (va + vb), Fmt("sphere+box: fuse + common = a + b (%.9g vs %.9g)", fuse.SignedVolume() + common.SignedVolume(), va + vb));
		Check(std::fabs(cut.SignedVolume() + common.SignedVolume() - va) <= 1e-9 * va, Fmt("sphere+box: cut + common = a (%.9g vs %.9g)", cut.SignedVolume() + common.SignedVolume(), va));
		Check(common.SignedVolume() > 0.1 && common.SignedVolume() < vb, Fmt("sphere+box: common volume %.6g is a proper part of the box's %.6g", common.SignedVolume(), vb));
		Check(sf.n_pairs_intersecting > 0 && sf.n_segments == sf.n_pairs_intersecting, "sphere+box: one segment per intersecting pair");
		WriteStlAscii(fuse, "C:\\Users\\Matt\\devel_1\\aerotelic\\core\\build\\bool_sphere_box_fuse.stl", "fuse");
		WriteStlAscii(cut, "C:\\Users\\Matt\\devel_1\\aerotelic\\core\\build\\bool_sphere_box_cut.stl", "cut");
	});

	// ---- labels: which body's surface each face of the result is a piece of ----
	Case("labels", [] {
		TriMesh sph = EllipsoidMesh(1.0, 1.0, 1.0, 2e-3);
		TriMesh box = BoxMesh(2.0, 1.0, 0.5);
		box.Translate({0.8, 0.1, 0.05});
		const MeshSdf sdf_s(sph), sdf_b(box);
		auto centroid = [](const TriMesh& m, size_t t) { return (m.vertices[m.triangles[t][0]] + m.vertices[m.triangles[t][1]] + m.vertices[m.triangles[t][2]]) / 3.0; };
		auto area = [](const TriMesh& m, size_t t) { return 0.5 * Length(Cross(m.vertices[m.triangles[t][1]] - m.vertices[m.triangles[t][0]], m.vertices[m.triangles[t][2]] - m.vertices[m.triangles[t][0]])); };
		// A face labelled 0 lies on the sphere's own surface, one labelled 1 on
		// the box's (the seam pass moves a vertex by at most 1e-4 of the diagonal).
		double sphere_area_kept[3] = {0.0, 0.0, 0.0};
		const MeshBooleanOp ops[3] = {MeshBooleanOp::Fuse, MeshBooleanOp::Cut, MeshBooleanOp::Common};
		for (int i = 0; i < 3; ++i) {
			MeshBooleanLabels L;
			TriMesh r = MeshBoolean(sph, box, ops[i], nullptr, {}, &L);
			Check(L.out.size() == r.triangles.size(), Fmt(std::string(std::string("labels ") + MeshBooleanOpName(ops[i]) + ": one label per result triangle (%.0f of %.0f)").c_str(), (double)L.out.size(), (double)r.triangles.size()));
			int n0 = 0, n1 = 0, wrong = 0;
			for (size_t t = 0; t < r.triangles.size() && t < L.out.size(); ++t) {
				const Vec3 c = centroid(r, t);
				if (L.out[t] == 0) { ++n0; sphere_area_kept[i] += area(r, t); if (std::fabs(sdf_s.Distance(c)) > 3e-3) ++wrong; }
				else if (L.out[t] == 1) { ++n1; if (std::fabs(sdf_b.Distance(c)) > 1e-6) ++wrong; }
				else ++wrong;
			}
			Check(n0 > 0 && n1 > 0 && wrong == 0, Fmt(std::string(std::string("labels ") + MeshBooleanOpName(ops[i]) + ": %.0f faces of the sphere, %.0f of the box, every one on the surface its label names (%.0f wrong)").c_str(), n0, n1, wrong));
		}
		// The sphere's pieces outside the box (fuse) and inside it (common) tile the sphere.
		const double sphere_area = sph.SurfaceArea();
		Check(std::fabs(sphere_area_kept[0] + sphere_area_kept[2] - sphere_area) < 2e-3 * sphere_area,
			Fmt("labels: the sphere-labelled faces of fuse and common together have the sphere's area (%.6g + %.6g vs %.6g)", sphere_area_kept[0], sphere_area_kept[2], sphere_area));
		// The caller's own labels come through: 7 for the sphere's faces, 9 for the box's.
		std::vector<int> la(sph.triangles.size(), 7), lb(box.triangles.size(), 9);
		MeshBooleanLabels L;
		L.a = &la;
		L.b = &lb;
		TriMesh fuse = MeshBoolean(sph, box, MeshBooleanOp::Fuse, nullptr, {}, &L);
		int n7 = 0, n9 = 0, other = 0;
		for (int l : L.out) { if (l == 7) ++n7; else if (l == 9) ++n9; else ++other; }
		Check(L.out.size() == fuse.triangles.size() && n7 > 0 && n9 > 0 && other == 0, Fmt("labels: the caller's labels 7 and 9 come through unchanged (%.0f, %.0f, %.0f other)", n7, n9, other));
		// A fuse of the result with a third body carries the labels on: a
		// piece of a piece is still the sphere's or the box's.
		TriMesh cyl = CylinderMesh(0.3, 3.0, 2e-3);
		cyl.Translate({0.37, 0.013, 0.017});   // off the box's planes and the sphere's poles: a rim or a vertex on a face is a degenerate contact
		std::vector<int> lf = L.out;
		MeshBooleanLabels L2;
		L2.a = &lf;
		std::vector<int> lc(cyl.triangles.size(), 11);
		L2.b = &lc;
		TriMesh fuse2 = MeshBoolean(fuse, cyl, MeshBooleanOp::Fuse, nullptr, {}, &L2);
		int m7 = 0, m9 = 0, m11 = 0, mo = 0;
		for (int l : L2.out) { if (l == 7) ++m7; else if (l == 9) ++m9; else if (l == 11) ++m11; else ++mo; }
		Check(L2.out.size() == fuse2.triangles.size() && m7 > 0 && m9 > 0 && m11 > 0 && mo == 0, Fmt("labels: a chained fuse keeps the first result's labels and adds the third body's (%.0f, %.0f, %.0f)", m7, m9, m11));
	});

	// ---- disjoint ----
	Case("disjoint", [] {
		TriMesh sph = EllipsoidMesh(1.0, 1.0, 1.0, 2e-3);
		TriMesh box = BoxMesh(1.0, 1.0, 1.0);
		box.Translate({5.0, 0.0, 0.0});
		MeshBooleanStats s;
		TriMesh fuse = MeshBoolean(sph, box, MeshBooleanOp::Fuse, &s);
		Check(fuse.IsClosedManifold() && std::fabs(fuse.SignedVolume() - sph.SignedVolume() - box.SignedVolume()) <= 1e-9, "disjoint: fuse is both bodies");
		TriMesh common = MeshBoolean(sph, box, MeshBooleanOp::Common);
		Check(common.IsEmpty(), "disjoint: common is empty");
		TriMesh cut = MeshBoolean(sph, box, MeshBooleanOp::Cut);
		Check(cut.IsClosedManifold() && std::fabs(cut.SignedVolume() - sph.SignedVolume()) <= 1e-9, "disjoint: cut is the first body");
	});

	// ---- a body inside the other ----
	Case("nested", [] {
		TriMesh sph = EllipsoidMesh(1.0, 1.0, 1.0, 2e-3);
		TriMesh box = BoxMesh(0.5, 0.5, 0.5);
		MeshBooleanStats s;
		TriMesh fuse = MeshBoolean(sph, box, MeshBooleanOp::Fuse, &s);
		Check(std::fabs(fuse.SignedVolume() - sph.SignedVolume()) <= 1e-9 && s.n_pairs_intersecting == 0, "nested: fuse is the sphere");
		TriMesh common = MeshBoolean(sph, box, MeshBooleanOp::Common);
		Check(std::fabs(common.SignedVolume() - box.SignedVolume()) <= 1e-9, "nested: common is the box");
		TriMesh cut = MeshBoolean(sph, box, MeshBooleanOp::Cut);
		Check(cut.IsClosedManifold() && std::fabs(cut.SignedVolume() - (sph.SignedVolume() - box.SignedVolume())) <= 1e-9, "nested: cut is a hollow sphere (two shells)");
	});

	// ---- coplanar overlap refused ----
	Case("coplanar", [] {
		TriMesh a = BoxMesh(2.0, 1.0, 0.5);
		TriMesh b = BoxMesh(2.0, 1.0, 0.5);
		b.Translate({0.5, 0.0, 0.5}); // b's bottom face lies in a's top face plane, overlapping
		bool refused = false;
		try { MeshBoolean(a, b, MeshBooleanOp::Fuse); } catch (const MeshBooleanError& e) { refused = true; std::printf("coplanar: refused as expected: %s\n", e.what()); }
		Check(refused, "coplanar: two boxes sharing a face plane are refused");
		TriMesh c = BoxMesh(2.0, 1.0, 0.5);
		refused = false;
		try { MeshBoolean(a, c, MeshBooleanOp::Fuse); } catch (const MeshBooleanError& e) { refused = true; std::printf("coplanar: refused as expected: %s\n", e.what()); }
		Check(refused, "coplanar: two identical boxes are refused");
	});

	// ---- the other degenerate contacts (2026-12-07): a shared vertex off any
	// welded rim, and two bodies abutting along an edge in one plane ----
	Case("point and edge contacts", [] {
		// two boxes sharing exactly one corner: (1, 0.5, 0.25)
		TriMesh a = BoxMesh(2.0, 1.0, 0.5);
		TriMesh b = BoxMesh(2.0, 1.0, 0.5);
		b.Translate({2.0, 1.0, 0.5});
		bool refused = false;
		std::string what;
		try { MeshBoolean(a, b, MeshBooleanOp::Fuse); } catch (const MeshBooleanError& e) { refused = true; what = e.what(); std::printf("contacts: refused as expected: %s\n", e.what()); }
		Check(refused && what.find("coincides with a vertex") != std::string::npos, "contacts: two boxes sharing one corner vertex are refused as a vertex contact");
		// two boxes side by side whose faces x = 1 are coplanar and meet along
		// the line y = 0.5 over z in [-0.2, 0.2] -- an edge contact with no
		// shared vertex (b's edge is a sub-segment of a's)
		TriMesh c = BoxMesh(1.0, 1.0, 0.4);
		c.Translate({1.5, 1.0, 0.0});
		refused = false;
		what.clear();
		try { MeshBoolean(a, c, MeshBooleanOp::Fuse); } catch (const MeshBooleanError& e) { refused = true; what = e.what(); std::printf("contacts: refused as expected: %s\n", e.what()); }
		// which pair is tested first decides the wording: the coplanar x = 1
		// faces give the edge contact, the perpendicular faces meeting at b's
		// corner (1, 0.5, +-0.2) give a vertex on a face; both are the contact
		Check(refused && (what.find("touch along an edge") != std::string::npos || what.find("lies exactly on a face") != std::string::npos), "contacts: two boxes abutting along an edge in a common plane are refused as a contact");
		// moved clear of the contact, the same pair is an ordinary disjoint fuse
		TriMesh d = BoxMesh(1.0, 1.0, 0.4);
		d.Translate({1.5, 1.2, 0.0});
		MeshBooleanStats s;
		TriMesh fuse = MeshBoolean(a, d, MeshBooleanOp::Fuse, &s);
		Check(fuse.IsClosedManifold() && std::fabs(fuse.SignedVolume() - a.SignedVolume() - d.SignedVolume()) <= 1e-9 * a.SignedVolume(), "contacts: the same boxes a hair apart fuse as two disjoint bodies");
	});

	// ---- mirrored halves welded along the shared cap: the tailplane (no
	// dihedral, so its root cap lies in the symmetry plane) ----
	Case("mirror weld", [] {
		ProjectFile project = LoadProjectYaml("C:\\Users\\Matt\\devel_1\\WingDesigner\\projects\\p38.yaml");
		const ProjectEntity* ht = nullptr;
		for (auto& e : project.entities) if (e.name == "HT") ht = &e;
		Check(ht != nullptr, "mirror weld: HT found");
		if (!ht) return;
		TriMesh half = WingModel(*std::get_if<WingModelSpec>(&ht->model)).BuildMesh(2e-3);
		half.Transform(Rotation(ht->placement.rotation_axis, ht->placement.rotation_deg), Vec3(ht->placement.translation));
		TriMesh other = half;
		other.Mirror({0, 0, 0}, {0, 1, 0});
		MeshBooleanStats s;
		TriMesh whole = MeshBoolean(half, other, MeshBooleanOp::Fuse, &s);
		Report("mirror weld", s, whole);
		Check(s.n_coincident_pairs > 0, Fmt("mirror weld: the root caps were recognised as a shared wall (%.0f pairs)", (double)s.n_coincident_pairs));
		Check(whole.IsClosedManifold(), "mirror weld: the whole tailplane is a closed manifold");
		Check(std::fabs(whole.SignedVolume() - 2.0 * half.SignedVolume()) <= 1e-6 * half.SignedVolume(), Fmt("mirror weld: volume %.9g = twice the half's %.9g", whole.SignedVolume(), half.SignedVolume()));
	});

	// ---- mirrored halves that overshoot the plane: the wing (its section
	// frame follows the dihedral curve, so the root section is tilted and
	// crosses the symmetry plane by the thickness times the dihedral's
	// sine; every edge crossing the plane crosses its own mirror image
	// there exactly) ----
	Case("mirror overlap", [] {
		ProjectFile project = LoadProjectYaml("C:\\Users\\Matt\\devel_1\\WingDesigner\\projects\\p38.yaml");
		const WingModelSpec* ws = nullptr;
		for (auto& e : project.entities) if (e.name == "Wing") ws = std::get_if<WingModelSpec>(&e.model);
		Check(ws != nullptr, "mirror overlap: Wing found");
		if (!ws) return;
		TriMesh half = WingModel(*ws).BuildMesh(2e-3);
		half.Translate({3.1, 0.0, 0.1});
		TriMesh other = half;
		other.Mirror({0, 0, 0}, {0, 1, 0});
		MeshBooleanStats s;
		TriMesh whole = MeshBoolean(half, other, MeshBooleanOp::Fuse, &s);
		Report("mirror overlap", s, whole);
		Check(s.n_pairs_intersecting > 0, "mirror overlap: the halves intersect along the root");
		Check(whole.IsClosedManifold(), "mirror overlap: the whole wing is a closed manifold");
		double v2 = 2.0 * half.SignedVolume();
		Check(whole.SignedVolume() < v2 && whole.SignedVolume() > 0.99 * v2, Fmt("mirror overlap: volume %.9g is just under twice the half's (%.9g)", whole.SignedVolume(), v2));
	});

	// ---- the P-38 airframe: fuselage, wing, booms, tails, both halves ----
	Case("p38 airframe", [] {
		ProjectFile project = LoadProjectYaml("C:\\Users\\Matt\\devel_1\\WingDesigner\\projects\\p38.yaml");
		std::vector<std::pair<std::string, TriMesh>> bodies;
		for (const auto& e : project.entities) {
			TriMesh m;
			if (auto* w = std::get_if<WingModelSpec>(&e.model)) m = WingModel(*w).BuildMesh(2e-3);
			else if (auto* f = std::get_if<FuselageSpec>(&e.model)) m = FuselageModel(*f).BuildMeshes(2e-3)[0].mesh;
			else continue;
			m.Transform(Rotation(e.placement.rotation_axis, e.placement.rotation_deg), Vec3(e.placement.translation));
			bodies.push_back({e.name, m});
			if (e.mirror) {
				TriMesh mm = m;
				mm.Mirror({0, 0, 0}, {0, 1, 0});
				bodies.push_back({e.name + " (mirror)", mm});
			}
		}
		std::printf("p38 airframe: %zu bodies\n", bodies.size());
		TriMesh result = bodies[0].second;
		double sum = result.SignedVolume();
		auto t0 = std::chrono::steady_clock::now();
		for (size_t i = 1; i < bodies.size(); ++i) {
			MeshBooleanStats s;
			TriMesh next = MeshBoolean(result, bodies[i].second, MeshBooleanOp::Fuse, &s);
			Report(("  + " + bodies[i].first).c_str(), s, next);
			sum += bodies[i].second.SignedVolume();
			result = std::move(next);
		}
		double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
		int under_1 = 0;
		double min_angle = MinAngle(result, &under_1);
		std::printf("p38 airframe: fused volume %.6g (sum of bodies %.6g, so %.4g in overlaps), %zu triangles, min angle %.4g deg (%d under 1 deg), %.2f s\n", result.SignedVolume(), sum, sum - result.SignedVolume(), result.triangles.size(), min_angle, under_1, dt);
		Check(result.IsClosedManifold(), "p38 airframe: the fused airframe is a closed manifold");
		Check(result.SignedVolume() < sum && result.SignedVolume() > 0.5 * sum, "p38 airframe: fused volume is below the sum of the bodies and above half of it");
		WriteStlAscii(result, "C:\\Users\\Matt\\devel_1\\aerotelic\\core\\build\\bool_p38_airframe.stl", "p38");
		std::printf("p38 airframe: wrote core\\build\\bool_p38_airframe.stl\n");
	});

	std::printf("RESULT: %d failure(s)\n", g_failures);
	return g_failures == 0 ? 0 : 1;
}
