// Checks the OCCT-free loft triangulation (mesh.hpp) on every body model:
// the meshes are closed, consistently oriented manifolds, enclose the same
// volume as the OCCT solid the model lofts, and lie within the tolerance
// of the true surface at random (station, along-curve) samples.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>

#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>

#include "aerotelic/fuselage_model.hpp"
#include "aerotelic/lofted_nacelle_model.hpp"
#include "aerotelic/mesh.hpp"
#include "aerotelic/nacelle_model.hpp"
#include "aerotelic/primitive_model.hpp"
#include "aerotelic/propeller_model.hpp"
#include "aerotelic/sdf.hpp"
#include "aerotelic/wing_model.hpp"
#include "aerotelic/wing_panels.hpp"

using namespace aerotelic;

namespace {

int g_failures = 0;

void Check(bool ok, const std::string& what) {
	std::printf("%s: %s\n", ok ? "ok  " : "FAIL", what.c_str());
	if (!ok) ++g_failures;
}

// OCCT's own tessellation of the solid, as a welded closed mesh. (GProp's
// VolumeProperties is NOT used as the reference: on the ruled wing loft it
// reports 2.52 where both this tessellation and the integrated section
// areas give 2.95-3.05 -- its Gauss integration over the loft's faces is
// off, not the meshes.)
TriMesh OcctTessellation(const TopoDS_Shape& shape, double deflection) {
	BRepMesh_IncrementalMesh mesher(shape, deflection);
	TriMesh occt;
	for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
		TopoDS_Face face = TopoDS::Face(ex.Current());
		TopLoc_Location loc;
		Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
		if (tri.IsNull()) continue;
		int base = static_cast<int>(occt.vertices.size());
		for (int i = 1; i <= tri->NbNodes(); ++i) {
			gp_Pnt p = tri->Node(i).Transformed(loc.Transformation());
			occt.vertices.push_back({p.X(), p.Y(), p.Z()});
		}
		bool rev = face.Orientation() == TopAbs_REVERSED;
		for (int i = 1; i <= tri->NbTriangles(); ++i) {
			int a, b, c;
			tri->Triangle(i).Get(a, b, c);
			if (rev) std::swap(b, c);
			occt.triangles.push_back({base + a - 1, base + b - 1, base + c - 1});
		}
	}
	occt.WeldVertices(1e-7);
	occt.FlipIfInsideOut();
	return occt;
}

double OcctVolume(const TopoDS_Shape& shape) { return OcctTessellation(shape, 2e-4).SignedVolume(); }

// The volume of a wing straight from its definition: section areas (the
// user's airfoils blended linearly in airfoil coordinates between
// sections, as AirfoilAt does) integrated along the span -- independent of
// both OCCT and the mesh builder.
double IntegratedWingVolume(const WingModel& wing, double s_min = 0.0, double s_max = 1.0, int n = 4000) {
	std::vector<double> v(600);
	for (size_t j = 0; j < v.size(); ++j) v[j] = double(j) / (v.size() - 1);
	const auto& secs = wing.sections();
	auto blended = [&](double s) {
		size_t hi = 0;
		while (hi < secs.size() && secs[hi].s < s) ++hi;
		if (hi == 0) return secs[0].airfoil->nurbs_curve().Evaluate(v);
		if (hi >= secs.size()) return secs.back().airfoil->nurbs_curve().Evaluate(v);
		const WingSection& lo = secs[hi - 1];
		const WingSection& up = secs[hi];
		double w = (s - lo.s) / (up.s - lo.s);
		Mat a = lo.airfoil->nurbs_curve().Evaluate(v), b = up.airfoil->nurbs_curve().Evaluate(v);
		Mat pts(a.rows(), 2);
		for (int r = 0; r < a.rows(); ++r) {
			pts(r, 0) = (1 - w) * a(r, 0) + w * b(r, 0);
			pts(r, 1) = (1 - w) * a(r, 1) + w * b(r, 1);
		}
		return pts;
	};
	double total = 0.0, prev_area = 0.0;
	Vec3 prev_origin;
	for (int i = 0; i <= n; ++i) {
		double s = s_min + (s_max - s_min) * i / n;
		Mat xyz = wing.planform().AirfoilCoordsToXyz(s, blended(s));
		Vec3 nrm{0, 0, 0}, centroid{0, 0, 0};
		for (int r = 0; r < xyz.rows(); ++r) {
			int q = (r + 1) % xyz.rows();
			Vec3 p{xyz(r, 0), xyz(r, 1), xyz(r, 2)}, pq{xyz(q, 0), xyz(q, 1), xyz(q, 2)};
			nrm.x += (p.y - pq.y) * (p.z + pq.z);
			nrm.y += (p.z - pq.z) * (p.x + pq.x);
			nrm.z += (p.x - pq.x) * (p.y + pq.y);
			centroid += p;
		}
		centroid = centroid / xyz.rows();
		double area = 0.5 * Length(nrm);
		// The spanwise step is the section origin's displacement along the
		// section's normal (sweep and twist move it within the plane).
		if (i > 0) total += 0.5 * (area + prev_area) * std::fabs(Dot(centroid - prev_origin, Normalized(nrm)));
		prev_area = area;
		prev_origin = centroid;
	}
	return total;
}

std::vector<TopoDS_Shape> TopLevel(const TopoDS_Shape& shape) {
	std::vector<TopoDS_Shape> out;
	if (shape.ShapeType() == TopAbs_COMPOUND) {
		for (TopoDS_Iterator it(shape); it.More(); it.Next()) out.push_back(it.Value());
	} else {
		out.push_back(shape);
	}
	return out;
}

double Seconds(const std::chrono::steady_clock::time_point& t0) {
	return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

// Common checks for one body, against a reference volume.
void CheckBody(const std::string& label, const TriMesh& mesh, double ref_volume, double volume_rel_tol, const char* ref_label = "OCCT") {
	Check(!mesh.IsEmpty(), label + ": has triangles (" + std::to_string(mesh.triangles.size()) + ")");
	Check(mesh.IsClosedManifold(), label + ": closed manifold");
	double v = mesh.SignedVolume();
	Check(v > 0.0, label + ": outward-oriented (signed volume > 0)");
	double rel = std::fabs(v - ref_volume) / std::max(ref_volume, 1e-12);
	char buf[200];
	std::snprintf(buf, sizeof buf, "%s: volume %.6g vs %s %.6g (rel %.3g <= %.3g)", label.c_str(), v, ref_label, ref_volume, rel, volume_rel_tol);
	Check(rel <= volume_rel_tol, buf);
}
void CheckBody(const std::string& label, const TriMesh& mesh, const TopoDS_Shape& solid, double volume_rel_tol) {
	CheckBody(label, mesh, OcctVolume(solid), volume_rel_tol);
}

// Distance from random true surface points to the mesh.
void CheckSurfaceError(const std::string& label, const TriMesh& mesh, const LoftSource& src, double tol, int n = 300) {
	MeshSdf sdf(mesh);
	std::mt19937 rng(7);
	std::uniform_real_distribution<double> U(0.0, 1.0);
	double worst = 0.0;
	for (int i = 0; i < n; ++i) {
		double u = src.u_min + (src.u_max - src.u_min) * U(rng);
		double v = U(rng);
		Mat p = src.section(u, {v});
		worst = std::max(worst, sdf.ClosestPoint({p(0, 0), p(0, 1), p(0, 2)}).distance);
	}
	char buf[160];
	std::snprintf(buf, sizeof buf, "%s: random surface points within %.2g of the mesh (worst %.3g)", label.c_str(), 3.0 * tol, worst);
	Check(worst <= 3.0 * tol, buf);
}

} // namespace

int Run();

int main() {
	setvbuf(stdout, nullptr, _IONBF, 0);
	try {
		return Run();
	} catch (const std::exception& e) {
		std::printf("FAIL: exception: %s\nRESULT: 1 failure(s)\n", e.what());
		return 1;
	}
}

int Run() {
	const double tol = 1e-3;

	// ---- engine basics on an analytic cylinder ----
	{
		TriMesh cyl = CylinderMesh(1.0, 2.0, tol);
		Check(cyl.IsClosedManifold(), "cylinder: closed manifold");
		double v = cyl.SignedVolume();
		Check(std::fabs(v - 3.14159265358979 * 2.0) / (3.14159265358979 * 2.0) < 5e-3, "cylinder: volume within 0.5% of pi r^2 l");
		TriMesh box = BoxMesh(1.0, 2.0, 3.0);
		Check(box.IsClosedManifold() && std::fabs(box.SignedVolume() - 6.0) < 1e-12, "box: closed, volume 6");
		TriMesh sph = EllipsoidMesh(1.0, 1.0, 1.0, tol);
		Check(sph.IsClosedManifold(), "sphere: closed manifold");
		Check(std::fabs(sph.SignedVolume() - 4.18879020478639) / 4.18879020478639 < 5e-3, "sphere: volume within 0.5% of 4/3 pi r^3");
		TriMesh ell = EllipsoidMesh(2.0, 1.0, 0.5, tol);
		Check(ell.IsClosedManifold() && std::fabs(ell.SignedVolume() - 4.18879020478639) / 4.18879020478639 < 5e-3, "ellipsoid: closed, volume within 0.5%");
	}

	// ---- a knife-edge end: a section squeezed flat (zero width, some height) ----
	{
		// A body whose u = 0 section is a vertical line segment traced out
		// and back (every point on the way back coincides with one on the
		// way out), opening into a circle by u = 1: what a fuselage nose or
		// tail with zero half-width but z_top != z_bot produces. The flat
		// section can carry no cap; the mesh is closed only if the strip on
		// each side of it shares the edge.
		LoftSource src;
		src.section = [](double u, const std::vector<double>& v) {
			Mat out(static_cast<int>(v.size()), 3);
			for (size_t j = 0; j < v.size(); ++j) {
				double phi = 2.0 * 3.14159265358979323846 * v[j];
				out(static_cast<int>(j), 0) = 2.0 * u;
				out(static_cast<int>(j), 1) = u * std::sin(phi);
				out(static_cast<int>(j), 2) = std::cos(phi);
			}
			return out;
		};
		src.closed_curve = true;
		src.v_seeds = {0.0, 0.25, 0.5, 0.75};
		LoftOptions opt;
		opt.tolerance = tol;
		opt.min_v = 16;
		opt.apex_tolerance = 1e-9;
		TriMesh knife = TriangulateLoft(src, opt);
		Check(!knife.IsEmpty(), "knife-edge loft: has triangles");
		Check(knife.IsClosedManifold(), "knife-edge loft: closed manifold (the flat end's two sides share their edge)");
		Check(knife.SignedVolume() > 0.0, "knife-edge loft: outward");
		// The field's sign holds beyond the knife edge, where the pseudo-normal
		// of an open slit would have been one-sided.
		MeshSdf sdf(knife);
		bool signs_ok = true;
		for (double dy : {-1.5, -0.5, 0.5, 1.5})
			for (double dz : {-0.4, 0.0, 0.4})
				signs_ok = signs_ok && sdf.Distance({-0.3, dy, dz}) > 0.0;
		Check(signs_ok, "knife-edge loft: points beyond the knife edge are outside");
		Check(sdf.Distance({1.0, 0.0, 0.0}) < 0.0, "knife-edge loft: the axis is inside");
	}

	// ---- a chain with breaks: a cylinder whose middle third is notched ----
	{
		// Segment A: the unit circle, v the angle fraction. Segment B: the
		// same circle over three quarters of its angle on v in [0, 0.6] (so
		// the shared stretch is NOT the identity in parameter), closed by the
		// chord back to the start. The pockets at the two breaks are the
		// circular segment the chord cuts off.
		static constexpr double pi = 3.14159265358979323846; // static: the nested lambdas need no capture
		auto circle = [&](double x0, double x1) {
			LoftSource s;
			s.u_min = x0; s.u_max = x1;
			s.closed_curve = true;
			s.v_seeds = {0.25, 0.5, 0.75};
			s.section = [](double u, const std::vector<double>& v) {
				Mat out(static_cast<int>(v.size()), 3);
				for (size_t j = 0; j < v.size(); ++j) {
					double a = 2.0 * pi * v[j];
					out(static_cast<int>(j), 0) = u;
					out(static_cast<int>(j), 1) = std::cos(a);
					out(static_cast<int>(j), 2) = std::sin(a);
				}
				return out;
			};
			return s;
		};
		auto notched = [&](double x0, double x1) {
			LoftSource s;
			s.u_min = x0; s.u_max = x1;
			s.closed_curve = true;
			s.v_seeds = {0.6};
			s.section = [](double u, const std::vector<double>& v) {
				Mat out(static_cast<int>(v.size()), 3);
				for (size_t j = 0; j < v.size(); ++j) {
					double y, z;
					if (v[j] <= 0.6) {
						double a = 2.0 * pi * 0.75 * (v[j] / 0.6);
						y = std::cos(a); z = std::sin(a);
					} else {
						double f = (v[j] - 0.6) / 0.4; // chord from angle 1.5 pi (0, -1) back to angle 0 (1, 0)
						y = f; z = -(1.0 - f);
					}
					out(static_cast<int>(j), 0) = u;
					out(static_cast<int>(j), 1) = y;
					out(static_cast<int>(j), 2) = z;
				}
				return out;
			};
			return s;
		};
		LoftBreak a_to_notched;
		a_to_notched.va0 = 0.0; a_to_notched.va1 = 0.75; a_to_notched.vb0 = 0.0; a_to_notched.vb1 = 0.6;
		a_to_notched.a_to_b = [](double v) { return v * 0.8; };
		a_to_notched.b_to_a = [](double v) { return v / 0.8; };
		LoftBreak notched_to_a;
		notched_to_a.va0 = 0.0; notched_to_a.va1 = 0.6; notched_to_a.vb0 = 0.0; notched_to_a.vb1 = 0.75;
		notched_to_a.a_to_b = [](double v) { return v / 0.8; };
		notched_to_a.b_to_a = [](double v) { return v * 0.8; };
		LoftOptions opt;
		opt.tolerance = tol;
		opt.min_v = 16;
		TriMesh chain = TriangulateLoftChain({circle(0.0, 1.0), notched(1.0, 2.0), circle(2.0, 3.0)}, {a_to_notched, notched_to_a}, opt);
		Check(!chain.IsEmpty(), "chain: has triangles (" + std::to_string(chain.triangles.size()) + ")");
		Check(chain.IsClosedManifold(), "chain: closed manifold across two breaks (shared stretch welded, pockets capped)");
		double v = chain.SignedVolume();
		double segment_area = 0.5 * (1.5 * pi - std::sin(1.5 * pi)); // r = 1, angle 1.5 pi: the part the chord keeps
		double expect = 2.0 * pi + segment_area;
		char buf[160];
		std::snprintf(buf, sizeof buf, "chain: volume %.5f vs two cylinders plus the notched third %.5f", v, expect);
		Check(v > 0.0 && std::fabs(v - expect) / expect < 5e-3, buf);
		// A one-segment chain is just the loft.
		TriMesh single = TriangulateLoftChain({circle(0.0, 2.0)}, {}, opt);
		Check(single.IsClosedManifold() && std::fabs(single.SignedVolume() - 2.0 * pi) / (2.0 * pi) < 5e-3, "chain: one segment is a plain capped loft");
	}

	// ---- wing ----
	{
		PlanformSpec ps;
		WingModel wing(ps, "Wing");
		wing.AddSection(Airfoil::Naca4("2412"), 0.0);
		wing.AddSection(Airfoil::Naca4("0010"), 1.0);
		auto t0 = std::chrono::steady_clock::now();
		std::vector<NamedMesh> meshes = wing.BuildMeshes(tol);
		double t_mesh = Seconds(t0);
		t0 = std::chrono::steady_clock::now();
		TopoDS_Shape solid = wing.BuildSolid();
		double t_occt = Seconds(t0);
		std::printf("wing: mesh %.3f s, OCCT loft %.3f s\n", t_mesh, t_occt);
		Check(meshes.size() == 1 && meshes[0].name == "Main", "wing: one body named Main");
		// The reference is the wing's own definition; OCCT's ruled loft pairs
		// the section curves up by its own (arc-length) reparametrisation and
		// comes out a few percent larger, so it is only a loose cross-check.
		CheckBody("wing", meshes[0].mesh, IntegratedWingVolume(wing), 5e-3, "integrated sections");
		CheckBody("wing", meshes[0].mesh, solid, 5e-2);
		LoftSource src;
		src.closed_curve = false;
		src.section = [&](double s, const std::vector<double>& v) {
			// The mesh builder's own section map, reproduced from the public API.
			const auto& secs = wing.sections();
			std::shared_ptr<Airfoil> af = s <= 0.5 ? secs[0].airfoil : secs[1].airfoil;
			// At the ends the section is exactly the user's airfoil; sample there.
			double ss = s <= 0.5 ? 0.0 : 1.0;
			return wing.planform().AirfoilCoordsToXyz(ss, af->nurbs_curve().Evaluate(v));
		};
		CheckSurfaceError("wing (end sections)", meshes[0].mesh, src, tol);

		// A tapered, swept, twisted and dihedral wing (non-linear spanwise laws).
		PlanformSpec ps2;
		ps2.type = "standard";
		ps2.sweep_angle = 30.0;
		ps2.twist_curve = LinearCurveSpec(2.0, -3.0);
		ps2.dihedral_curve.degree = 2;
		ps2.dihedral_curve.poles = Mat::FromRows({{0.0, 0.0}, {0.5, 0.05}, {1.0, 0.25}});
		WingModel wing2(ps2, "Wing2");
		wing2.AddSection(Airfoil::Naca4("4415"), 0.0);
		wing2.AddSection(Airfoil::Naca4("2412"), 0.5);
		wing2.AddSection(Airfoil::Naca4("0008"), 1.0);
		std::vector<NamedMesh> m2 = wing2.BuildMeshes(tol);
		CheckBody("curved wing", m2[0].mesh, IntegratedWingVolume(wing2), 1e-2, "integrated sections");
		CheckBody("curved wing", m2[0].mesh, wing2.BuildSolid(), 5e-2);
	}

	// ---- fuselage ----
	{
		FuselageSpec fs;
		FuselageModel fus(fs);
		auto t0 = std::chrono::steady_clock::now();
		std::vector<NamedMesh> meshes = fus.BuildMeshes(tol);
		double t_mesh = Seconds(t0);
		t0 = std::chrono::steady_clock::now();
		TopoDS_Shape solid = fus.BuildSolid();
		std::printf("fuselage: mesh %.3f s, OCCT loft %.3f s\n", t_mesh, Seconds(t0));
		// OCCT lofts smoothly through the stations and opens the apexes to
		// 1 mm, so the volumes differ slightly by construction.
		CheckBody("fuselage", meshes[0].mesh, solid, 1.5e-2);
		LoftSource src;
		src.section = [&](double x, const std::vector<double>& v) {
			auto p = fus.SectionParams(x);
			Mat out(static_cast<int>(v.size()), 3);
			for (size_t j = 0; j < v.size(); ++j) {
				auto yz = ConicCrossSectionPoint(p[0], p[1], p[2], p[3], p[4], v[j]);
				out(static_cast<int>(j), 0) = x * fus.length;
				out(static_cast<int>(j), 1) = yz[0];
				out(static_cast<int>(j), 2) = yz[1];
			}
			return out;
		};
		CheckSurfaceError("fuselage", meshes[0].mesh, src, tol);
	}

	// ---- nacelle (tensor-product skins) ----
	{
		NacelleSpec ns;
		NacelleModel nac(ns);
		auto t0 = std::chrono::steady_clock::now();
		std::vector<NamedMesh> meshes = nac.BuildMeshes(tol);
		double t_mesh = Seconds(t0);
		t0 = std::chrono::steady_clock::now();
		TopoDS_Shape solid = nac.BuildSolid();
		std::printf("nacelle: mesh %.3f s, OCCT %.3f s\n", t_mesh, Seconds(t0));
		CheckBody("nacelle", meshes[0].mesh, solid, 5e-3);
		NacelleSpec ns2;
		ns2.chevron_count = 6;
		NacelleModel nac2(ns2);
		Check(nac2.BuildMeshes(tol).empty(), "nacelle with chevrons: no mesh builder (falls back to OCCT)");
	}

	// ---- lofted nacelle ----
	{
		LoftedNacelleSpec ls;
		LoftedNacelleModel lof(ls);
		auto t0 = std::chrono::steady_clock::now();
		std::vector<NamedMesh> meshes = lof.BuildMeshes(tol);
		double t_mesh = Seconds(t0);
		t0 = std::chrono::steady_clock::now();
		TopoDS_Shape solid = lof.BuildSolid();
		std::printf("lofted nacelle: mesh %.3f s, OCCT %.3f s\n", t_mesh, Seconds(t0));
		CheckBody("lofted nacelle", meshes[0].mesh, solid, 1.5e-2);

		// Two guide rings and a non-zero wall at both ends (real rims).
		LoftedNacelleSpec ls2;
		ls2.outer_curve.poles = Mat::FromRows({{0.00, 0.05}, {0.04, 0.22}, {0.55, 0.20}, {1.00, 0.04}});
		ls2.inner_curve.poles = Mat::FromRows({{0.00, -0.05}, {0.04, -0.14}, {0.55, -0.10}, {1.00, -0.04}});
		GuideSectionSpec gs;
		gs.station = 1.0;
		gs.curve = DefaultSectionCurveSpec(0.9);
		ls2.sections.push_back(gs);
		LoftedNacelleModel lof2(ls2);
		std::vector<NamedMesh> m2 = lof2.BuildMeshes(tol);
		CheckBody("lofted nacelle with rims", m2[0].mesh, lof2.BuildSolid(), 1.5e-2);
	}

	// ---- propeller ----
	{
		PropellerSpec sp;
		sp.blade_count = 3;
		PropellerModel prop(sp);
		auto t0 = std::chrono::steady_clock::now();
		// A finer tolerance: 1 mm on a 10 cm blade chord cuts visible corners.
		std::vector<NamedMesh> meshes = prop.BuildMeshes(2e-4);
		double t_mesh = Seconds(t0);
		t0 = std::chrono::steady_clock::now();
		TopoDS_Shape solid = prop.BuildSolid();
		std::printf("propeller: mesh %.3f s, OCCT %.3f s\n", t_mesh, Seconds(t0));
		std::vector<TopoDS_Shape> parts = TopLevel(solid);
		Check(meshes.size() == 4 && parts.size() == 4, "propeller: spinner + 3 blades in both builders");
		Check(meshes[0].name == "Spinner" && meshes[1].name == "Blade 1" && meshes[3].name == "Blade 3", "propeller: body names");
		CheckBody("propeller Spinner", meshes[0].mesh, parts[0], 2e-2);
		// Blades: against the blade WingModel's own definition over the
		// trimmed span (OCCT's loft differs as for the wing above).
		double blade_ref = IntegratedWingVolume(prop.blade(), prop.hub_radius, 1.0);
		for (size_t i = 1; i < meshes.size(); ++i) {
			CheckBody("propeller " + meshes[i].name, meshes[i].mesh, blade_ref, 1.5e-2, "integrated sections");
		}
		CheckBody("propeller Blade 1", meshes[1].mesh, parts[1], 5e-2);
		// Blades land on top of OCCT's placed blades (same turn and placement).
		Box3 bm = meshes[1].mesh.Bounds();
		GProp_GProps props;
		BRepGProp::VolumeProperties(parts[1], props);
		gp_Pnt c = props.CentreOfMass();
		Check(c.X() > bm.min.x - 1e-3 && c.X() < bm.max.x + 1e-3 && c.Y() > bm.min.y - 1e-3 && c.Y() < bm.max.y + 1e-3 &&
			c.Z() > bm.min.z - 1e-3 && c.Z() < bm.max.z + 1e-3, "propeller: OCCT blade 1 centroid inside mesh blade 1 bounds");
	}

	// ---- primitives ----
	{
		PrimitiveModel sphere;
		sphere.shape = PrimitiveShape::Sphere;
		sphere.radius = 1.5;
		sphere.stretch = {1.0, 0.5, 2.0};
		CheckBody("ellipsoid primitive", sphere.BuildMeshes(tol)[0].mesh, sphere.BuildSolid(), 5e-3);
		PrimitiveModel cyl;
		cyl.shape = PrimitiveShape::Cylinder;
		cyl.cyl_radius = 0.7;
		cyl.cyl_length = 3.0;
		CheckBody("cylinder primitive", cyl.BuildMeshes(tol)[0].mesh, cyl.BuildSolid(), 5e-3);
		PrimitiveModel box;
		box.shape = PrimitiveShape::Box;
		box.size = {1.0, 2.0, 0.5};
		CheckBody("box primitive", box.BuildMeshes(tol)[0].mesh, box.BuildSolid(), 1e-9);
		// The body of revolution (2026-11-28): the default ogive at L = 3,
		// mesh against OCCT's revolved solid, Volume() against the mesh,
		// extents L by the profile's diameter, centred on the origin.
		PrimitiveModel rev;
		rev.shape = PrimitiveShape::Revolution;
		rev.rev_length = 3.0;
		TriMesh rm = rev.BuildMeshes(tol)[0].mesh;
		CheckBody("revolution primitive", rm, rev.BuildSolid(), 5e-3);
		Check(std::fabs(rm.SignedVolume() / rev.Volume() - 1.0) < 5e-3, "revolution primitive: Volume() (pi int r^2 dx) agrees with the mesh within 0.5%");
		{
			const std::array<double, 3> ext = rev.Extents();
			Box3 b = rm.Bounds();
			Check(std::fabs(ext[0] - 3.0) < 1e-12 && std::fabs(ext[1] - 2.0 * 0.125 * 3.0) < 2e-2 && std::fabs(ext[1] - ext[2]) < 1e-12,
				"revolution primitive: extents L x 2 r_max x 2 r_max with r_max/L 0.125 (the default's fineness ratio 4)");
			Check(std::fabs(b.min.x + 1.5) < 1e-9 && std::fabs(b.max.x - 1.5) < 1e-9 && std::fabs(b.max.y + b.min.y) < 1e-9, "revolution primitive: built centred on the origin, x from -L/2 to L/2");
		}
		// A degree-1 profile up, across and down is a cylinder: exact volume
		// and area, within the polygon's faceting for the mesh.
		constexpr double kPi = 3.14159265358979323846;
		PrimitiveModel drum;
		drum.shape = PrimitiveShape::Revolution;
		drum.rev_length = 2.0;
		NurbsSpec rect;
		rect.degree = 1;
		rect.poles = Mat::FromRows({{0.0, 0.0}, {0.0, 0.25}, {1.0, 0.25}, {1.0, 0.0}});
		drum.SetRevolutionCurve(rect);
		Check(std::fabs(drum.Volume() - kPi * 0.5 * 0.5 * 2.0) < 1e-9, "revolution primitive: a rectangular profile has the cylinder's volume pi r^2 L");
		Check(std::fabs(drum.SurfaceArea() - 2.0 * kPi * 0.5 * (0.5 + 2.0)) < 1e-9, "revolution primitive: ... and the cylinder's area 2 pi r (r + L)");
		Check(std::fabs(drum.BuildMeshes(tol)[0].mesh.SignedVolume() / drum.Volume() - 1.0) < 2e-2, "revolution primitive: the drum's mesh volume within the faceting");
		// The copy keeps its own profile; the end poles are held at x/L 0 and
		// 1 with their radii kept (an end off the axis gets a flat disc).
		PrimitiveModel copy = drum;
		NurbsSpec loose = rect;
		loose.poles(0, 0) = -0.2; loose.poles(0, 1) = 0.3;
		loose.poles(3, 0) = 0.7; loose.poles(3, 1) = -0.1;
		copy.SetRevolutionCurve(loose);
		const Mat held = copy.rev_curve().poles();
		Check(held(0, 0) == 0.0 && held(0, 1) == 0.3 && held(3, 0) == 1.0 && held(3, 1) == 0.0, "revolution primitive: the end poles are held at x/L 0 and 1, their radii kept (a negative one clamped to the axis)");
		Check(drum.rev_curve().poles()(0, 1) == 0.0 && std::fabs(drum.Volume() - kPi * 0.5 * 0.5 * 2.0) < 1e-9, "revolution primitive: a copy's profile is its own (the original unchanged)");
		// Both ends off the axis: a straight two-pole profile at r/L 0.2 is a
		// cylinder r 0.4 x L 2 with two flat discs -- exact volume and area,
		// the mesh closed with the discs (volume within the faceting), the
		// OCCT solid the same.
		PrimitiveModel tube;
		tube.shape = PrimitiveShape::Revolution;
		tube.rev_length = 2.0;
		NurbsSpec straight;
		straight.degree = 1;
		straight.poles = Mat::FromRows({{0.0, 0.2}, {1.0, 0.2}});
		tube.SetRevolutionCurve(straight);
		Check(std::fabs(tube.Volume() - kPi * 0.4 * 0.4 * 2.0) < 1e-9, "revolution primitive: open-ended profile -- the cylinder's volume pi r^2 L");
		Check(std::fabs(tube.SurfaceArea() - (2.0 * kPi * 0.4 * 2.0 + 2.0 * kPi * 0.4 * 0.4)) < 1e-9, "revolution primitive: open-ended profile -- the side plus two discs");
		TriMesh tm = tube.BuildMeshes(tol)[0].mesh;
		CheckBody("revolution primitive, open ends", tm, tube.BuildSolid(), 2e-2);
		Check(std::fabs(tm.SignedVolume() / tube.Volume() - 1.0) < 2e-2, "revolution primitive: the open-ended mesh is capped (volume within the faceting)");
		// A profile that reaches the axis between its ends (a degree-1 run
		// along r = 0; a pole below the axis is clamped to it on the way in).
		bool threw = false;
		PrimitiveModel bad = drum;
		NurbsSpec dip = rect;
		dip.poles = Mat::FromRows({{0.0, 0.0}, {0.3, 0.25}, {0.45, -0.1}, {0.55, 0.0}, {0.7, 0.25}, {1.0, 0.0}});
		bad.SetRevolutionCurve(dip);
		try { bad.Validate(); } catch (const std::invalid_argument&) { threw = true; }
		Check(threw, "revolution primitive: a profile touching the axis between its ends is refused");
	}

	// ---- the entity's grid (MeshSpec, the Mesh tab) ----
	{
		// A box: automatic cells are about the shortest side; set cells are
		// taken as given; every face a grid of quads, closed, volume exact.
		PrimitiveModel box;
		box.shape = PrimitiveShape::Box;
		box.size = {1.0, 10.0, 1.0};
		TriMesh m = box.BuildMeshes(tol)[0].mesh;
		Check(m.triangles.size() == 2 * 2 * (1 * 10 + 10 * 1 + 1 * 1) && m.vertices.size() == 2 * 2 * 11 + 0, "box grid: automatic cells are 1 x 10 x 1 on a 1 x 10 x 1 bar (84 triangles), not the 12-triangle box");
		box.mesh.cells = {2, 20, 2};
		m = box.BuildMeshes(tol)[0].mesh;
		Check(m.triangles.size() == 2 * 2 * (2 * 20 + 20 * 2 + 2 * 2) && m.IsClosedManifold() && std::fabs(m.SignedVolume() - 10.0) < 1e-9,
			"box grid: 2 x 20 x 2 cells is 336 triangles, closed and outward, the volume exact");

		// A cylinder: points round, cells along, rings on the caps.
		PrimitiveModel cyl;
		cyl.shape = PrimitiveShape::Cylinder;
		cyl.cyl_radius = 0.5;
		cyl.cyl_length = 4.0;
		cyl.mesh.around = 24;
		cyl.mesh.stations = 8;
		cyl.mesh.cap_rings = 3;
		m = cyl.BuildMeshes(tol)[0].mesh;
		Check(m.triangles.size() == 2 * 8 * 24 + 2 * (2 * 2 * 24 + 24) && m.IsClosedManifold() && m.SignedVolume() > 0.0,
			"cylinder grid: 24 round x 8 along, 3 cap rings: 624 triangles, closed and outward");
		const double polygon = 0.5 * 24 * 0.5 * 0.5 * std::sin(2.0 * 3.14159265358979323846 / 24);
		Check(std::fabs(m.SignedVolume() - polygon * 4.0) < 1e-9, "cylinder grid: the volume is the 24-gon's area times the length");
		// Automatic counts follow the tolerance (finer tolerance, more points).
		PrimitiveModel cyl2 = cyl;
		cyl2.mesh = MeshSpec{};
		const size_t coarse = cyl2.BuildMeshes(5e-3)[0].mesh.triangles.size();
		const size_t fine = cyl2.BuildMeshes(5e-4)[0].mesh.triangles.size();
		Check(fine > coarse && coarse > 100, "cylinder grid: automatic counts refine with the tolerance");

		// A loft with the refinement off: its vertices are exactly the panel
		// method's network corners for the same counts -- one grid.
		PrimitiveModel sph;
		sph.shape = PrimitiveShape::Sphere;
		sph.radius = 1.0;
		sph.stretch = {1.0, 0.7, 1.3};
		sph.mesh.stations = 9;
		sph.mesh.around = 16;
		sph.mesh.refine = false;
		TriMesh sm = sph.BuildMeshes(tol)[0].mesh;
		// 9 uniform intervals plus the seed at u = 0.5: 11 stations, the two
		// poles apexes; 16 points round.
		Check(sm.vertices.size() == 9 * 16 + 2 && sm.triangles.size() == 8 * 16 * 2 + 2 * 16 && sm.IsClosedManifold(),
			"structured loft: 11 stations x 16 points, the poles apexes, 288 triangles, closed");
		panel::BodyPaneling bp;
		bp.along = 9;
		bp.around = 16;
		panel::Network net = panel::LoftNetwork(sph.BuildLofts()[0], "sphere", bp, Vec3{1.0, 0.0, 0.0});
		int missing = 0;
		for (const Vec3& c : net.corners) {
			bool found = false;
			for (const Vec3& v : sm.vertices) if (DistanceSq(v, c) <= 1e-18) { found = true; break; }
			if (!found) ++missing;
		}
		Check(net.rows == 11 && net.cols == 17 && missing == 0, "structured loft: every corner of the panel method's network is a vertex of the triangulation");
		// With the refinement on, the grid is still the start: no fewer
		// stations or points than the structured one.
		sph.mesh.refine = true;
		TriMesh refined = sph.BuildMeshes(tol)[0].mesh;
		Check(refined.vertices.size() >= sm.vertices.size(), "structured loft: refinement only adds to the grid");
	}

	std::printf("RESULT: %d failure(s)\n", g_failures);
	return g_failures == 0 ? 0 : 1;
}
