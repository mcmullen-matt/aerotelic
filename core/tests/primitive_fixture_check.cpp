// Cross-checks the C++ PrimitiveModel port's pure-math side (volume,
// surface_area, extents) against core/primitive_model.py (see
// tools/generate_primitive_fixtures.py). build_solid() is OCCT-only on
// both sides, so instead of a Python cross-check it's smoke-tested here
// directly: build the solid, measure its own bounding box, and check that
// against Extents() -- an internal consistency property, not a port of
// anything Python computes.

#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>

#include "aerotelic/primitive_model.hpp"
#include "token_reader.hpp"

using namespace aerotelic;

namespace {

int g_pass = 0, g_fail = 0;

void Check(bool cond, const std::string& msg) {
	if (cond) { g_pass++; return; }
	g_fail++;
	std::cout << "FAIL: " << msg << "\n";
}

void CheckClose(double a, double b, double tol, const std::string& msg) {
	Check(std::abs(a - b) <= tol, msg + " (" + std::to_string(a) + " vs " + std::to_string(b) + ")");
}

void RunCase(TokenReader& r, const std::string& name) {
	PrimitiveModel p;
	double volume_ref = 0, area_ref = 0;
	std::array<double, 3> extents_ref{};

	for (;;) {
		std::string tok = r.NextTok();
		if (tok == "END") break;
		else if (tok == "SHAPE") p.shape = ParseShape(r.NextTok());
		else if (tok == "RADIUS") p.radius = r.NextDouble();
		else if (tok == "STRETCH") { auto v = r.NextDoubles(3); p.stretch = {v[0], v[1], v[2]}; }
		else if (tok == "SIZE") { auto v = r.NextDoubles(3); p.size = {v[0], v[1], v[2]}; }
		else if (tok == "CYL_RADIUS") p.cyl_radius = r.NextDouble();
		else if (tok == "CYL_LENGTH") p.cyl_length = r.NextDouble();
		else if (tok == "VOLUME") volume_ref = r.NextDouble();
		else if (tok == "SURFACE_AREA") area_ref = r.NextDouble();
		else if (tok == "EXTENTS") { auto v = r.NextDoubles(3); extents_ref = {v[0], v[1], v[2]}; }
		else throw std::runtime_error("unknown field '" + tok + "' in case " + name);
	}

	CheckClose(p.Volume(), volume_ref, 1e-9, name + " volume");
	CheckClose(p.SurfaceArea(), area_ref, 1e-6, name + " surface_area"); // ellipsoid is a 64x128-pt quadrature, not exact
	auto ext = p.Extents();
	for (int i = 0; i < 3; ++i) CheckClose(ext[i], extents_ref[i], 1e-9, name + " extents[" + std::to_string(i) + "]");

	// build_solid() smoke test: the built shape's own bounding box should
	// match Extents() -- both sides of this check live entirely in C++/OCCT,
	// so it's a self-consistency check, not a Python cross-check.
	TopoDS_Shape solid = p.BuildSolid();
	Bnd_Box box;
	// Add() computes a loose, pole-based bound for a non-analytic surface --
	// which is what a GTransformed sphere becomes -- rather than the true
	// geometric extent; AddOptimal() is the tight version. (True sphere, box
	// and cylinder are exact analytic/polygonal shapes either way gives the
	// same answer; only the ellipsoid case actually exercises the difference.)
	BRepBndLib::AddOptimal(solid, box);
	double xmin, ymin, zmin, xmax, ymax, zmax;
	box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
	double tol = p.shape == PrimitiveShape::Sphere ? 1e-3 : 1e-6; // sphere tessellation has bbox slack
	CheckClose(xmax - xmin, ext[0], tol * std::max(1.0, ext[0]), name + " build_solid bbox X");
	CheckClose(ymax - ymin, ext[1], tol * std::max(1.0, ext[1]), name + " build_solid bbox Y");
	CheckClose(zmax - zmin, ext[2], tol * std::max(1.0, ext[2]), name + " build_solid bbox Z");
	CheckClose(xmin + xmax, 0.0, 1e-6, name + " build_solid centred on origin (X)");
	CheckClose(ymin + ymax, 0.0, 1e-6, name + " build_solid centred on origin (Y)");
	CheckClose(zmin + zmax, 0.0, 1e-6, name + " build_solid centred on origin (Z)");
}

void CheckValidateRejectsNonPositive() {
	PrimitiveModel p;
	p.shape = PrimitiveShape::Sphere;
	p.radius = 0.0;
	bool threw = false;
	try { p.Validate(); } catch (const std::invalid_argument&) { threw = true; }
	Check(threw, "Validate rejects zero sphere radius");

	PrimitiveModel b;
	b.shape = PrimitiveShape::Box;
	b.size = {1.0, -1.0, 1.0};
	threw = false;
	try { b.Validate(); } catch (const std::invalid_argument&) { threw = true; }
	Check(threw, "Validate rejects negative box size");
}

// Every primitive's mesh carries surface parameters for anchoring
// (2026-12-08): u the fraction along x in [0, 1], v the angle round x as a
// fraction of a turn in [0, 1) or NaN on the axis; the plan builds no layers.
void CheckAnchorParameters() {
	struct Case { const char* name; PrimitiveModel p; };
	std::vector<Case> cases;
	{ PrimitiveModel p; p.shape = PrimitiveShape::Sphere; p.radius = 0.5; p.stretch = {2.0, 1.0, 1.0}; cases.push_back({"ellipsoid", p}); }
	// even cell counts, so the box's +y and +z faces have a vertex on their centreline for the reading check below
	{ PrimitiveModel p; p.shape = PrimitiveShape::Box; p.size = {2.0, 1.0, 0.5}; p.mesh.cells = {4, 2, 2}; cases.push_back({"box", p}); }
	{ PrimitiveModel p; p.shape = PrimitiveShape::Cylinder; p.cyl_radius = 0.3; p.cyl_length = 2.0; cases.push_back({"cylinder", p}); }
	{ PrimitiveModel p; p.shape = PrimitiveShape::Revolution; p.rev_length = 1.5; cases.push_back({"revolution", p}); }
	for (Case& c : cases) {
		const std::vector<NamedMesh> meshes = c.p.BuildMeshes(2e-3);
		Check(meshes.size() == 1, std::string(c.name) + ": one body");
		const std::vector<BodyStructurePlan>& plans = c.p.LastStructurePlans();
		Check(plans.size() == 1 && plans[0].body == "Main" && plans[0].IsEmpty(), std::string(c.name) + ": one plan for Main with no layers");
		if (plans.size() != 1 || meshes.size() != 1) continue;
		const BodyStructurePlan& plan = plans[0];
		const TriMesh& m = meshes[0].mesh;
		Check(plan.HasParameters() && plan.vertex_u.size() == m.vertices.size() && plan.vertex_v.size() == m.vertices.size(), std::string(c.name) + ": parameters at every vertex");
		bool u_ok = true, v_ok = true;
		int on_axis = 0;
		double u_lo = 1e300, u_hi = -1e300;
		for (size_t i = 0; i < m.vertices.size(); ++i) {
			const double u = plan.vertex_u[i], v = plan.vertex_v[i];
			u_ok = u_ok && u >= -1e-12 && u <= 1.0 + 1e-12;
			u_lo = std::min(u_lo, u); u_hi = std::max(u_hi, u);
			if (std::isnan(v)) { ++on_axis; continue; }
			v_ok = v_ok && v >= 0.0 && v < 1.0;
		}
		Check(u_ok && std::abs(u_lo) < 1e-9 && std::abs(u_hi - 1.0) < 1e-9, std::string(c.name) + ": u spans [0, 1] along x");
		Check(v_ok, std::string(c.name) + ": v in [0, 1) off the axis");
		Check(on_axis < static_cast<int>(m.vertices.size()) / 10, std::string(c.name) + ": only a few vertices on the axis (" + std::to_string(on_axis) + ")");
		// the reading: +y is v = 0, +z is v = 0.25 -- at the vertex nearest each direction at mid-length
		double best_y = 1e300, best_z = 1e300; size_t iy = 0, iz = 0;
		for (size_t i = 0; i < m.vertices.size(); ++i) {
			const Vec3& p = m.vertices[i];
			if (std::isnan(plan.vertex_v[i])) continue;
			const double dy = std::abs(p.x) + std::abs(p.z) - p.y, dz = std::abs(p.x) + std::abs(p.y) - p.z;
			if (dy < best_y) { best_y = dy; iy = i; }
			if (dz < best_z) { best_z = dz; iz = i; }
		}
		Check(std::abs(plan.vertex_v[iy]) < 0.05 || std::abs(plan.vertex_v[iy] - 1.0) < 0.05, std::string(c.name) + ": +y reads v ~ 0 (" + std::to_string(plan.vertex_v[iy]) + ")");
		Check(std::abs(plan.vertex_v[iz] - 0.25) < 0.05, std::string(c.name) + ": +z reads v ~ 0.25 (" + std::to_string(plan.vertex_v[iz]) + ")");
		// a copy carries the plan with it
		PrimitiveModel copy(c.p);
		Check(copy.LastStructurePlans().size() == 1 && copy.LastStructurePlans()[0].HasParameters(), std::string(c.name) + ": the copy keeps the plan");
	}
}

} // namespace

int main() {
	try {
		std::ifstream in(AEROTELIC_TESTS_DIR "/primitive_fixtures.txt");
		if (!in) throw std::runtime_error("cannot open primitive_fixtures.txt");
		TokenReader r(in);
		while (r.HasNext()) {
			r.Expect("CASE");
			std::string name = r.NextTok();
			RunCase(r, name);
		}
		CheckValidateRejectsNonPositive();
		CheckAnchorParameters();
	} catch (const std::exception& e) {
		std::cout << "FIXTURE PARSE/RUN ERROR: " << e.what() << "\n";
		return 1;
	}

	std::cout << "\nRESULT: " << g_pass << " passed, " << g_fail << " failed\n";
	return g_fail == 0 ? 0 : 1;
}
