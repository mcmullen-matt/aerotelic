// Checks of the wing mesh Jacobian by automatic differentiation
// (wing_sensitivity.hpp, geometry_ad.hpp) against central differences of
// two complete mesh builds on the same frozen grid:
//   1. a trapezoidal planform with a quadratic twist and dihedral: semi-span,
//      chords, sweep, a twist pole, two dihedral poles;
//   2. a NURBS planform (leading/trailing edge curves): their poles, the
//      semi-span, a twist pole (the implicit inverse in ValueAtEta);
//   3. a double-trapezoid planform: kink fraction, the two sweeps.
// Also that the dual evaluation reproduces the mesh's vertices exactly.

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "aerotelic/airfoil.hpp"
#include "aerotelic/wing_model.hpp"
#include "aerotelic/wing_sensitivity.hpp"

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

// A wing from a planform spec with the given sections, on a frozen grid.
std::unique_ptr<WingModel> MakeWing(const PlanformSpec& ps) {
	auto w = std::make_unique<WingModel>(ps, "Wing");
	w->AddSection(Airfoil::Naca4("2412"), 0.0);
	w->AddSection(Airfoil::Naca4("0012"), 1.0);
	w->mesh.stations = 10;
	w->mesh.around = 24;
	w->mesh.refine = false;
	return w;
}

// The Jacobian against central differences, parameter by parameter.
void RunCase(const std::string& label, const PlanformSpec& ps, const std::vector<std::string>& params, const std::vector<double>& scales) {
	const double tol = 1e30;   // no station refinement either: the grid is the counts and the seeds
	std::unique_ptr<WingModel> wing = MakeWing(ps);
	WingMeshJacobian J = WingMeshSensitivity(*wing, params, tol);
	std::printf("%s: %zu vertices, %zu triangles, %zu rings, %d uncovered, value mismatch %.2e\n", label.c_str(), J.mesh.vertices.size(),
		J.mesh.triangles.size(), J.rings.u.size(), J.uncovered, J.max_value_mismatch);
	for (const std::string& n : J.notes) std::printf("  note: %s\n", n.c_str());
	Check(J.uncovered == 0, label + ": every vertex is named by a ring");
	Check(J.max_value_mismatch < 1e-9, F(label + ": the dual evaluation reproduces the mesh (worst %.2e)", J.max_value_mismatch));
	for (size_t k = 0; k < params.size(); ++k) {
		const double h = 1e-6 * scales[k];
		PlanformSpec plus = ps, minus = ps;
		if (!PerturbPlanformSpec(plus, params[k], h) || !PerturbPlanformSpec(minus, params[k], -h)) {
			Check(false, label + ": perturb " + params[k]);
			continue;
		}
		const TriMesh mp = MakeWing(plus)->BuildMesh(tol), mm = MakeWing(minus)->BuildMesh(tol);
		if (mp.vertices.size() != J.mesh.vertices.size() || mm.vertices.size() != J.mesh.vertices.size()) {
			Check(false, label + ": " + params[k] + " keeps the mesh topology (" + std::to_string(mp.vertices.size()) + " / " + std::to_string(mm.vertices.size()) + " vs " + std::to_string(J.mesh.vertices.size()) + ")");
			continue;
		}
		double worst = 0.0, scale = 0.0;
		for (size_t i = 0; i < J.mesh.vertices.size(); ++i) {
			const Vec3 cd = (mp.vertices[i] - mm.vertices[i]) * (1.0 / (2.0 * h));
			const Vec3 e = J.d_vertex[k][i] - cd;
			worst = std::max({worst, std::fabs(e.x), std::fabs(e.y), std::fabs(e.z)});
			scale = std::max({scale, std::fabs(cd.x), std::fabs(cd.y), std::fabs(cd.z)});
		}
		const double rel = worst / std::max(scale, 1e-300);
		Check(scale > 0.0 && rel < 1e-6, F(label + ": d(vertices)/d(" + params[k] + ") matches central differences (max |d| %.4g, worst error %.2e, relative %.2e)", scale, worst, rel));
	}
}

} // namespace

int main() {
	try {
		// ---- 1. trapezoidal planform, quadratic twist and dihedral ----
		{
			PlanformSpec ps;
			ps.type = "standard";
			ps.semi_span = 4.0;
			ps.root_chord = 1.2;
			ps.tip_chord = 0.5;
			ps.sweep_angle = 12.0;
			ps.sweep_fraction = 0.25;
			ps.twist_curve.degree = 2;
			ps.twist_curve.poles = Mat::FromRows({{0.0, 2.0}, {0.5, 1.0}, {1.0, -3.0}});
			ps.dihedral_curve.degree = 2;
			ps.dihedral_curve.poles = Mat::FromRows({{0.0, 0.0}, {0.5, 0.01}, {1.0, 0.08}});
			RunCase("trap", ps,
				{"semi_span", "root_chord", "tip_chord", "sweep_angle", "sweep_fraction", "twist_curve.poles[1][1]", "dihedral_curve.poles[1][1]", "dihedral_curve.poles[2][1]", "dihedral_curve.poles[1][0]"},
				{1.0, 1.0, 1.0, 10.0, 1.0, 1.0, 0.1, 0.1, 1.0});
		}
		// ---- 2. NURBS planform: leading and trailing edge curves ----
		{
			PlanformSpec ps;
			ps.type = "nurbs";
			ps.semi_span = 3.0;
			ps.rotation_fraction = 0.25;
			NurbsSpec le, te;
			le.degree = 2;
			le.poles = Mat::FromRows({{0.0, 0.0}, {0.5, 0.25}, {1.0, 0.7}});
			te.degree = 2;
			te.poles = Mat::FromRows({{0.0, 1.4}, {0.5, 1.15}, {1.0, 1.05}});
			ps.le_curve = le;
			ps.te_curve = te;
			ps.twist_curve.degree = 2;
			ps.twist_curve.poles = Mat::FromRows({{0.0, 0.0}, {0.5, 1.5}, {1.0, -2.0}});
			ps.dihedral_curve.degree = 2;
			ps.dihedral_curve.poles = Mat::FromRows({{0.0, 0.0}, {0.5, 0.0}, {1.0, 0.05}});
			RunCase("nurbs", ps,
				{"semi_span", "le_curve.poles[1][1]", "le_curve.poles[2][1]", "te_curve.poles[1][1]", "te_curve.poles[0][1]", "le_curve.poles[1][0]", "twist_curve.poles[1][1]", "dihedral_curve.poles[2][1]"},
				{1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.1});
		}
		// ---- 3. double-trapezoid planform ----
		{
			PlanformSpec ps;
			ps.type = "double_trap";
			ps.semi_span = 5.0;
			ps.root_chord = 1.5;
			ps.tip_chord = 0.6;
			ps.kink_fraction = 0.37;   // off the grid's stations, so the kink is its own ring and moving it keeps the topology
			ps.leading_edge_sweep_angle = 15.0;
			ps.trailing_edge_sweep_angle = -5.0;
			RunCase("double_trap", ps,
				{"semi_span", "root_chord", "tip_chord", "kink_fraction", "leading_edge_sweep_angle", "trailing_edge_sweep_angle", "twist_curve.poles[1][1]"},
				{1.0, 1.0, 1.0, 1.0, 10.0, 10.0, 1.0});
		}
		// ---- 5. the AERO COPY (WingAeroMeshSensitivity): the explicit loft,
		// a symmetric NURBS wing whose root tilts (a root bay), flaps at zero
		// and at ten degrees -- against central differences of BuildAeroMesh
		// on the same frozen grid ----
		{
			auto run_aero = [&](const std::string& label, const PlanformSpec& ps, bool symmetric, const std::vector<FlapSpec>& flaps,
				const std::vector<std::string>& params, const std::vector<double>& scales, double rel_tol) {
				const double tol = 1e-3;   // a real tolerance: the root bay's end is where the section clears the plane by it
				auto make = [&](const PlanformSpec& p) { std::unique_ptr<WingModel> w = MakeWing(p); w->symmetric = symmetric; w->flaps = flaps; return w; };
				std::unique_ptr<WingModel> wing = make(ps);
				std::vector<std::vector<Vec3>> te;
				WingMeshJacobian J = WingAeroMeshSensitivity(*wing, params, tol, &te);
				std::printf("%s: %zu vertices, %zu triangles, %zu rings, %d uncovered, value mismatch %.2e, %zu trailing-edge polyline(s)\n", label.c_str(), J.mesh.vertices.size(),
					J.mesh.triangles.size(), J.rings.u.size(), J.uncovered, J.max_value_mismatch, te.size());
				for (const std::string& n : J.notes) std::printf("  note: %s\n", n.c_str());
				Check(J.uncovered == 0, label + ": every vertex is a ring's or a ring's reflection");
				Check(J.max_value_mismatch < 1e-9, F(label + ": the dual evaluation reproduces the aero copy (worst %.2e)", J.max_value_mismatch));
				Check(J.mesh.IsClosedManifold(), label + ": the aero copy is closed");
				Check(te.size() == (symmetric ? 2u : 1u), label + ": the trailing edges come with the mesh");
				for (size_t k = 0; k < params.size(); ++k) {
					const double h = 1e-6 * scales[k];
					PlanformSpec plus = ps, minus = ps;
					if (!PerturbPlanformSpec(plus, params[k], h) || !PerturbPlanformSpec(minus, params[k], -h)) { Check(false, label + ": perturb " + params[k]); continue; }
					AeroLoftInfo ip, im;
					const TriMesh mp = make(plus)->BuildAeroMesh(tol, nullptr, nullptr, 0.05, &ip).mesh, mm = make(minus)->BuildAeroMesh(tol, nullptr, nullptr, 0.05, &im).mesh;
					if (mp.vertices.size() != J.mesh.vertices.size() || mm.vertices.size() != J.mesh.vertices.size()) {
						Check(false, label + ": " + params[k] + " keeps the aero copy's topology (" + std::to_string(mp.vertices.size()) + " / " + std::to_string(mm.vertices.size()) + " vs " + std::to_string(J.mesh.vertices.size()) + ")");
						continue;
					}
					double worst = 0.0, scale = 0.0;
					for (size_t i = 0; i < J.mesh.vertices.size(); ++i) {
						const Vec3 cd = (mp.vertices[i] - mm.vertices[i]) * (1.0 / (2.0 * h));
						const Vec3 e = J.d_vertex[k][i] - cd;
						worst = std::max({worst, std::fabs(e.x), std::fabs(e.y), std::fabs(e.z)});
						scale = std::max({scale, std::fabs(cd.x), std::fabs(cd.y), std::fabs(cd.z)});
					}
					const double rel = worst / std::max(scale, 1e-300);
					Check(scale > 0.0 && rel < rel_tol, F(label + ": d(aero copy)/d(" + params[k] + ") matches central differences (max |d| %.4g, worst error %.2e, relative %.2e)", scale, worst, rel));
				}
			};
			PlanformSpec ps;
			ps.type = "nurbs";
			ps.semi_span = 3.0;
			ps.rotation_fraction = 0.25;
			NurbsSpec le, te;
			le.degree = 2;
			le.poles = Mat::FromRows({{0.0, 0.0}, {0.5, 0.25}, {1.0, 0.7}});
			te.degree = 2;
			te.poles = Mat::FromRows({{0.0, 1.4}, {0.5, 1.15}, {1.0, 1.05}});
			ps.le_curve = le;
			ps.te_curve = te;
			ps.twist_curve.degree = 2;
			ps.twist_curve.poles = Mat::FromRows({{0.0, 0.0}, {0.5, 1.5}, {1.0, -2.0}});
			ps.dihedral_curve.degree = 2;
			ps.dihedral_curve.poles = Mat::FromRows({{0.0, 0.0}, {0.5, 0.01}, {1.0, 0.05}});   // the root tilts: a symmetric wing gets a root bay
			const std::vector<std::string> params = {"semi_span", "le_curve.poles[1][1]", "te_curve.poles[1][1]", "te_curve.poles[0][1]", "twist_curve.poles[1][1]", "dihedral_curve.poles[1][1]", "dihedral_curve.poles[2][1]"};
			const std::vector<double> scales = {1.0, 1.0, 1.0, 1.0, 1.0, 0.1, 0.1};
			FlapSpec flap;
			flap.name = "Flap";
			flap.eta_root = 0.55;
			flap.eta_tip = 0.95;
			run_aero("aero half", ps, false, {}, params, scales, 1e-6);
			run_aero("aero symmetric + bay + flap at 0", ps, true, {flap}, params, scales, 1e-6);
			// Deflected: the cut's chord dependence is frozen, so only the
			// parameters that leave the chords alone are held to the tight bound.
			flap.deflection_deg = 10.0;
			run_aero("aero symmetric + flap at 10", ps, true, {flap}, {"semi_span", "dihedral_curve.poles[2][1]"}, {1.0, 0.1}, 1e-6);
			// The hinge is a chord fraction read off the PLAN VIEW, which the
			// twist turns, so the frozen cut leaves a part in a thousand behind.
			run_aero("aero symmetric + flap at 10, frozen cut", ps, true, {flap}, {"twist_curve.poles[1][1]"}, {1.0}, 1e-2);
		}
		// ---- 4. the path grammar refuses what it does not know ----
		{
			bool threw = false;
			try {
				PlanformSpec ps;
				WingMeshSensitivity(*MakeWing(ps), {"span"}, 1e30);
			} catch (const std::invalid_argument&) { threw = true; }
			Check(threw, "an unknown parameter path is refused");
		}
	} catch (const std::exception& e) {
		std::printf("FAIL: exception: %s\n", e.what());
		++g_fail;
	}
	std::printf("RESULT: %d passed, %d failed\n", g_pass, g_fail);
	return g_fail == 0 ? 0 : 1;
}
