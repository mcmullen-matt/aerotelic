#pragma once

// The Jacobian of a wing's mesh vertices with respect to its planform
// parameters, by forward-mode automatic differentiation of the geometry
// kernel on the frozen loft grid (2026-12-11, phase 1 of
// core/docs/geometry_ad_survey.md; the templates are geometry_ad.hpp).
//
// WingModel::BuildMesh is run once in double with its LoftRings, which
// name every vertex's station u and along-curve parameter v. Those are the
// discrete decisions, frozen. The section closure is then evaluated again
// at each (u, v) in Dual<N> with the chosen parameters' derivative slots
// seeded, and the dual parts are dx/dp for that vertex, exact. A vertex no
// ring names (none on a wing: its caps are polygons over the end rings)
// gets a zero row and is counted in `uncovered`.
//
// Parameter paths are relative to the planform, in the project YAML's
// spelling: semi_span, root_chord, tip_chord, sweep_angle, sweep_fraction,
// rotation_fraction, kink_fraction, leading_edge_sweep_angle,
// trailing_edge_sweep_angle, twist_curve.poles[i][j], dihedral_curve.poles[i][j],
// le_curve.poles[i][j], te_curve.poles[i][j], <curve>.weights[i]. The
// optimisation YAML's `entities[name=Wing].model.planform.` prefix is the
// caller's to strip.
//
// Not yet parameters (later phases): the airfoils' own poles, the sections'
// stations, flaps, the structure anchors, the symmetric wing's root bay,
// placement. A dihedral curve with interior knots derived from its poles
// has those knots frozen (noted in `notes`).

#include <string>
#include <vector>

#include "aerotelic/mesh.hpp"
#include "aerotelic/wing_model.hpp"

namespace aerotelic {

struct WingMeshJacobian {
	TriMesh mesh;                              // the double mesh, BuildMesh's
	LoftRings rings;                           // its stations and ring parameters
	std::vector<std::string> parameters;       // the paths, in the caller's order
	std::vector<std::vector<Vec3>> d_vertex;   // [parameter][vertex] = dx/dp
	std::vector<char> covered;                 // per vertex: a ring named it
	int uncovered = 0;
	// The dual evaluation's value against the mesh's vertex: a self-check
	// that the frozen (u, v) reproduce the mesh (expect ~1e-15 relative).
	double max_value_mismatch = 0.0;
	std::vector<std::string> notes;
};

// Throws std::invalid_argument on an unknown parameter path or a planform
// the templates do not cover.
WingMeshJacobian WingMeshSensitivity(const WingModel& wing, const std::vector<std::string>& parameters, double tolerance,
	double s_min = 0.0, double s_max = 1.0);

// The same Jacobian for the AERO COPY (2026-12-23: the mesh the panel
// method and its adjoint take, WingModel::BuildAeroMesh with its loft grid):
// the explicit loft over the loft's stations, the sealed section with any
// deflected flap's kink, tip to tip when the wing is symmetric, with the
// derived root section and the root bay where the dihedral tilts the root.
// Every starboard ring vertex is the planform's placement of the frozen 2-D
// section point AeroSection2DFunction(u, v), evaluated in duals; a root-bay
// vertex is the frozen blend (1 - u/b) a(v) + (u/b) e(v) of the derived
// section a (the placement at u = 0 with y dropped) and the section e at
// the bay's end b (b itself frozen: it is a scan's station); a port vertex
// is its starboard source's row with y negated; a vertex snapped onto the
// symmetry plane keeps dy = 0. `mesh` is the aero copy itself (with
// `trailing_edges` as BuildAeroMesh hands them), so the application solves
// on the very vertices this differentiates. Not differentiated (noted): a
// deflected flap's cut moving with the chord; the double trapezoid's kink
// station is handled as in WingMeshSensitivity. `frozen` prescribes the
// loft grid (BuildAeroMesh's), so that the mesh differentiated is the one
// the case was built on across an optimisation's evaluations.
WingMeshJacobian WingAeroMeshSensitivity(const WingModel& wing, const std::vector<std::string>& parameters, double tolerance,
	std::vector<std::vector<Vec3>>* trailing_edges = nullptr, double hinge_blend = 0.05, const AeroLoftGrid* frozen = nullptr);

// The same path grammar on a PlanformSpec: read, and add `delta` (for the
// finite-difference checks and an optimiser's trial points). False on an
// unknown path.
bool PlanformSpecValue(const PlanformSpec& spec, const std::string& path, double& out);
bool PerturbPlanformSpec(PlanformSpec& spec, const std::string& path, double delta);

} // namespace aerotelic
