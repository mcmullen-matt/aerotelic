#pragma once

// A Galerkin panel method on the body triangulation (spike, 2026-12-22):
// Morino's interior-Dirichlet integral equation with a CONTINUOUS QUADRATIC
// doublet (P2 Lagrange: a value per vertex and per edge midpoint, cloned
// along shedding trailing edges) and a LINEAR source (P1: a value per
// vertex and smooth patch, or the facet constant), the equation tested
// against the doublet basis itself (Bubnov-Galerkin) instead of collocated
// at points. The formulation, the spaces, the closed-form inner integrals
// and what is deliberately left out are in docs/galerkin_panel_formulation.md.
//
// Why: the free term is exactly half the P2 mass matrix (no control-point
// offset, no corner solid angles), the velocity is the element gradient (no
// neighbour fit), and each matrix block depends on the six vertices of a
// pair of elements, which bounds the cost of a discrete adjoint by forward-
// mode duals on the pair kernel. The price is ~4V unknowns (vertices +
// edges) against the constant-panel code's ~2V, hence the gate study.
//
// The inputs are the constant-panel code's (tripanel::Body, the trailing-
// edge polylines, tripanel::Options for the plane, the wake rules and the
// routing: PlanWakes prepares the bodies and the strips); the output fills a
// tripanel::Solution so every consumer works unchanged, plus the nodal data.

#include <array>
#include <vector>

#include "aerotelic/panel_integrals.hpp"
#include "aerotelic/tri_panel.hpp"
#include "aerotelic/vec3.hpp"

namespace aerotelic::galerkin {

enum class SourceMode {
	VertexLinear,    // P1: one value per vertex and smooth patch (-n_patch . V), cloned at creases and shedding edges
	FacetConstant,   // P0: -n_T . V per triangle (exact on the facets; the constant-panel code's choice)
};

struct Options {
	// The plane, the reference quantities, the wake length and rules, the
	// routing, the thread count, the GMRES settings: as the constant-panel
	// code reads them. (direct_max_panels / max_panels are NOT read: see
	// direct_max_unknowns / max_unknowns.)
	tripanel::Options base;
	SourceMode source = SourceMode::VertexLinear;
	// A vertex's source patches are cut along edges whose dihedral exceeds
	// this (and along every shedding edge).
	double crease_angle_deg = 30.0;
	// Shift every source value by -Q_h / S so the body sheds no net flux.
	bool zero_net_source = true;
	// Outer quadrature on the test triangle, by the distance from the test
	// centroid to the source polygon in units of the test element's size
	// r = sqrt(area): the degree-5 seven-point rule subdivided 4^k ways
	// within 2 r (k = near_subdivisions; the self and touching pairs), seven
	// points within `near_radii` r, six (degree 4) within `mid_radii` r,
	// three (degree 2, the least that integrates a P2 function times a
	// constant exactly) beyond.
	int near_subdivisions = 1;
	double near_radii = 6.0;
	double mid_radii = 20.0;
	// Johnson's far-field switch for the inner integral: a source panel whose
	// extent over its distance to the point is below this takes the multipole.
	double far_ratio = 0.2;
	// Direct LU up to this many unknowns, GMRES (lumped-mass preconditioned)
	// beyond; refused beyond max_unknowns (the dense matrix would not fit).
	int direct_max_unknowns = 3000;
	int max_unknowns = 24000;
	// Keep a copy of the assembled matrix and right-hand side in the Result
	// (the checks' identities; doubles the memory).
	bool keep_matrix = false;
};

// Per prepared body (tripanel::BodyResult::mesh), how its triangles reference
// the global unknowns: six per triangle (three vertices, then the midpoints
// of edges (0,1), (1,2), (2,0)) and three source values per triangle.
struct BodyDofs {
	std::vector<std::array<int, 6>> doublet;   // per triangle, global unknown indices
	std::vector<std::array<double, 3>> sigma;  // per triangle, the source at its corners
	int vertex_unknowns = 0, edge_unknowns = 0;
	int cloned_vertices = 0, cloned_edges = 0;   // the trailing-edge split
	int source_patches = 0;                      // P1 values (vertices + crease/TE clones)
};

struct Result {
	// The per-triangle view: PanelResult::cp is the element MEAN of the
	// quadratic Cp, mu / grad_mu / velocity are the centroid values.
	tripanel::Solution solution;
	std::vector<double> mu;            // the nodal doublets, by global unknown
	std::vector<BodyDofs> dofs;        // one per body of `solution`
	double net_source = 0.0;           // Q_h / (V S): INT sigma dS over the paneled surface before the shift
	double net_source_after = 0.0;     // the same after the shift
	int unknowns = 0;
	double seconds_prepare = 0.0, seconds_influence = 0.0, seconds_solve = 0.0, seconds_post = 0.0;
	// Pairs by outer rule, for the cost report.
	long long pairs_self = 0, pairs_near = 0, pairs_mid = 0, pairs_far = 0;
	// With Options::keep_matrix: the assembled -1/2 M + K + W (row-major,
	// unknowns x unknowns) and the right-hand side -V sigma.
	std::vector<double> matrix, rhs;
};

// Solves the flow. Throws std::invalid_argument on an unusable mesh (as
// PlanWakes does) or too many unknowns, std::runtime_error if the system
// cannot be solved.
Result Solve(const std::vector<tripanel::Body>& bodies, const Vec3& free_stream, const Options& options = {});

// ---- the kernel, exposed for the checks ----

// A flat polygon (3 or 4 corners, counter-clockwise about the normal) in
// its own frame: origin at the centroid, ex along the first side, ez the
// normal. `extent` is the largest corner distance from the origin.
struct FlatPanel {
	int n = 3;
	Vec3 corner[4];
	Vec3 o, ex, ey, ez;
	double xi[4] = {}, eta[4] = {};
	double area = 0.0, extent = 0.0;
	panel::LocalPanel local;   // for the far field (moments computed)
	// Side data for the near field: unit outer normal and the side's length.
	double nu_xi[4] = {}, nu_eta[4] = {}, len[4] = {};
	bool degenerate = false;

	Vec3 ToLocal(const Vec3& p) const { const Vec3 d = p - o; return {Dot(d, ex), Dot(d, ey), Dot(d, ez)}; }
};
FlatPanel MakeFlatPanel(const Vec3* corners, int n);

// The potential per unit monomial coefficient at the point (x, y, h) of the
// panel frame: source (1, xi, eta), doublet (1, xi, eta, xi^2/2, xi eta,
// eta^2/2), Johnson's conventions (G = -1/4 pi r; the doublet positive on
// the +ez side). On the plane (|h| below `on_plane_h`) the doublet takes
// its average value: the jump is left to the caller's free term.
struct Potentials {
	double source[3] = {};
	double doublet[6] = {};
};
Potentials NearPotentials(const FlatPanel& p, double x, double y, double h, double on_plane_h);
// Near or far by Johnson's criterion, the point given in world coordinates.
Potentials PanelPotentials(const FlatPanel& p, const Vec3& P, double far_ratio);

// The quadrature rules on the unit triangle: barycentric points and weights
// summing to one. Degrees 2 (3 points), 4 (6), 5 (7), 6 (12).
struct TriangleRule {
	std::vector<std::array<double, 3>> points;
	std::vector<double> weights;
};
const TriangleRule& TriangleQuadrature(int degree);

// The P2 Lagrange basis at a barycentric point: vertices then midpoints of
// edges (0,1), (1,2), (2,0).
std::array<double, 6> P2Basis(const std::array<double, 3>& lambda);

} // namespace aerotelic::galerkin
