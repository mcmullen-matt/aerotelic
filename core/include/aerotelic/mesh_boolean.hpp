#pragma once

// Boolean operations on closed triangle meshes, without OpenCascade: the
// union, difference and intersection of two bodies as one closed surface,
// built from the bodies' own triangles.
//
//   1. Coincident faces. A triangle of A whose three vertices are, to the
//      bit, the three vertices of a triangle of B, wound the opposite way,
//      is a shared wall between the two bodies -- the root caps of a wing
//      and its mirror image on the symmetry plane. Both are dropped and the
//      bodies join along the cap's rim; this is the union of two halves
//      that share a face, and it costs no geometry. The same vertices
//      wound the same way are two bodies overlapping on a common plane,
//      which is refused (see 5).
//   2. Intersections. Every pair of triangles whose boxes overlap (a
//      bounding-volume hierarchy over B) is tested with Shewchuk's exact
//      orientation predicates (Guigue & Devillers' method): the vertices of
//      each triangle against the other's plane, then the two chords where
//      each triangle crosses the other's plane, whose overlap along the
//      common line is the intersection segment. The chords' ends are
//      computed once per (edge, triangle) pair and reused, so the segments
//      of neighbouring triangles meet in the same points to the bit.
//   3. Cutting. Every intersected triangle is re-triangulated in its own
//      plane: a Delaunay triangulation of its corners and its segments'
//      ends (exact 2-D predicates on the coordinates with the plane's
//      dominant axis dropped), then the segments and the triangle's edges
//      recovered as constrained edges by flips. The pieces tile the
//      triangle exactly, and every point on the intersection curve is
//      shared, to the bit, by the pieces of both bodies that meet there.
//   4. Classification and assembly. The pieces of each body joined across
//      any edge that is not a seam segment lie on one side of the other
//      body; each such region is inside or outside by the sign of that
//      body's distance field (sdf.hpp) at the centroid of its piece
//      farthest from that body's surface, so a sliver hugging the seam
//      cannot be misjudged (a region whose pieces disagree beyond rounding
//      falls back to judging each piece by itself). Fuse keeps A outside B
//      and B outside A; Common keeps A inside B and B inside A; Cut (A
//      minus B) keeps A outside B and B inside A with its winding reversed.
//      Vertices with the same coordinates are then one vertex, and the
//      result must come out a closed manifold.
//   5. Seam slivers. Where the intersection curve passes close to a vertex
//      or an edge of a triangle it cuts, the cut leaves a sliver piece --
//      the one kind of triangle a volume mesh of the result cannot
//      conform to. Sliver triangles touching the seam are
//      removed worst first: a needle by collapsing its shortest edge onto
//      its seam end (an original vertex onto the seam point on its own
//      edge, which moves nothing off either surface and moves the body's
//      surface by that edge's length; two seam points onto one, which
//      moves the seam by that length), a cap by flipping its long edge
//      within its own sheet (no vertex moves; the surface changes by the
//      quad's non-planarity). Every operation is bounded by a movement
//      budget and refused if it would invert a triangle, break the
//      manifold or exceed the budget.
//   6. Refused configurations, reported as MeshBooleanError with where:
//      two triangles overlapping in a common plane; two bodies touching
//      along an edge in a common plane; a vertex of one body exactly on a
//      face of the other; a vertex of one body coinciding with a vertex of
//      the other anywhere but on the rim of a welded wall (2026-12-07); an
//      edge of one exactly in a face of the other. The exact predicates
//      make these exact findings. Chords that only touch (an edge of one
//      body crossing an edge of the other exactly, as mirror-image edges do
//      on a symmetry plane) are point contacts and not refused. No vertex is
//      nudged. A contact degenerate only to within rounding (not exactly)
//      is still not diagnosed: it surfaces as the closure error.
//
// Chained operations fold left to right: (A op B) op C.

#include <array>
#include <stdexcept>
#include <string>
#include <vector>

#include "aerotelic/mesh.hpp"
#include "aerotelic/vec3.hpp"

namespace aerotelic {

enum class MeshBooleanOp { Fuse, Cut, Common };

// "fuse", "cut", "common" (the project file's spellings); throws
// std::invalid_argument on anything else.
MeshBooleanOp ParseMeshBooleanOp(const std::string& name);
const char* MeshBooleanOpName(MeshBooleanOp op);

// A degenerate contact between the two surfaces (6 above). `where` is a
// point of it.
class MeshBooleanError : public std::runtime_error {
public:
	MeshBooleanError(const std::string& what, const Vec3& where_) : std::runtime_error(what), where(where_) {}
	Vec3 where;
};

struct MeshBooleanOptions {
	// EXPERIMENTAL, off by default (0). Delaunay refinement of the pieces
	// of the cut triangles (Ruppert's algorithm with off-centres, splitting
	// constrained sub-edges shared with the neighbours) until none has an
	// angle under this many degrees: it removes the fans a far corner makes
	// to a dense seam, which no tetrahedral Delaunay mesh can hold, and
	// makes Boom + VT and VT + HT of the P-38 conform exactly -- but the
	// refinement points fall on skinny loft strips and thin regions whose
	// rows the tetrahedral mesher needs matched, so other junctions get
	// worse, and on the mirror-symmetric wing root (a seam a hair from a
	// metre-long cap edge) the splitting cascades and the 2-D recovery
	// fails. No point is put within refine_floor_fraction of the diagonal
	// of another; at most refine_max_points go in one triangle; a piece is
	// refined only if its shortest edge is under refine_grade times its
	// distance from the seam (0: no such limit).
	double refine_min_angle_deg = 0.0;
	double refine_floor_fraction = 1e-5;
	int refine_max_points = 400;
	double refine_grade = 0.5;
	// A triangle touching the seam with a smaller angle (degrees) is a
	// sliver the seam pass works on (0 disables the pass).
	double seam_sliver_deg = 1.0;
	// No collapse moves a vertex, and no flip changes the surface, by more
	// than this fraction of the bounding-box diagonal.
	double seam_move_fraction = 1e-4;
};

struct MeshBooleanStats {
	int n_coincident_pairs = 0;    // triangle pairs dropped as a shared wall (1)
	int n_pairs_tested = 0;        // triangle pairs whose boxes overlapped
	int n_pairs_intersecting = 0;
	int n_segments = 0;
	int n_triangles_cut = 0;       // triangles of either body re-triangulated
	int n_pieces = 0;              // pieces they were cut into
	int n_refine_points = 0;       // refinement points inside cut triangles
	int n_refine_splits = 0;       // refinement midpoints on constrained sub-edges
	int n_refine_rounds = 0;       // rounds of re-cutting until no shared sub-edge changed
	int n_kept_a = 0, n_kept_b = 0; // triangles (pieces included) kept from each body
	int n_seam_slivers = 0;        // sliver triangles touching the seam before the pass
	int n_seam_collapses = 0, n_seam_flips = 0, n_seam_refused = 0;
	int n_seam_slivers_left = 0;   // after it
	double max_seam_move = 0.0;    // the longest edge collapsed or the largest flip deviation
	double volume_a = 0.0, volume_b = 0.0, volume_result = 0.0;
	double seconds = 0.0;
};

// Per-triangle LABELS carried through the operation (2026-11-20). Every
// triangle of the result is a piece of exactly one triangle of A or of B
// (kept whole, or re-triangulated in its own plane, 3 above), so a label
// on the input triangles -- which body's surface each belongs to -- is a
// label on the output triangles, exactly; nothing is inferred. The seam
// pass (5) only removes triangles and flips edges between two of the same
// sheet, so it loses no label either; a flip between two differently
// labelled pieces is refused.
struct MeshBooleanLabels {
	const std::vector<int>* a = nullptr;  // per triangle of a; null: every triangle of a is 0
	const std::vector<int>* b = nullptr;  // per triangle of b; null: every triangle of b is 1
	std::vector<int> out;                 // filled on return: per triangle of the result
};

// Per-vertex PROVENANCE of the result (2026-12-12, for the gradient-based
// optimiser: core/docs/geometry_ad_survey.md section 5). At fixed
// combinatorics every coordinate of the result is one of a few smooth
// formulas of the operands' vertices. The exact predicates decide only
// which triangles are cut and how the pieces connect; the one place their
// value enters a coordinate is the fraction d_u / (d_u - d_v) of a seam
// point, which a plain determinant reproduces to rounding. The provenance
// records the formula of every output vertex, so the chain rule
// (MeshBooleanDerivative) carries the operands' vertex derivatives through
// the operation exactly, without differentiating the boolean itself.
struct MeshBooleanProvenance {
	enum class Kind : char {
		Operand,    // an operand's vertex, unchanged: vertices of `side` at `index`
		Seam,       // the crossing of edge u-v of `side` with the plane of the OTHER mesh's triangle `plane` (its representative, see PlaneRepresentatives in the source):
		            //   V = V_u + (V_v - V_u) d_u / (d_u - d_v), d_x = orient3d(plane[0], plane[1], plane[2], V_x)
		Midpoint,   // (out[u] + out[v]) / 2 of two other vertices OF THE RESULT (a refinement sub-edge split; recursive, parents come first)
		Refined,    // a Delaunay refinement point inside a cut triangle (refine_min_angle_deg > 0): no formula, zero derivative
		Lost        // a Midpoint whose parent is not in the result (the seam pass collapsed it away): no formula
	};
	struct Record {
		Kind kind = Kind::Operand;
		int side = 0;                            // Operand, Seam: 0 = a, 1 = b
		int index = -1;                          // Operand: the vertex of `side`
		int u = -1, v = -1;                      // Seam: the edge, vertices of `side`; Midpoint: the parents, vertices of the result
		std::array<int, 3> plane{{-1, -1, -1}};  // Seam: the other mesh's triangle
		double s = 0.0;                          // Seam: the fraction as the boolean computed it (exact predicates), for the self-check
		// The point was registered again later from a different formula
		// (another edge's crossing within the floor of it: the two edges
		// cross each other exactly, as mirror-image edges do on the symmetry
		// plane; or a vertex of b welded onto a vertex of a). This record is
		// the formula that first made the point; the other formula gives the
		// same value to rounding and, where the two are the same point of the
		// design, the same derivative.
		bool aliased = false;
	};
	std::vector<Record> out;                     // per vertex of the result
	int n_operand = 0, n_seam = 0, n_midpoint = 0, n_refined = 0, n_lost = 0, n_aliased = 0;
};

// `a` and `b` must be closed, outward-oriented meshes (TriMesh::
// IsClosedManifold, positive SignedVolume); std::invalid_argument
// otherwise. Throws MeshBooleanError on a degenerate contact and
// std::runtime_error if the result does not close. An empty result (a
// Common of disjoint bodies, a Cut that removes everything) is an empty
// mesh, not an error. `labels`, when given, must have a and b of the
// meshes' triangle counts (or null) and gets `out` filled. `provenance`,
// when given, gets one record per vertex of the result.
TriMesh MeshBoolean(const TriMesh& a, const TriMesh& b, MeshBooleanOp op, MeshBooleanStats* stats = nullptr, const MeshBooleanOptions& options = {},
	MeshBooleanLabels* labels = nullptr, MeshBooleanProvenance* provenance = nullptr);

// The chain rule through the operation: given the derivative of every
// vertex of a and of b in one direction (`da`, `db`; an empty vector is
// zero), the derivative of every vertex of the result. Operand records copy
// theirs; seam points differentiate the fraction's two determinants and
// the lerp (forward-mode duals, five operand vertices each); midpoints
// average their parents'. Refined and Lost records get zero and are counted
// in `n_unknown`. A chain (A op B) op C composes by calling this again with
// the first result's derivative as `da`. Throws std::invalid_argument if
// the provenance does not fit the meshes.
std::vector<Vec3> MeshBooleanDerivative(const TriMesh& a, const TriMesh& b, const MeshBooleanProvenance& provenance,
	const std::vector<Vec3>& da, const std::vector<Vec3>& db, int* n_unknown = nullptr);

// Re-evaluates every vertex of `result` from its record, in double, and
// returns the largest distance from the vertex the boolean produced: a
// self-check of the provenance (expect rounding -- the boolean's
// determinants were exact, these are plain). Records without a formula are
// skipped and counted in `n_without_formula`.
double MeshBooleanProvenanceCheck(const TriMesh& a, const TriMesh& b, const TriMesh& result, const MeshBooleanProvenance& provenance,
	int* n_without_formula = nullptr);

} // namespace aerotelic
