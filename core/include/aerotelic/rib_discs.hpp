#pragma once

// The rib discs of a body, meshed in core (2026-12-11; replaces
// tools/rib_gmsh.py's explicit-rim path, see the survey's section 6).
//
// A rib is a planar disc bounded by a closed loop of the body mesh's own
// vertices (its rim), less the loops of any holes (a nacelle frame's inner
// skin), crossed by chords (the two feet of a spar's web and the node count
// across it, which the web carries too, so the two share their nodes),
// and -- with a height -- kept only within that distance of its rims (a
// frame's band). The disc's triangulation is a constrained Delaunay
// triangulation (cdt2.hpp) of the rim and hole vertices, the chords'
// stations, the band's inner rings, and a lattice of interior points at
// the rib size, clear of every constraint. Every node that is not a body
// vertex has a FORMULA: a chord station is a lerp of its two feet, a
// band's inner-ring point is a rim vertex offset along the rim's inward
// bisector, and an interior point is a mean-value combination of the rim
// and hole vertices (Hormann & Floater 2006) -- so the whole disc is an
// explicit function of the body's vertices at fixed connectivity, which is
// what the optimiser's geometry Jacobian needs, and the same inputs give the
// same disc every time (gmsh did not promise that).
//
// The result keeps rib_gmsh.py's contract: the body's vertices first, in
// their order, then the ribs' nodes; a chord node once however many discs
// carry it; only nodes a kept face uses.

#include <array>
#include <string>
#include <utility>
#include <vector>

#include "aerotelic/mesh.hpp"

namespace aerotelic {

struct RibDiscSpec {
	int id = 0;                                   // the caller's; on every face of the disc
	std::vector<int> rim;                         // closed loop of body vertex ids
	std::vector<std::vector<int>> holes;          // loops of body vertex ids inside the rim
	std::vector<std::array<int, 3>> chords;       // {foot a, foot b, node count across (ends included)}
	double height = 0.0;                          // > 0: only within this of the rims
};

struct RibDiscsResult {
	std::vector<Vec3> nodes;                      // the body's vertices first, then the ribs' nodes
	int surface_nodes = 0;
	std::vector<std::array<int, 3>> faces;        // into nodes
	std::vector<int> face_rib;                    // RibDiscSpec::id per face
	double rib_area = 0.0;
	// How each added node (index - surface_nodes) is made from the body's vertices.
	struct Added {
		enum class Kind { Chord, Inner, Interior } kind = Kind::Interior;
		int a = -1, b = -1;                       // Chord: the feet (body vertex ids); Inner: the rim vertex and its loop's neighbours in `loop`
		double t = 0.0;                           // Chord: the parameter from a to b
		std::vector<int> loop;                    // Inner: the rim/hole loop (body vertex ids) and the vertex's index in it
		int loop_index = -1;
		double height = 0.0;
		// Interior: mean-value coordinates over the disc's rim and hole vertices (body vertex ids), summing to one.
		std::vector<std::pair<int, double>> weights;
	};
	std::vector<Added> added;
	std::vector<std::string> notes;               // each "rib <id>: ..."
};

// `size`: the target edge length inside the discs (0: the surface's median
// edge). Throws std::invalid_argument on an empty surface.
RibDiscsResult MeshRibDiscs(const TriMesh& surface, const std::vector<RibDiscSpec>& ribs, double size);

} // namespace aerotelic
