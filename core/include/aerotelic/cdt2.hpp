#pragma once

// A planar constrained Delaunay triangulation (2026-12-11, for the rib
// discs; the mesh boolean carries an older private copy of the same
// algorithm in mesh_boolean.cpp): points inserted one at a time into a
// super triangle (Bowyer-Watson, every live triangle tested -- fine for
// the hundreds to a few thousand points a rib disc has), constraint edges
// recovered by edge flips (Sloan), then the triangles outside the domain
// dropped: everything reachable from the super triangle's corners across
// unconstrained edges is outside, and a triangle whose centroid the caller
// classifies as outside (a hole, a band's core) is dropped too. Shewchuk's
// exact predicates decide orientation and the empty circle, so the
// connectivity is a deterministic function of the points.

#include <array>
#include <functional>
#include <vector>

namespace aerotelic {

class Cdt2 {
public:
	std::vector<std::array<double, 2>> pts;     // the caller's points (distinct)
	std::vector<std::array<int, 3>> tris;      // counter-clockwise, live only after Build

	// Triangulates pts with the constraint edges (index pairs) present, then
	// keeps the triangles inside: not connected to the outside across an
	// unconstrained edge, and not rejected by `outside` on their centroid
	// (may be empty). Throws std::invalid_argument on a duplicate point or a
	// point on a constraint it is not an end of, std::runtime_error if a
	// constraint cannot be recovered (crossing constraints).
	void Build(const std::vector<std::array<int, 2>>& constraints, const std::function<bool(const std::array<double, 2>&)>& outside);

	double Orient(int a, int b, int c) const;
	bool HasEdge(int a, int b) const;

private:
	void Insert(int p);
	bool Flip(int c, int d);
	void Recover(int a, int b);
};

} // namespace aerotelic
