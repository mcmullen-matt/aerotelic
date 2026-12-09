#pragma once

// Port of aerotelic/core/primitive_model.py. Canonical solids -- a sphere
// (or ellipsoid), a box, a cylinder -- sized by a few numbers. See the
// Python module's docstring for the full rationale (payload-bay /
// fill-exclusion volumes, centred on the origin, axis conventions).
//
// Body of revolution (2026-11-28, Matt): a fourth shape, a NURBS profile of
// radius against axial position revolved about the x axis, defined in
// DIMENSIONLESS space like the fuselage's curves: the profile is (x/L, r/L)
// with the first pole held at x/L = 0 and the last at x/L = 1, their radii
// free (an end radius above zero gets a flat end face, as a cylinder's).
// ONE length scale, the length L along the axis of rotation, so changing L
// scales the whole body. Built centred on the origin like the cylinder (x
// from -L/2 to L/2). The default profile is the spinner's ogive at a
// fineness ratio of 4, both ends on the axis.

#include <array>
#include <memory>
#include <optional>
#include <string>

#include <TopoDS_Shape.hxx>

#include "aerotelic/nurbs.hpp"
#include "aerotelic/solid_model.hpp"
#include "aerotelic/structure_plan.hpp"

namespace aerotelic {

enum class PrimitiveShape { Sphere, Box, Cylinder, Revolution };

class PrimitiveModel : public ISolidModel {
public:
	PrimitiveModel();
	PrimitiveModel(const PrimitiveModel& other);
	PrimitiveModel& operator=(const PrimitiveModel& other);

	PrimitiveShape shape = PrimitiveShape::Sphere;
	std::string name = "Primitive";
	double radius = 1.0;
	std::array<double, 3> stretch = {1.0, 1.0, 1.0};
	std::array<double, 3> size = {2.0, 2.0, 2.0};
	double cyl_radius = 1.0;
	double cyl_length = 2.0;
	// The body of revolution's length along its axis (x), the one scale of
	// its profile.
	double rev_length = 2.0;

	void SetShape(PrimitiveShape s) { shape = s; }

	// The revolution profile, (x/L, r/L), an open curve whose first pole
	// is held at x/L = 0 and last at x/L = 1 (radii free, kept >= 0). Set
	// from a spec; the default is the spinner's ogive at a fineness ratio
	// of 4 (maximum radius L/8), both ends on the axis.
	const NurbsCurve& rev_curve() const { return *rev_curve_; }
	NurbsCurve& rev_curve_mut() { return *rev_curve_; }
	void SetRevolutionCurve(const NurbsSpec& spec);
	NurbsSpec RevolutionCurveSpec() const { return rev_curve_->Serialize(); }
	static NurbsSpec DefaultRevolutionCurve();
	// The profile's largest r/L.
	double RevolutionMaxRadiusRatio() const;

	std::array<double, 3> SemiAxes() const; // radius * stretch
	bool IsTrueSphere() const;
	std::array<double, 3> Extents() const; // axis-aligned box, centred on origin
	double Volume() const;
	double SurfaceArea() const;

	// Throws std::invalid_argument, in words a user can act on, for a
	// shape that cannot be built.
	void Validate() const;

	// Builds and returns the primitive as an OCC solid, centred on the origin.
	TopoDS_Shape BuildSolid() const override;
	// The same solid as a closed triangle mesh, analytically (mesh.hpp).
	std::vector<NamedMesh> BuildMeshes(double tolerance) const override;
	// The same as a loft: the ellipsoid, cylinder and box section functions
	// of mesh.hpp (the box flagged flat), the revolved profile as rings.
	std::vector<NamedLoft> BuildLofts() const override;

	// A primitive has no structure to plan, but BuildMeshes leaves one plan
	// per body carrying the surface parameters (u along x, v round it --
	// AssignAxisParameters) so another entity can anchor its placement to a
	// point on it (2026-12-08, Matt: the cowlings as anchor targets).
	// IsEmpty() on it is true: nothing builds layers from it.
	const std::vector<BodyStructurePlan>& LastStructurePlans() const override { return last_structure_; }

private:
	// The revolved profile as the chain of rings TriangulateLoft takes.
	LoftSource RevolutionLoft() const;
	std::unique_ptr<NurbsCurve> rev_curve_;
	mutable std::vector<BodyStructurePlan> last_structure_;
};

PrimitiveShape ParseShape(const std::string& s);
const char* ShapeName(PrimitiveShape s);

} // namespace aerotelic
