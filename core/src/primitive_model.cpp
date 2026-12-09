#include "aerotelic/primitive_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <Geom_BSplineCurve.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_GTrsf.hxx>
#include <gp_Pnt.hxx>

namespace aerotelic {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Numerical Recipes' "gauleg": Newton's method on the Legendre polynomial
// roots, which is what np.polynomial.legendre.leggauss also computes (by a
// different route, an eigenvalue problem) -- the two need not agree bit for
// bit, only converge to the same integral, which a 64-point rule does to
// far more precision than this ever needs (see the Python module's comment).
void GaussLegendre(int n, std::vector<double>& x, std::vector<double>& w) {
	x.assign(n, 0.0);
	w.assign(n, 0.0);
	int m = (n + 1) / 2;
	for (int i = 0; i < m; ++i) {
		double z = std::cos(kPi * (i + 0.75) / (n + 0.5));
		double z1, pp;
		do {
			double p1 = 1.0, p2 = 0.0;
			for (int j = 0; j < n; ++j) {
				double p3 = p2;
				p2 = p1;
				p1 = ((2.0 * j + 1.0) * z * p2 - j * p3) / (j + 1.0);
			}
			pp = n * (z * p1 - p2) / (z * z - 1.0);
			z1 = z;
			z = z1 - p1 / pp;
		} while (std::abs(z - z1) > 1e-14);
		x[i] = -z;
		x[n - 1 - i] = z;
		w[i] = 2.0 / ((1.0 - z * z) * pp * pp);
		w[n - 1 - i] = w[i];
	}
}

double EllipsoidArea(double a, double b, double c, int n = 64) {
	std::vector<double> z, wz;
	GaussLegendre(n, z, wz);
	double total = 0.0;
	for (int i = 0; i < n; ++i) {
		double s = std::sqrt(std::max(0.0, 1.0 - z[i] * z[i]));
		double az = a * b * z[i];
		for (int j = 0; j < 2 * n; ++j) {
			double phi = (j + 0.5) * (kPi / n);
			double x = s * std::cos(phi), y = s * std::sin(phi);
			double bcx = b * c * x, acy = a * c * y;
			total += wz[i] * std::sqrt(bcx * bcx + acy * acy + az * az);
		}
	}
	return total * (kPi / n);
}

} // namespace

PrimitiveShape ParseShape(const std::string& s) {
	if (s == "sphere") return PrimitiveShape::Sphere;
	if (s == "box") return PrimitiveShape::Box;
	if (s == "cylinder") return PrimitiveShape::Cylinder;
	if (s == "revolution" || s == "body of revolution") return PrimitiveShape::Revolution;
	throw std::invalid_argument("unknown primitive shape '" + s + "' (expected one of sphere, box, cylinder, revolution)");
}

const char* ShapeName(PrimitiveShape s) {
	switch (s) {
		case PrimitiveShape::Sphere: return "sphere";
		case PrimitiveShape::Box: return "box";
		case PrimitiveShape::Cylinder: return "cylinder";
		case PrimitiveShape::Revolution: return "revolution";
	}
	return "";
}

// ---- the body of revolution's profile ----

NurbsSpec PrimitiveModel::DefaultRevolutionCurve() {
	// The spinner's ogive (PropellerSpec's default poles, r/R against x/l),
	// its radii scaled from 0.18 to 0.125 so the body's fineness ratio
	// L / (2 r_max) is 4, a generic streamlined body rather than a blunt
	// spinner.
	constexpr double k = 0.125 / 0.18;
	NurbsSpec spec;
	spec.degree = 3;
	spec.poles = Mat::FromRows({{0.00, 0.000}, {0.00, 0.015 * k}, {0.20, 0.100 * k}, {0.50, 0.180 * k}, {0.88, 0.180 * k}, {1.00, 0.165 * k}, {1.00, 0.000}});
	return spec;
}

PrimitiveModel::PrimitiveModel() : rev_curve_(NurbsCurve::Create(DefaultRevolutionCurve())) {}

PrimitiveModel::PrimitiveModel(const PrimitiveModel& other)
	: ISolidModel(other), shape(other.shape), name(other.name), radius(other.radius), stretch(other.stretch), size(other.size),
	  cyl_radius(other.cyl_radius), cyl_length(other.cyl_length), rev_length(other.rev_length),
	  rev_curve_(NurbsCurve::Create(other.rev_curve_->Serialize())), last_structure_(other.last_structure_) {}

PrimitiveModel& PrimitiveModel::operator=(const PrimitiveModel& other) {
	if (this == &other) return *this;
	ISolidModel::operator=(other);
	shape = other.shape; name = other.name; radius = other.radius; stretch = other.stretch; size = other.size;
	cyl_radius = other.cyl_radius; cyl_length = other.cyl_length; rev_length = other.rev_length;
	rev_curve_ = NurbsCurve::Create(other.rev_curve_->Serialize());
	last_structure_ = other.last_structure_;
	return *this;
}

void PrimitiveModel::SetRevolutionCurve(const NurbsSpec& spec_in) {
	// The first pole at x/L = 0 and the last at x/L = 1 (the fuselage
	// curves' rule); the radii are the user's, never below the axis.
	NurbsSpec spec = spec_in;
	const int n = spec.poles.rows();
	if (n < 2) throw std::invalid_argument("the revolution profile needs at least two poles");
	spec.poles(0, 0) = 0.0;
	spec.poles(n - 1, 0) = 1.0;
	for (int i = 0; i < n; ++i) spec.poles(i, 1) = std::max(spec.poles(i, 1), 0.0);
	std::unique_ptr<NurbsCurve> curve = NurbsCurve::Create(spec);
	if (curve->periodic()) throw std::invalid_argument("the revolution profile must be an open (clamped) curve");
	rev_curve_ = std::move(curve);
}

double PrimitiveModel::RevolutionMaxRadiusRatio() const {
	Mat pts = rev_curve_->Sample(400);
	double max_r = 0.0;
	for (int i = 0; i < pts.rows(); ++i) max_r = std::max(max_r, pts(i, 1));
	return max_r;
}

LoftSource PrimitiveModel::RevolutionLoft() const {
	// The profile (x/L, r/L) revolved about x, centred on the origin, as
	// the cylinder's loft: u in [0, 1] a flat front disc from the axis out
	// to the profile's first radius, [1, 2] the profile, [2, 3] a flat aft
	// disc back to the axis. An end on the axis needs no disc, and the
	// chain starts (or ends) at the profile's apex instead.
	const double L = rev_length;
	const NurbsCurve* curve = rev_curve_.get();
	const std::vector<double> p0 = curve->Evaluate(0.0), p1 = curve->Evaluate(1.0);
	const double r0 = std::max(p0[1], 0.0), r1 = std::max(p1[1], 0.0);
	constexpr double kOnAxis = 1e-9;
	LoftSource src;
	src.closed_curve = true;
	src.v_seeds = {0.0, 0.25, 0.5, 0.75};
	src.u_min = r0 > kOnAxis ? 0.0 : 1.0;
	src.u_max = r1 > kOnAxis ? 3.0 : 2.0;
	for (double u = src.u_min; u <= src.u_max + 0.5; u += 1.0) src.u_seeds.push_back(u);
	src.section = [curve, L, r0, r1](double u, const std::vector<double>& v) {
		double x, r;
		if (u <= 1.0) { x = -0.5 * L; r = r0 * u * L; }
		else if (u <= 2.0) {
			std::vector<double> p = curve->Evaluate(u - 1.0);
			x = (p[0] - 0.5) * L; r = std::max(p[1], 0.0) * L;
		}
		else { x = 0.5 * L; r = r1 * (3.0 - u) * L; }
		Mat m(static_cast<int>(v.size()), 3);
		for (size_t j = 0; j < v.size(); ++j) {
			const double phi = 2.0 * kPi * v[j];
			m(static_cast<int>(j), 0) = x;
			m(static_cast<int>(j), 1) = r * std::cos(phi);
			m(static_cast<int>(j), 2) = r * std::sin(phi);
		}
		return m;
	};
	return src;
}

std::array<double, 3> PrimitiveModel::SemiAxes() const {
	return {radius * stretch[0], radius * stretch[1], radius * stretch[2]};
}

bool PrimitiveModel::IsTrueSphere() const {
	return stretch[0] == 1.0 && stretch[1] == 1.0 && stretch[2] == 1.0;
}

std::array<double, 3> PrimitiveModel::Extents() const {
	if (shape == PrimitiveShape::Sphere) {
		auto a = SemiAxes();
		return {2.0 * a[0], 2.0 * a[1], 2.0 * a[2]};
	}
	if (shape == PrimitiveShape::Cylinder) {
		double d = 2.0 * cyl_radius;
		return {cyl_length, d, d};
	}
	if (shape == PrimitiveShape::Revolution) {
		double d = 2.0 * RevolutionMaxRadiusRatio() * rev_length;
		return {rev_length, d, d};
	}
	return size;
}

double PrimitiveModel::Volume() const {
	if (shape == PrimitiveShape::Sphere) {
		auto a = SemiAxes();
		return 4.0 / 3.0 * kPi * a[0] * a[1] * a[2];
	}
	if (shape == PrimitiveShape::Cylinder) {
		return kPi * cyl_radius * cyl_radius * cyl_length;
	}
	if (shape == PrimitiveShape::Revolution) {
		// pi * integral of r^2 dx along the profile (signed dx: the profile
		// runs from the axis back to the axis, so any vertical runs at the
		// ends add nothing), on the curve sampled finely in its parameter.
		Mat pts = rev_curve_->Sample(4000);
		double sum = 0.0;
		for (int i = 1; i < pts.rows(); ++i) {
			const double r0 = pts(i - 1, 1), r1 = pts(i, 1);
			sum += 0.5 * (r0 * r0 + r1 * r1) * (pts(i, 0) - pts(i - 1, 0));
		}
		return kPi * sum * rev_length * rev_length * rev_length;
	}
	return size[0] * size[1] * size[2];
}

double PrimitiveModel::SurfaceArea() const {
	if (shape == PrimitiveShape::Sphere) {
		if (IsTrueSphere()) return 4.0 * kPi * radius * radius;
		auto a = SemiAxes();
		return EllipsoidArea(a[0], a[1], a[2]);
	}
	if (shape == PrimitiveShape::Cylinder) {
		double r = cyl_radius, l = cyl_length;
		return 2.0 * kPi * r * (r + l);
	}
	if (shape == PrimitiveShape::Revolution) {
		// Pappus: 2 pi * integral of r ds along the profile, plus the flat
		// end discs where an end radius is above zero.
		Mat pts = rev_curve_->Sample(4000);
		double sum = 0.0;
		for (int i = 1; i < pts.rows(); ++i) {
			const double dx = pts(i, 0) - pts(i - 1, 0), dr = pts(i, 1) - pts(i - 1, 1);
			sum += 0.5 * (pts(i - 1, 1) + pts(i, 1)) * std::sqrt(dx * dx + dr * dr);
		}
		const double r0 = std::max(pts(0, 1), 0.0), r1 = std::max(pts(pts.rows() - 1, 1), 0.0);
		return (2.0 * kPi * sum + kPi * (r0 * r0 + r1 * r1)) * rev_length * rev_length;
	}
	double lx = size[0], ly = size[1], lz = size[2];
	return 2.0 * (lx * ly + ly * lz + lz * lx);
}

void PrimitiveModel::Validate() const {
	if (shape == PrimitiveShape::Revolution) {
		if (!(rev_length > 0.0)) throw std::invalid_argument("the body of revolution's length must be greater than zero");
		Mat pts = rev_curve_->Sample(400);
		double min_r = std::numeric_limits<double>::infinity();
		for (int i = 1; i < pts.rows() - 1; ++i) min_r = std::min(min_r, pts(i, 1));
		if (!(min_r > 0.0)) throw std::invalid_argument("the revolution profile touches or crosses the axis between its ends");
		if (pts(0, 1) < 0.0 || pts(pts.rows() - 1, 1) < 0.0) throw std::invalid_argument("the revolution profile's end radii must not be below the axis");
		return;
	}
	if (shape == PrimitiveShape::Sphere) {
		if (!(radius > 0.0)) throw std::invalid_argument("the sphere's radius must be greater than zero");
		const char* axes = "XYZ";
		for (int i = 0; i < 3; ++i) {
			if (!(stretch[i] > 0.0)) {
				throw std::invalid_argument(std::string("the sphere's stretch along ") + axes[i] + " must be greater than zero");
			}
		}
		return;
	}
	if (shape == PrimitiveShape::Cylinder) {
		if (!(cyl_radius > 0.0)) throw std::invalid_argument("the cylinder's radius must be greater than zero");
		if (!(cyl_length > 0.0)) throw std::invalid_argument("the cylinder's length must be greater than zero");
		return;
	}
	const char* axes = "XYZ";
	for (int i = 0; i < 3; ++i) {
		if (!(size[i] > 0.0)) {
			throw std::invalid_argument(std::string("the box's size along ") + axes[i] + " must be greater than zero");
		}
	}
}

std::vector<NamedMesh> PrimitiveModel::BuildMeshes(double tolerance) const {
	Validate();
	TriMesh m;
	if (shape == PrimitiveShape::Sphere) {
		// The loft, with the entity's grid over EllipsoidMesh's defaults.
		auto a = SemiAxes();
		LoftOptions base;
		base.min_v = 12;
		base.min_u = 5;
		m = TriangulateLoft(EllipsoidLoft(a[0], a[1], a[2]), mesh.Apply(base, tolerance));
	} else if (shape == PrimitiveShape::Cylinder) {
		int around = 0, along = 0, cap_rings = 0;
		CylinderCounts(cyl_radius, cyl_length, tolerance, around, along, cap_rings);
		if (mesh.around > 0) around = mesh.around;
		if (mesh.stations > 0) along = mesh.stations;
		if (mesh.cap_rings > 0) cap_rings = mesh.cap_rings;
		m = CylinderMesh(cyl_radius, cyl_length, around, along, cap_rings);
	} else if (shape == PrimitiveShape::Revolution) {
		// The spinner's loft defaults (propeller_model.cpp).
		LoftOptions base;
		base.min_v = 16;
		base.min_u = 6;
		base.apex_tolerance = 1e-5;
		m = TriangulateLoft(RevolutionLoft(), mesh.Apply(base, tolerance));
	} else {
		// The box: the entity's cells, or cells about as long as the shortest
		// side (one cell per side was 12 triangles, which no analysis can use).
		const double shortest = std::max(std::min({size[0], size[1], size[2]}), 1e-300);
		int n[3];
		for (int i = 0; i < 3; ++i) {
			n[i] = mesh.cells[i] > 0 ? mesh.cells[i] : std::clamp(static_cast<int>(std::lround(size[i] / shortest)), 1, 200);
		}
		m = BoxMesh(size[0], size[1], size[2], n[0], n[1], n[2]);
	}
	// The surface parameters for anchoring (u along x, v round it); no
	// structure -- the plan is IsEmpty() and builds no layers.
	BodyStructurePlan plan;
	plan.body = "Main";
	AssignAxisParameters(plan, m, 0);
	last_structure_.assign(1, plan);
	return {{"Main", std::move(m)}};
}

std::vector<NamedLoft> PrimitiveModel::BuildLofts() const {
	Validate();
	NamedLoft loft;
	loft.name = "Main";
	if (shape == PrimitiveShape::Sphere) {
		auto a = SemiAxes();
		loft.source = EllipsoidLoft(a[0], a[1], a[2]);
	} else if (shape == PrimitiveShape::Cylinder) {
		loft.source = CylinderLoft(cyl_radius, cyl_length);
		loft.flat = true; // the end caps meet the side at an edge
	} else if (shape == PrimitiveShape::Revolution) {
		loft.source = RevolutionLoft();
	} else {
		loft.source = BoxLoft(size[0], size[1], size[2]);
		loft.flat = true;
	}
	return {loft};
}

TopoDS_Shape PrimitiveModel::BuildSolid() const {
	Validate();
	if (shape == PrimitiveShape::Sphere) {
		BRepPrimAPI_MakeSphere maker(gp_Pnt(0.0, 0.0, 0.0), radius);
		if (!IsTrueSphere()) {
			// An ellipsoid is the sphere stretched along each axis. That is not
			// a rigid motion, so it goes through GTransform, which re-expresses
			// the surface (as a NURBS) rather than moving it.
			maker.Build();
			if (!maker.IsDone()) throw std::runtime_error("could not build the sphere");
			gp_GTrsf g;
			for (int i = 1; i <= 3; ++i) g.SetValue(i, i, stretch[i - 1]);
			BRepBuilderAPI_GTransform stretched(maker.Solid(), g, true);
			if (!stretched.IsDone()) throw std::runtime_error("could not stretch the sphere into an ellipsoid");
			return stretched.Shape();
		}
		maker.Build();
		if (!maker.IsDone()) throw std::runtime_error("could not build the sphere");
		return maker.Solid();
	}
	if (shape == PrimitiveShape::Cylinder) {
		double r = cyl_radius, l = cyl_length;
		BRepPrimAPI_MakeCylinder maker(gp_Ax2(gp_Pnt(-0.5 * l, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)), r, l);
		maker.Build();
		if (!maker.IsDone()) throw std::runtime_error("could not build the cylinder");
		return maker.Solid();
	}
	if (shape == PrimitiveShape::Revolution) {
		// The spinner's construction (PropellerModel::SpinnerSolid): the
		// profile as a B-spline edge in the xy plane, closed along the axis,
		// the face revolved about x; here in L units and centred on the origin.
		const double L = rev_length;
		const NurbsCurve& c = *rev_curve_;
		Mat poles = c.poles();
		std::vector<double> weights = c.weights();
		const int n = poles.rows();
		TColgp_Array1OfPnt arr(1, n);
		TColStd_Array1OfReal w(1, n);
		for (int i = 0; i < n; ++i) {
			arr.SetValue(i + 1, gp_Pnt((poles(i, 0) - 0.5) * L, poles(i, 1) * L, 0.0));
			w.SetValue(i + 1, weights[i]);
		}
		auto [vals, mults] = c.GetUniqueKnots();
		const int m = static_cast<int>(vals.size());
		TColStd_Array1OfReal ka(1, m);
		TColStd_Array1OfInteger ma(1, m);
		for (int j = 0; j < m; ++j) {
			ka.SetValue(j + 1, vals[j]);
			ma.SetValue(j + 1, mults[j]);
		}
		Handle(Geom_BSplineCurve) curve = new Geom_BSplineCurve(arr, w, ka, ma, c.degree());
		// The profile, then down to the axis at the aft end (when the end
		// radius is above zero), along the axis forward, and up to the
		// profile's start: the face of a closed body with flat end discs.
		const double r0 = std::max(poles(0, 1), 0.0) * L, r1 = std::max(poles(n - 1, 1), 0.0) * L;
		const gp_Pnt aft_rim(0.5 * L, r1, 0.0), aft_axis(0.5 * L, 0.0, 0.0), fwd_axis(-0.5 * L, 0.0, 0.0), fwd_rim(-0.5 * L, r0, 0.0);
		BRepBuilderAPI_MakeWire wire(BRepBuilderAPI_MakeEdge(curve).Edge());
		if (r1 > 1e-12 * L) wire.Add(BRepBuilderAPI_MakeEdge(aft_rim, aft_axis).Edge());
		wire.Add(BRepBuilderAPI_MakeEdge(aft_axis, fwd_axis).Edge());
		if (r0 > 1e-12 * L) wire.Add(BRepBuilderAPI_MakeEdge(fwd_axis, fwd_rim).Edge());
		if (!wire.IsDone()) throw std::runtime_error("could not close the revolution profile along the axis");
		BRepBuilderAPI_MakeFace face(wire.Wire(), true);
		if (!face.IsDone()) throw std::runtime_error("could not make a face from the revolution profile");
		BRepPrimAPI_MakeRevol revol(face.Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), 2.0 * kPi);
		revol.Build();
		if (!revol.IsDone()) throw std::runtime_error("revolving the profile failed");
		return revol.Shape();
	}
	double lx = size[0], ly = size[1], lz = size[2];
	BRepPrimAPI_MakeBox maker(gp_Pnt(-0.5 * lx, -0.5 * ly, -0.5 * lz), lx, ly, lz);
	maker.Build();
	if (!maker.IsDone()) throw std::runtime_error("could not build the box");
	return maker.Solid();
}

} // namespace aerotelic
