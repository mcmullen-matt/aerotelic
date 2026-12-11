#pragma once

// The geometry kernel's VALUE PATH as templates over the scalar type, for
// forward-mode automatic differentiation of mesh vertices with respect to
// the design parameters (2026-12-11, phase 1 of core/docs/geometry_ad_survey.md).
//
// A loft vertex is one evaluation of the body's section closure at a frozen
// (u, v): for a wing, planform.AirfoilCoordsToXyz(u, airfoil(u).Evaluate(v)).
// Everything that chooses the (u, v) and connects the vertices -- the station
// refinement, the ring parameter sets, the strips and caps -- is a discrete
// decision made once in double; only the formulas here are evaluated again
// in Dual<N>, with the parameters' derivative slots seeded, to obtain
// dx/dp exactly. The classes mirror nurbs.cpp and wing_model.cpp line for
// line (the comments there explain the mathematics); any change to those
// must be made here as well, and tests/wing_ad_check.cpp holds the two to
// each other and to central differences.
//
// Scope of phase 1: clamped NURBS curves on a FROZEN knot vector (poles and
// weights in T), the three planform kinds, the section placement. The
// airfoil at a station is a constant (its poles are not yet parameters),
// so the section's 2-D points come in as doubles. Parameter solvers that
// the value path contains (NURBSPlanform::ValueAtEta's Newton inverse) are
// solved in double and their derivative recovered by the implicit function
// theorem, not by tracing the iteration.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "aerotelic/dual.hpp"
#include "aerotelic/mat.hpp"
#include "aerotelic/nurbs.hpp"
#include "aerotelic/wing_model.hpp"

namespace aerotelic::ad {

// The templates below call sqrt / sin / cos / tan / isfinite unqualified so
// that T = Dual<N> finds dual.hpp's and T = double finds the standard ones.
using std::sqrt;
using std::sin;
using std::cos;
using std::tan;
using std::isfinite;

constexpr double kPiAd = 3.14159265358979323846;

template <class T> struct Vec3T {
	T x{}, y{}, z{};
};

template <class T> Vec3T<T> Cross(const Vec3T<T>& a, const Vec3T<T>& b) {
	return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

// A dense row-major matrix of T: the shape of Mat (mat.hpp) with the
// operations the value path needs.
template <class T> class MatT {
public:
	MatT() = default;
	MatT(int rows, int cols) : rows_(rows), cols_(cols), data_(static_cast<size_t>(rows) * cols) {}
	explicit MatT(const Mat& m) : rows_(m.rows()), cols_(m.cols()), data_(static_cast<size_t>(m.rows()) * m.cols()) {
		for (int i = 0; i < rows_; ++i) for (int j = 0; j < cols_; ++j) (*this)(i, j) = T(m(i, j));
	}
	int rows() const { return rows_; }
	int cols() const { return cols_; }
	T& operator()(int i, int j) { return data_[static_cast<size_t>(i) * cols_ + j]; }
	const T& operator()(int i, int j) const { return data_[static_cast<size_t>(i) * cols_ + j]; }

private:
	int rows_ = 0, cols_ = 0;
	std::vector<T> data_;
};

// A clamped rational B-spline on a frozen knot vector, poles and weights in
// T: NurbsCurve::Evaluate / Derivative (nurbs.cpp, Piegl & Tiller A2.1,
// A2.2, A4.1 and the hodograph) over the scalar type. The parameter may be
// a T too (a parameter that itself depends on the design, as the inverse
// in ValueAtEta does); the knot span is chosen from its value.
template <class T> struct NurbsEvalT {
	int degree = 0;
	std::vector<double> knots;   // the full clamped knot vector
	MatT<T> poles;               // (n, d), unweighted
	std::vector<T> weights;      // n

	// From a live curve: its knots (frozen), poles and weights. Throws on a
	// periodic curve (none of the planform laws is one).
	static NurbsEvalT From(const NurbsCurve& curve) {
		if (curve.periodic()) throw std::invalid_argument("geometry_ad: a periodic curve is not differentiated yet");
		NurbsEvalT e;
		e.degree = curve.degree();
		auto [values, counts] = curve.GetUniqueKnots();
		for (size_t i = 0; i < values.size(); ++i) for (int k = 0; k < counts[i]; ++k) e.knots.push_back(values[i]);
		e.poles = MatT<T>(curve.poles());
		for (double w : curve.weights()) e.weights.push_back(T(w));
		return e;
	}

	int n_poles() const { return poles.rows(); }
	int dim() const { return poles.cols(); }

	// The homogeneous poles (nurbs.cpp Homogeneous).
	MatT<T> Homogeneous() const {
		const int n = poles.rows(), d = poles.cols();
		MatT<T> out(n, d + 1);
		for (int i = 0; i < n; ++i) {
			for (int j = 0; j < d; ++j) out(i, j) = poles(i, j) * weights[i];
			out(i, d) = weights[i];
		}
		return out;
	}

	// SpansAndBasis: the span of u in U and the p + 1 non-zero basis functions.
	static void SpansAndBasis(const T& u, const std::vector<double>& U, int p, int& span, std::vector<T>& N) {
		const int n = static_cast<int>(U.size()) - p - 2;
		const int raw = static_cast<int>(std::upper_bound(U.begin(), U.end(), Value(u)) - U.begin()) - 1;
		span = std::clamp(raw, p, n);
		N.assign(p + 1, T(0.0));
		std::vector<T> left(p + 1, T(0.0)), right(p + 1, T(0.0));
		N[0] = T(1.0);
		for (int j = 1; j <= p; ++j) {
			left[j] = u - U[span + 1 - j];
			right[j] = U[span + j] - u;
			T saved(0.0);
			for (int r = 0; r < j; ++r) {
				const T temp = N[r] / (right[r + 1] + left[j - r]);
				N[r] = saved + right[r + 1] * temp;
				saved = left[j - r] * temp;
			}
			N[j] = saved;
		}
	}

	static std::vector<T> EvalSpline(const T& u, const std::vector<double>& U, int p, const MatT<T>& ctrl) {
		int span;
		std::vector<T> N;
		SpansAndBasis(u, U, p, span, N);
		std::vector<T> out(ctrl.cols(), T(0.0));
		for (int j = 0; j <= p; ++j) {
			const int idx = span - p + j;
			for (int c = 0; c < ctrl.cols(); ++c) out[c] += N[j] * ctrl(idx, c);
		}
		return out;
	}

	std::vector<T> Evaluate(const T& u) const {
		const std::vector<T> Cw = EvalSpline(u, knots, degree, Homogeneous());
		const T w = Cw.back();
		std::vector<T> C(Cw.size() - 1);
		for (size_t i = 0; i < C.size(); ++i) C[i] = Cw[i] / w;
		return C;
	}

	// ClampedNurbsCurve::Hodograph: the homogeneous poles of the derivative curve.
	MatT<T> Hodograph(const MatT<T>& Pw) const {
		const int p = degree, n = Pw.rows(), d = Pw.cols();
		MatT<T> Qw(std::max(n - 1, 0), d);
		for (int i = 0; i < n - 1; ++i) {
			const double span_w = knots[p + 1 + i] - knots[1 + i];
			for (int c = 0; c < d; ++c) {
				const T v = (Pw(i + 1, c) - Pw(i, c)) * (static_cast<double>(p) / span_w);
				Qw(i, c) = isfinite(v) ? v : T(0.0);
			}
		}
		return Qw;
	}

	std::vector<T> Derivative(const T& u) const {
		const MatT<T> Pw = Homogeneous();
		const std::vector<T> Cw = EvalSpline(u, knots, degree, Pw);
		const T w = Cw.back();
		std::vector<T> C(Cw.size() - 1);
		for (size_t i = 0; i < C.size(); ++i) C[i] = Cw[i] / w;
		const MatT<T> Qw = Hodograph(Pw);
		const std::vector<double> Einner(knots.begin() + 1, knots.end() - 1);
		const std::vector<T> dCw = EvalSpline(u, Einner, degree - 1, Qw);
		std::vector<T> dC(dCw.size() - 1);
		for (size_t i = 0; i < dC.size(); ++i) dC[i] = (dCw[i] - dCw.back() * C[i]) / w;
		return dC;
	}
};

// AirfoilToCrossSection (wing_model.cpp): the chord-scaled airfoil-space
// point rotated by the twist and placed along x_prime / z_prime at
// rotation_xyz. The 2-D points are constants (doubles).
template <class T> MatT<T> AirfoilToCrossSection(const MatT<T>& airfoil_coords, const T& twist_angle_deg, const T& chord, const T& rotation_fraction,
	const Vec3T<T>& rotation_xyz, const Vec3T<T>& x_prime, const Vec3T<T>& z_prime) {
	const T twist_rad = twist_angle_deg * (kPiAd / 180.0);
	const T ct = cos(twist_rad), st = sin(twist_rad);
	const int n = airfoil_coords.rows();
	MatT<T> out(n, 3);
	for (int i = 0; i < n; ++i) {
		const T nx = chord * (airfoil_coords(i, 0) - rotation_fraction);
		const T ny = chord * airfoil_coords(i, 1);
		const T rx = ct * nx + st * ny;
		const T ry = -st * nx + ct * ny;
		out(i, 0) = rx * x_prime.x + ry * z_prime.x + rotation_xyz.x;
		out(i, 1) = rx * x_prime.y + ry * z_prime.y + rotation_xyz.y;
		out(i, 2) = rx * x_prime.z + ry * z_prime.z + rotation_xyz.z;
	}
	return out;
}

// The planform laws over T: TrapPlanform / TrapTaperPlanform /
// DoubleTrapPlanform / NURBSPlanform::AirfoilCoordsToXyz (wing_model.cpp)
// with every scalar field and every curve pole and weight a T. Built from
// the live Planform (the value point); the caller then seeds derivative
// slots through ScalarRef(). The live curves are kept for the Newton
// inverses, which run in double.
template <class T> struct PlanformEvalT {
	std::string type;   // "standard" | "taper" | "double_trap" | "nurbs"
	T semi_span, root_chord, tip_chord, sweep_angle, sweep_fraction, rotation_fraction;
	T kink_fraction, leading_edge_sweep_angle, trailing_edge_sweep_angle;
	NurbsEvalT<T> twist_curve, dihedral_curve;
	std::optional<NurbsEvalT<T>> le_curve, te_curve;
	const NurbsCurve* twist_ref = nullptr;
	const NurbsCurve* le_ref = nullptr;
	const NurbsCurve* te_ref = nullptr;
	// Interior knots that the live curve derived from its poles (a
	// DihedralCurve's chord-length knots): frozen here, so the derivative
	// neglects the knots' own motion. Named for the caller's notes.
	std::vector<std::string> frozen_knot_notes;

	static PlanformEvalT From(const Planform& pf) {
		const PlanformSpec spec = pf.Serialize();
		PlanformEvalT e;
		e.type = spec.type;
		e.semi_span = T(spec.semi_span);
		e.root_chord = T(spec.root_chord);
		e.tip_chord = T(spec.tip_chord);
		e.sweep_angle = T(spec.sweep_angle);
		e.sweep_fraction = T(spec.sweep_fraction);
		e.rotation_fraction = T(spec.rotation_fraction);
		e.kink_fraction = T(spec.kink_fraction);
		e.leading_edge_sweep_angle = T(spec.leading_edge_sweep_angle);
		e.trailing_edge_sweep_angle = T(spec.trailing_edge_sweep_angle);
		e.twist_curve = NurbsEvalT<T>::From(pf.TwistCurveRef());
		e.dihedral_curve = NurbsEvalT<T>::From(pf.DihedralCurveRef());
		e.twist_ref = &pf.TwistCurveRef();
		if (!spec.dihedral_curve.interior_knots && pf.DihedralCurveRef().n_poles() > pf.DihedralCurveRef().degree() + 1)
			e.frozen_knot_notes.push_back("dihedral_curve: interior knots follow the poles' chord lengths and are held frozen in the derivative");
		if (const auto* np = dynamic_cast<const NURBSPlanform*>(&pf)) {
			e.le_curve = NurbsEvalT<T>::From(np->le_curve());
			e.te_curve = NurbsEvalT<T>::From(np->te_curve());
			e.le_ref = &np->le_curve();
			e.te_ref = &np->te_curve();
		}
		return e;
	}

	// The scalar a parameter path names, or nullptr: "semi_span", "root_chord",
	// "tip_chord", "sweep_angle", "sweep_fraction", "rotation_fraction",
	// "kink_fraction", "leading_edge_sweep_angle", "trailing_edge_sweep_angle",
	// "<twist|dihedral|le|te>_curve.poles[i][j]", "<...>_curve.weights[i]".
	T* ScalarRef(const std::string& path) {
		if (path == "semi_span") return &semi_span;
		if (path == "root_chord") return &root_chord;
		if (path == "tip_chord") return &tip_chord;
		if (path == "sweep_angle") return &sweep_angle;
		if (path == "sweep_fraction") return &sweep_fraction;
		if (path == "rotation_fraction") return &rotation_fraction;
		if (path == "kink_fraction") return &kink_fraction;
		if (path == "leading_edge_sweep_angle") return &leading_edge_sweep_angle;
		if (path == "trailing_edge_sweep_angle") return &trailing_edge_sweep_angle;
		const size_t dot = path.find('.');
		if (dot == std::string::npos) return nullptr;
		const std::string curve = path.substr(0, dot), rest = path.substr(dot + 1);
		NurbsEvalT<T>* c = nullptr;
		if (curve == "twist_curve") c = &twist_curve;
		else if (curve == "dihedral_curve") c = &dihedral_curve;
		else if (curve == "le_curve" && le_curve) c = &*le_curve;
		else if (curve == "te_curve" && te_curve) c = &*te_curve;
		if (c == nullptr) return nullptr;
		int i = -1, j = -1;
		if (rest.rfind("poles[", 0) == 0) {
			if (std::sscanf(rest.c_str(), "poles[%d][%d]", &i, &j) != 2) return nullptr;
			if (i < 0 || i >= c->poles.rows() || j < 0 || j >= c->poles.cols()) return nullptr;
			return &c->poles(i, j);
		}
		if (rest.rfind("weights[", 0) == 0) {
			if (std::sscanf(rest.c_str(), "weights[%d]", &i) != 1) return nullptr;
			if (i < 0 || i >= static_cast<int>(c->weights.size())) return nullptr;
			return &c->weights[i];
		}
		return nullptr;
	}

	// DoubleTrapPlanform::ChordAt.
	T ChordAtDoubleTrap(const T& eta) const {
		const T tip_le = semi_span * tan(leading_edge_sweep_angle * (kPiAd / 180.0));
		const T kink_le = kink_fraction * tip_le;
		const T kink_te = root_chord + kink_fraction * semi_span * tan(trailing_edge_sweep_angle * (kPiAd / 180.0));
		const T kink_chord = kink_te - kink_le;
		if (Value(eta) < Value(kink_fraction)) {
			const T t = eta / kink_fraction;
			return root_chord * (1.0 - t) + kink_chord * t;
		}
		const T t = (eta - kink_fraction) / (1.0 - kink_fraction);
		return kink_chord * (1.0 - t) + tip_chord * t;
	}

	// NURBSPlanform::ValueAtEta: channel 1 of the curve where channel 0 equals
	// eta. The parameter t* with x(t*) = eta is found in double exactly as
	// the model does (Newton from eta, then from a sampled start; the final
	// fallback is the sampled interpolant, a constant here); its derivative
	// comes from the implicit function theorem, dt*/dp = (d eta - dx/dp|t*) / x'(t*).
	T ValueAtEta(const NurbsEvalT<T>& curve, const NurbsCurve& ref, const T& eta) const {
		const double ev = Value(eta);
		if (ev <= 0.0) return curve.poles(0, 1);
		const int n = curve.n_poles();
		if (ev >= 1.0) return curve.poles(n - 1, 1);
		std::optional<double> s = ref.Inverse(0, ev, ev);
		if (!s || !(*s >= 0.0 && *s <= 1.0)) {
			const Mat pts = ref.Sample(200);
			std::vector<double> x(pts.rows()), sgrid(pts.rows());
			for (int i = 0; i < pts.rows(); ++i) { x[i] = pts(i, 0); sgrid[i] = static_cast<double>(i) / (pts.rows() - 1); }
			double s0 = sgrid.back();
			if (ev <= x.front()) s0 = sgrid.front();
			else {
				for (size_t i = 0; i + 1 < x.size(); ++i) {
					if (ev >= x[i] && ev <= x[i + 1]) { const double t = (ev - x[i]) / (x[i + 1] - x[i]); s0 = sgrid[i] + t * (sgrid[i + 1] - sgrid[i]); break; }
				}
			}
			s = ref.Inverse(0, ev, s0);
			if (!s || !(*s >= 0.0 && *s <= 1.0)) return T(ref.ZAtEta(ev)[1]);
		}
		const T ts(*s);
		const std::vector<T> X = curve.Evaluate(ts);
		const std::vector<T> dX = curve.Derivative(ts);
		const double dxdt = Value(dX[0]);
		if (std::fabs(dxdt) < 1e-300) return X[1];
		// t* as a T: its value is the solved parameter, its derivative the implicit one.
		const T residual = eta - X[0];
		const T tstar = ts + (residual - Value(residual)) / dxdt;
		return curve.Evaluate(tstar)[1];
	}

	// The section at station s: the planform's AirfoilCoordsToXyz over T.
	// The station and the 2-D points may carry derivatives too: a station
	// that is a seed at a parameter (a double-trapezoid's kink) moves with
	// it, and the blended airfoil there moves along the span with it.
	MatT<T> AirfoilCoordsToXyz(double s, const Mat& airfoil_coords) const {
		return AirfoilCoordsToXyz(T(s), MatT<T>(airfoil_coords));
	}
	MatT<T> AirfoilCoordsToXyz(const T& ts, const MatT<T>& airfoil_coords) const {
		if (airfoil_coords.cols() != 2) throw std::invalid_argument("geometry_ad: airfoil coords should contain 2-D points");
		const std::vector<T> eta_yz = dihedral_curve.Evaluate(ts);
		const T eta = eta_yz[0];
		T chord, x_rot, twist_deg;
		if (type == "nurbs") {
			if (!le_curve || !te_curve || le_ref == nullptr || te_ref == nullptr || twist_ref == nullptr)
				throw std::invalid_argument("geometry_ad: a NURBS planform without its curves");
			const T x_le = ValueAtEta(*le_curve, *le_ref, eta);
			chord = ValueAtEta(*te_curve, *te_ref, eta) - x_le;
			x_rot = x_le + rotation_fraction * chord;
			twist_deg = ValueAtEta(twist_curve, *twist_ref, eta);
		} else if (type == "double_trap") {
			const T tip_le = semi_span * tan(leading_edge_sweep_angle * (kPiAd / 180.0));
			const T le = eta * tip_le;
			chord = ChordAtDoubleTrap(eta);
			x_rot = le + rotation_fraction * chord;
			twist_deg = twist_curve.Evaluate(ts)[1];
		} else {
			const T root_sweep_point = root_chord * sweep_fraction;
			const T tip_sweep_point = root_sweep_point + eta * semi_span * tan(sweep_angle * (kPiAd / 180.0));
			chord = root_chord * (1.0 - eta) + tip_chord * eta;
			const T le = tip_sweep_point - sweep_fraction * chord;
			x_rot = le + rotation_fraction * chord;
			twist_deg = twist_curve.Evaluate(ts)[1];
		}
		const Vec3T<T> rotation_xyz{x_rot, eta * semi_span, eta_yz[1] * semi_span};
		const std::vector<T> d = dihedral_curve.Derivative(ts);
		const T norm = sqrt(d[0] * d[0] + d[1] * d[1]);
		const Vec3T<T> y_prime{T(0.0), d[0] / norm, d[1] / norm};
		const Vec3T<T> x_prime{T(1.0), T(0.0), T(0.0)};
		const Vec3T<T> z_prime = Cross(x_prime, y_prime);
		return AirfoilToCrossSection(airfoil_coords, twist_deg, chord, rotation_fraction, rotation_xyz, x_prime, z_prime);
	}
};

} // namespace aerotelic::ad
