#include "aerotelic/wing_sensitivity.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>

#include "aerotelic/airfoil.hpp"
#include "aerotelic/geometry_ad.hpp"

namespace aerotelic {

namespace {

// Derivative slots per dual: parameters are evaluated in batches of this many.
constexpr int kSlots = 8;

double RoundKey(double x) { return std::round(x * 1e12) / 1e12; }

// The scalar a path names in a PlanformSpec, or nullptr.
double* SpecScalar(PlanformSpec& spec, const std::string& path) {
	if (path == "semi_span") return &spec.semi_span;
	if (path == "root_chord") return &spec.root_chord;
	if (path == "tip_chord") return &spec.tip_chord;
	if (path == "sweep_angle") return &spec.sweep_angle;
	if (path == "sweep_fraction") return &spec.sweep_fraction;
	if (path == "rotation_fraction") return &spec.rotation_fraction;
	if (path == "kink_fraction") return &spec.kink_fraction;
	if (path == "leading_edge_sweep_angle") return &spec.leading_edge_sweep_angle;
	if (path == "trailing_edge_sweep_angle") return &spec.trailing_edge_sweep_angle;
	const size_t dot = path.find('.');
	if (dot == std::string::npos) return nullptr;
	const std::string curve = path.substr(0, dot), rest = path.substr(dot + 1);
	NurbsSpec* c = nullptr;
	if (curve == "twist_curve") c = &spec.twist_curve;
	else if (curve == "dihedral_curve") c = &spec.dihedral_curve;
	else if (curve == "le_curve" && spec.le_curve) c = &*spec.le_curve;
	else if (curve == "te_curve" && spec.te_curve) c = &*spec.te_curve;
	if (c == nullptr) return nullptr;
	int i = -1, j = -1;
	if (rest.rfind("poles[", 0) == 0) {
		if (std::sscanf(rest.c_str(), "poles[%d][%d]", &i, &j) != 2) return nullptr;
		if (i < 0 || i >= c->poles.rows() || j < 0 || j >= c->poles.cols()) return nullptr;
		return &c->poles(i, j);
	}
	if (rest.rfind("weights[", 0) == 0) {
		if (std::sscanf(rest.c_str(), "weights[%d]", &i) != 1) return nullptr;
		if (!c->weights) c->weights = std::vector<double>(c->poles.rows(), 1.0);
		if (i < 0 || i >= static_cast<int>(c->weights->size())) return nullptr;
		return &(*c->weights)[i];
	}
	return nullptr;
}

} // namespace

bool PlanformSpecValue(const PlanformSpec& spec, const std::string& path, double& out) {
	PlanformSpec copy = spec;
	const double* p = SpecScalar(copy, path);
	if (p == nullptr) return false;
	out = *p;
	return true;
}

bool PerturbPlanformSpec(PlanformSpec& spec, const std::string& path, double delta) {
	double* p = SpecScalar(spec, path);
	if (p == nullptr) return false;
	*p += delta;
	return true;
}

WingMeshJacobian WingMeshSensitivity(const WingModel& wing, const std::vector<std::string>& parameters, double tolerance, double s_min, double s_max) {
	using D = Dual<kSlots>;
	WingMeshJacobian J;
	J.parameters = parameters;

	// The mesh and its frozen grid.
	J.mesh = wing.BuildMesh(tolerance, s_min, s_max, &J.rings);
	const size_t nv = J.mesh.vertices.size();
	J.d_vertex.assign(parameters.size(), std::vector<Vec3>(nv, Vec3{0.0, 0.0, 0.0}));
	J.covered.assign(nv, 0);

	// Every parameter must name a scalar before any work is done.
	{
		ad::PlanformEvalT<double> probe = ad::PlanformEvalT<double>::From(wing.planform());
		for (const std::string& p : parameters) {
			if (probe.ScalarRef(p) == nullptr) throw std::invalid_argument("WingMeshSensitivity: unknown planform parameter '" + p + "'");
		}
		for (const std::string& n : probe.frozen_knot_notes) J.notes.push_back(n);
	}

	// One blended airfoil per station, as BuildMesh keeps them.
	std::map<double, std::shared_ptr<Airfoil>> airfoils;
	auto airfoil_at = [&](double s) -> const Airfoil& {
		const double key = RoundKey(s);
		auto it = airfoils.find(key);
		if (it == airfoils.end()) it = airfoils.emplace(key, wing.AirfoilAt(s)).first;
		return *it->second;
	};
	// The sections, sorted: the blend's derivative along the span at a station
	// that moves with a parameter. AirfoilAt blends the two sections around s
	// linearly in w = (s - lo.s) / (hi.s - lo.s) (common knots, unit-weight
	// poles blended, so the point at parameter v is linear in w and the two
	// end curves evaluated at v give its slope exactly). At a user section the
	// forward neighbour's side is taken.
	std::vector<WingSection> secs = wing.sections();
	std::sort(secs.begin(), secs.end(), [](const WingSection& a, const WingSection& b) { return a.s < b.s; });
	auto blend_slope = [&](double s, const std::vector<double>& v) -> Mat {
		Mat slope(static_cast<int>(v.size()), 2, 0.0);
		if (secs.size() < 2) return slope;
		const WingSection* lo = nullptr;
		const WingSection* hi = nullptr;
		for (size_t i = 0; i + 1 < secs.size(); ++i) {
			if (s >= secs[i].s - 1e-9 && s < secs[i + 1].s - 1e-9) { lo = &secs[i]; hi = &secs[i + 1]; break; }
		}
		if (lo == nullptr) { lo = &secs[secs.size() - 2]; hi = &secs.back(); }
		if (!(hi->s > lo->s)) return slope;
		const Mat a = lo->airfoil->nurbs_curve().Evaluate(v), b = hi->airfoil->nurbs_curve().Evaluate(v);
		const double dw = 1.0 / (hi->s - lo->s);
		for (int i = 0; i < slope.rows(); ++i) for (int c = 0; c < 2; ++c) slope(i, c) = (b(i, c) - a(i, c)) * dw;
		return slope;
	};
	const bool double_trap = wing.planform().IsDoubleTrap();
	const double kink = wing.planform().KinkFraction();
	bool weighted_airfoil = false;
	for (const WingSection& sec : secs) for (double w : sec.airfoil->nurbs_curve().weights()) if (std::fabs(w - 1.0) > 1e-12) weighted_airfoil = true;
	if (weighted_airfoil && double_trap) J.notes.push_back("a rational airfoil: the blend's slope along the span at the kink station is taken as if the weights were one");

	// Which ring, and which position on it, speaks for each vertex: the first
	// that names it (a vertex two rings share -- a knife edge, an apex -- keeps
	// the first ring's derivative, as AssignLoftParameters keeps its parameters).
	std::vector<int> owner_ring(nv, -1), owner_pos(nv, -1);
	for (size_t i = 0; i < J.rings.rings.size() && i < J.rings.u.size(); ++i) {
		const std::vector<int>& ring = J.rings.rings[i];
		const std::vector<double>* rv = i < J.rings.ring_v.size() ? &J.rings.ring_v[i] : nullptr;
		if (rv == nullptr || rv->size() != ring.size()) continue;
		for (size_t k = 0; k < ring.size(); ++k) {
			const int idx = ring[k];
			if (idx < 0 || static_cast<size_t>(idx) >= nv || owner_ring[idx] >= 0) continue;
			owner_ring[idx] = static_cast<int>(i);
			owner_pos[idx] = static_cast<int>(k);
			J.covered[idx] = 1;
		}
	}
	for (size_t i = 0; i < nv; ++i) if (!J.covered[i]) ++J.uncovered;

	for (size_t first = 0; first < parameters.size(); first += kSlots) {
		const int n_batch = static_cast<int>(std::min<size_t>(kSlots, parameters.size() - first));
		ad::PlanformEvalT<D> pf = ad::PlanformEvalT<D>::From(wing.planform());
		for (int k = 0; k < n_batch; ++k) {
			D* slot = pf.ScalarRef(parameters[first + k]);
			slot->d[k] = 1.0;
		}
		for (size_t i = 0; i < J.rings.rings.size() && i < J.rings.u.size(); ++i) {
			const double u = J.rings.u[i];
			const std::vector<int>& ring = J.rings.rings[i];
			const std::vector<double>* rv = i < J.rings.ring_v.size() ? &J.rings.ring_v[i] : nullptr;
			if (rv == nullptr || rv->size() != ring.size()) continue;
			const Mat pts2 = airfoil_at(u).nurbs_curve().Evaluate(*rv);
			// The station as a dual: a seed at a parameter carries that parameter's
			// derivative (the kink of a double trapezoid), and the section's 2-D
			// points then move along the span with it.
			D s(u);
			ad::MatT<D> pts2_t(pts2);
			if (double_trap && std::fabs(u - kink) <= 1e-9) {
				s = pf.kink_fraction;
				const Mat slope = blend_slope(u, *rv);
				const D ds = s - Value(s);
				for (int r = 0; r < pts2_t.rows(); ++r) for (int c = 0; c < 2; ++c) pts2_t(r, c) = pts2(r, c) + slope(r, c) * ds;
			}
			const ad::MatT<D> xyz = pf.AirfoilCoordsToXyz(s, pts2_t);
			for (size_t k = 0; k < ring.size(); ++k) {
				const int idx = ring[k];
				if (idx < 0 || static_cast<size_t>(idx) >= nv) continue;
				if (owner_ring[idx] != static_cast<int>(i) || owner_pos[idx] != static_cast<int>(k)) continue;
				const int row = static_cast<int>(k);
				if (first == 0) {
					const Vec3& m = J.mesh.vertices[idx];
					const double mis = std::max({std::fabs(Value(xyz(row, 0)) - m.x), std::fabs(Value(xyz(row, 1)) - m.y), std::fabs(Value(xyz(row, 2)) - m.z)});
					J.max_value_mismatch = std::max(J.max_value_mismatch, mis);
				}
				for (int c = 0; c < n_batch; ++c) {
					Vec3& d = J.d_vertex[first + c][idx];
					d.x = xyz(row, 0).d[c];
					d.y = xyz(row, 1).d[c];
					d.z = xyz(row, 2).d[c];
				}
			}
		}
	}
	return J;
}

WingMeshJacobian WingAeroMeshSensitivity(const WingModel& wing, const std::vector<std::string>& parameters, double tolerance,
	std::vector<std::vector<Vec3>>* trailing_edges, double hinge_blend, const AeroLoftGrid* frozen) {
	using D = Dual<kSlots>;
	WingMeshJacobian J;
	J.parameters = parameters;

	// The aero copy and its frozen grid (prescribed, when the caller has one).
	AeroLoftInfo info;
	NamedMesh aero = wing.BuildAeroMesh(tolerance, trailing_edges, &J.notes, hinge_blend, &info, frozen);
	J.mesh = std::move(aero.mesh);
	J.rings = info.rings;
	const size_t nv = J.mesh.vertices.size();
	const size_t n_star = static_cast<size_t>(std::max(info.n_starboard, 0));
	J.d_vertex.assign(parameters.size(), std::vector<Vec3>(nv, Vec3{0.0, 0.0, 0.0}));
	J.covered.assign(nv, 0);

	{
		ad::PlanformEvalT<double> probe = ad::PlanformEvalT<double>::From(wing.planform());
		for (const std::string& p : parameters) {
			if (probe.ScalarRef(p) == nullptr) throw std::invalid_argument("WingAeroMeshSensitivity: unknown planform parameter '" + p + "'");
		}
		for (const std::string& n : probe.frozen_knot_notes) J.notes.push_back(n);
	}
	bool any_deflected = false;
	for (const FlapSpec& f : wing.flaps) if (f.deflection_deg != 0.0) any_deflected = true;
	if (any_deflected) J.notes.push_back("a deflected flap: its section cut (the gap over the local chord) is held frozen in the derivative");
	if (info.bay_end > 0.0) J.notes.push_back("a root bay to eta " + std::to_string(info.bay_end) + ": the bay's end station is held frozen in the derivative");

	// The 2-D section closure, the same one the loft evaluated.
	std::function<Mat(double, const std::vector<double>&)> section2d = wing.AeroSection2DFunction(hinge_blend);

	// The sections, sorted, for the kink station's blend slope (as in
	// WingMeshSensitivity).
	std::vector<WingSection> secs = wing.sections();
	std::sort(secs.begin(), secs.end(), [](const WingSection& a, const WingSection& b) { return a.s < b.s; });
	auto blend_slope = [&](double s, const std::vector<double>& v) -> Mat {
		Mat slope(static_cast<int>(v.size()), 2, 0.0);
		if (secs.size() < 2) return slope;
		const WingSection* lo = nullptr;
		const WingSection* hi = nullptr;
		for (size_t i = 0; i + 1 < secs.size(); ++i) {
			if (s >= secs[i].s - 1e-9 && s < secs[i + 1].s - 1e-9) { lo = &secs[i]; hi = &secs[i + 1]; break; }
		}
		if (lo == nullptr) { lo = &secs[secs.size() - 2]; hi = &secs.back(); }
		if (!(hi->s > lo->s)) return slope;
		const Mat a = lo->airfoil->nurbs_curve().Evaluate(v), b = hi->airfoil->nurbs_curve().Evaluate(v);
		const double dw = 1.0 / (hi->s - lo->s);
		for (int i = 0; i < slope.rows(); ++i) for (int c = 0; c < 2; ++c) slope(i, c) = (b(i, c) - a(i, c)) * dw;
		return slope;
	};
	const bool double_trap = wing.planform().IsDoubleTrap();
	const double kink = wing.planform().KinkFraction();

	// The ring, and the position on it, that speaks for each starboard vertex.
	std::vector<int> owner_ring(nv, -1), owner_pos(nv, -1);
	for (size_t i = 0; i < J.rings.rings.size() && i < J.rings.u.size(); ++i) {
		const std::vector<int>& ring = J.rings.rings[i];
		const std::vector<double>* rv = i < J.rings.ring_v.size() ? &J.rings.ring_v[i] : nullptr;
		if (rv == nullptr || rv->size() != ring.size()) continue;
		for (size_t k = 0; k < ring.size(); ++k) {
			const int idx = ring[k];
			if (idx < 0 || static_cast<size_t>(idx) >= n_star || owner_ring[idx] >= 0) continue;
			owner_ring[idx] = static_cast<int>(i);
			owner_pos[idx] = static_cast<int>(k);
			J.covered[idx] = 1;
		}
	}
	// The port half: covered where its source is.
	for (size_t i = n_star; i < nv; ++i) {
		const int src = i < info.port_source.size() ? info.port_source[i] : -1;
		if (src >= 0 && static_cast<size_t>(src) < n_star && J.covered[src]) J.covered[i] = 1;
	}
	for (size_t i = 0; i < nv; ++i) if (!J.covered[i]) ++J.uncovered;

	const double b = info.bay_end;
	for (size_t first = 0; first < parameters.size(); first += kSlots) {
		const int n_batch = static_cast<int>(std::min<size_t>(kSlots, parameters.size() - first));
		ad::PlanformEvalT<D> pf = ad::PlanformEvalT<D>::From(wing.planform());
		for (int k = 0; k < n_batch; ++k) {
			D* slot = pf.ScalarRef(parameters[first + k]);
			slot->d[k] = 1.0;
		}
		for (size_t i = 0; i < J.rings.rings.size() && i < J.rings.u.size(); ++i) {
			const double u = J.rings.u[i];
			const std::vector<int>& ring = J.rings.rings[i];
			const std::vector<double>* rv = i < J.rings.ring_v.size() ? &J.rings.ring_v[i] : nullptr;
			if (rv == nullptr || rv->size() != ring.size()) continue;
			ad::MatT<D> xyz;
			if (b > 0.0 && u < b) {
				// The root bay: the derived section (y dropped) ruled to the
				// section at the bay's end; w = u / b with b frozen.
				const Mat p0 = section2d(0.0, *rv), pb = section2d(b, *rv);
				ad::MatT<D> a = pf.AirfoilCoordsToXyz(D(0.0), ad::MatT<D>(p0));
				const ad::MatT<D> e = pf.AirfoilCoordsToXyz(D(b), ad::MatT<D>(pb));
				const double w = std::clamp(u / b, 0.0, 1.0);
				xyz = ad::MatT<D>(a.rows(), 3);
				for (int r = 0; r < a.rows(); ++r) {
					a(r, 1) = D(0.0);
					for (int c = 0; c < 3; ++c) xyz(r, c) = a(r, c) * (1.0 - w) + e(r, c) * w;
				}
			} else {
				const Mat pts2 = section2d(u, *rv);
				D s(u);
				ad::MatT<D> pts2_t(pts2);
				if (double_trap && std::fabs(u - kink) <= 1e-9) {
					s = pf.kink_fraction;
					const Mat slope = blend_slope(u, *rv);
					const D ds = s - Value(s);
					for (int r = 0; r < pts2_t.rows(); ++r) for (int c = 0; c < 2; ++c) pts2_t(r, c) = pts2(r, c) + slope(r, c) * ds;
				}
				xyz = pf.AirfoilCoordsToXyz(s, pts2_t);
			}
			for (size_t k = 0; k < ring.size(); ++k) {
				const int idx = ring[k];
				if (idx < 0 || static_cast<size_t>(idx) >= n_star) continue;
				if (owner_ring[idx] != static_cast<int>(i) || owner_pos[idx] != static_cast<int>(k)) continue;
				const int row = static_cast<int>(k);
				const Vec3& m = J.mesh.vertices[idx];
				if (first == 0) {
					const double mis = std::max({std::fabs(Value(xyz(row, 0)) - m.x), std::fabs(Value(xyz(row, 1)) - m.y), std::fabs(Value(xyz(row, 2)) - m.z)});
					J.max_value_mismatch = std::max(J.max_value_mismatch, mis);
				}
				for (int c = 0; c < n_batch; ++c) {
					Vec3& d = J.d_vertex[first + c][idx];
					d.x = xyz(row, 0).d[c];
					// A vertex snapped onto the symmetry plane stays there.
					d.y = (wing.symmetric && m.y == 0.0) ? 0.0 : xyz(row, 1).d[c];
					d.z = xyz(row, 2).d[c];
				}
			}
		}
	}
	// The port half's rows: the source's with y negated.
	for (size_t i = n_star; i < nv; ++i) {
		const int src = i < info.port_source.size() ? info.port_source[i] : -1;
		if (src < 0 || static_cast<size_t>(src) >= n_star) continue;
		for (size_t p = 0; p < parameters.size(); ++p) {
			Vec3 d = J.d_vertex[p][src];
			d.y = -d.y;
			J.d_vertex[p][i] = d;
		}
	}
	return J;
}

} // namespace aerotelic
