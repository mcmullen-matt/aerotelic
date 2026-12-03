#include "aerotelic/load_cases.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace aerotelic {

double VnDiagramSpec::StallSpeed(double cl, double n, double density, double weight, double area) {
	const double denom = density * cl * area;
	if (!(weight > 0.0) || !(std::fabs(denom) > 0.0)) return 0.0;
	const double v2 = 2.0 * n * weight / denom;
	return v2 > 0.0 ? std::sqrt(v2) : 0.0;
}

VnSpeeds ResolveVnSpeeds(const VnDiagramSpec& vn, double weight, double area, double k_override) {
	VnSpeeds s;
	s.v_a = VnDiagramSpec::StallSpeed(vn.cl_max, vn.n_max, vn.density, weight, area);
	// The negative stall boundary: n_min < 0 and cl_min < 0, so n/cl > 0.
	s.v_a_negative = VnDiagramSpec::StallSpeed(vn.cl_min, vn.n_min, vn.density, weight, area);
	s.v_ne = vn.speeds_from_va ? vn.v_ne_ratio * s.v_a : vn.v_ne;
	s.v_d = vn.speeds_from_va ? vn.v_d_ratio * s.v_a : s.v_ne;
	double k = k_override > 0.0 ? k_override : vn.v_c_k;
	k = std::clamp(k, vn.v_c_k_min, vn.v_c_k_max);
	s.k_c = k;
	s.v_c = k * s.v_a;
	if (s.v_ne > 0.0 && s.v_c > s.v_ne) s.v_c = s.v_ne;   // never cruise past V_ne
	return s;
}

ResolvedAeroCase ResolveAeroCase(const AeroLoadCaseSpec& c, const VnDiagramSpec& vn, const VnSpeeds& speeds) {
	ResolvedAeroCase r;
	r.name = c.name;
	if (!c.anchor.IsSet()) {
		r.speed = c.speed;
		r.load_factor = c.load_factor;
		return r;
	}
	r.parametric = true;
	const std::string& sp = c.anchor.speed;
	if (sp == "VA") r.speed = speeds.v_a;
	else if (sp == "VAN") r.speed = speeds.v_a_negative;
	else if (sp == "VC") r.speed = speeds.v_c;
	else if (sp == "VD") r.speed = speeds.v_d;
	else if (sp == "VNE") r.speed = speeds.v_ne;
	else r.speed = c.speed;
	const std::string& ld = c.anchor.load;
	if (ld == "n_max") r.load_factor = vn.n_max;
	else if (ld == "n_min") r.load_factor = vn.n_min;
	else if (ld == "one") r.load_factor = 1.0;
	else if (ld == "value") r.load_factor = c.anchor.load_value;
	else r.load_factor = c.load_factor;
	return r;
}

std::string LoadCasesProblem(const LoadCasesSpec& spec) {
	const VnDiagramSpec& vn = spec.vn;
	if (!(vn.cl_max > vn.cl_min)) return "the V-n diagram's CL_max must exceed CL_min";
	if (!(vn.n_max > vn.n_min)) return "the V-n diagram's n_max must exceed n_min";
	if (!vn.speeds_from_va && !(vn.v_ne > 0.0)) return "the V-n diagram's never-exceed speed must be positive";
	if (!(vn.density > 0.0)) return "the V-n diagram's air density must be positive";
	if (vn.speeds_from_va) {
		if (!(vn.v_c_k_max >= vn.v_c_k_min) || !(vn.v_c_k_min > 0.0)) return "the V-n diagram's cruise band must have 0 < k_min <= k_max";
		if (!(vn.v_d_ratio > 0.0) || !(vn.v_ne_ratio > 0.0)) return "the V-n diagram's V_D and V_ne ratios must be positive";
		if (!(vn.v_c_k_max <= vn.v_d_ratio)) return "the V-n diagram's cruise ratio k_max must not exceed the V_D ratio (the cruise would cross the dive speed)";
		if (!(vn.v_ne_ratio <= vn.v_d_ratio)) return "the V-n diagram's V_ne ratio must not exceed the V_D ratio";
	}
	std::set<std::string> names;
	for (const AeroLoadCaseSpec& c : spec.aero) {
		if (c.name.empty()) return "an aero load case has no name";
		if (!names.insert(c.name).second) return "two aero load cases are named '" + c.name + "'";
		if (!(c.speed > 0.0)) return "aero load case '" + c.name + "': the speed must be positive";
		if (!(c.density > 0.0)) return "aero load case '" + c.name + "': the air density must be positive";
		if (!std::isfinite(c.load_factor)) return "aero load case '" + c.name + "': the load factor is not a number";
	}
	names.clear();
	for (const StaticLoadCaseSpec& c : spec.structural) {
		if (c.name.empty()) return "a structural load case has no name";
		if (!names.insert(c.name).second) return "two structural load cases are named '" + c.name + "'";
		if (!std::isfinite(c.load_factor)) return "structural load case '" + c.name + "': the load factor is not a number";
		for (const LoadCaseSupportSpec& s : c.supports) {
			if (s.axis != 'x' && s.axis != 'y' && s.axis != 'z') return "structural load case '" + c.name + "': a support's axis must be x, y or z";
			if (s.at != "value" && s.at != "min" && s.at != "max") return "structural load case '" + c.name + "': a support's 'at' must be value, min or max";
			if (s.tolerance < 0.0) return "structural load case '" + c.name + "': a support's tolerance must not be negative";
		}
	}
	return std::string();
}

} // namespace aerotelic
