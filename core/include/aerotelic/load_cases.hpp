#pragma once

// LOAD CASES (Model > Load Cases, 2026-11-15): what the structural analysis
// is run for, defined once and saved with the project under `load_cases:`
// (project_yaml.hpp encodes them). Two kinds:
//
//   AERO: a point of the V-n diagram -- a speed and a load factor in air of
//   a density -- flown by a set of solid bodies. The high order panel
//   method trims the configuration to it (angle of attack and one flap) and
//   its pressures load the shells in free flight (inertia relief, gravity at
//   1 g, so the structure feels n at its mass centre). The solved pressure
//   field is session data, recomputed on demand; only the definition is
//   saved.
//
//   STRUCTURAL (non-aero): the bodies, the inertial load factor, a uniform
//   pressure, point forces, and the constraints -- support planes (or
//   patches of them) or free flight with a reference point -- as the Kratos
//   dialog took them until now.
//
// Lengths and coordinates are the project's units, full-scale (as the
// parameterisations are); the aero figures are SI (m/s, kg/m^3, N, m^2),
// since the air is not in the project's units; forces are newtons and the
// uniform pressure is in the project's stress unit, as the dialog shows it.

#include <array>
#include <string>
#include <vector>

namespace aerotelic {

// The V-n diagram and its load cases are in EQUIVALENT AIRSPEED (2026-12-02,
// Matt): the envelope does not depend on altitude, so the density is fixed
// at the standard sea-level value and never an input. A load flown at an
// equivalent airspeed has the sea-level dynamic pressure 1/2 rho0 V_EAS^2,
// which is exactly what the panel method and the structural analysis use.
inline constexpr double kSeaLevelDensity = 1.225;   // kg/m^3, ISA sea level

// A solid body a case involves: the scene name of its entity (or boolean
// result), the mirrored half or not, and the body's role ("Main", "Flap 1",
// "Body 2"; empty: the entity's every body).
struct LoadCaseBody {
	std::string entity;
	bool mirror = false;
	std::string body;
	bool operator==(const LoadCaseBody& o) const { return entity == o.entity && mirror == o.mirror && body == o.body; }
};

// The V-n diagram's envelope: the stall boundaries n = q CL S / W from
// CL_max and CL_min, the structural limits n_max and n_min, the never-
// exceed speed. Weight and area default to the mass report of the chosen
// bodies and the largest wing's planform area ("auto"); typed otherwise.
//
// PARAMETRIC (2026-12-02): so the load cases follow the planform as an
// optimiser changes it, the speeds are derived from the manoeuvre speed
// V_A (the positive stall boundary meeting n_max): V_D = v_d_ratio x V_A,
// V_ne = v_ne_ratio x V_A, and the cruise speed V_C = k x V_A with the
// optimiser free to pick k in [v_c_k_min, v_c_k_max] (which bounds the
// cruise lift coefficient CL_max / (k^2 n_max)). A case anchored to one of
// these speeds (AeroLoadCaseSpec::VnAnchor) is placed on the moving
// envelope rather than at a fixed speed. speeds_from_va false keeps the old
// behaviour: v_ne is the typed never-exceed, there is no V_D, and cases are
// read from their stored speed and load factor.
struct VnDiagramSpec {
	double cl_max = 1.4;       // referred to the reference area below
	double cl_min = -0.8;
	double v_ne = 60.0;        // m/s (EAS), the typed never-exceed (used when !speeds_from_va)
	double n_max = 4.0;
	double n_min = -2.0;
	bool weight_auto = true;
	double weight = 0.0;       // N, when not auto
	bool area_auto = true;
	double area = 0.0;         // m^2, when not auto (else the largest wing's planform)

	// The parametric speeds as multiples of V_A.
	bool speeds_from_va = false;
	double v_d_ratio = 1.5;    // V_D = v_d_ratio x V_A (the structural corners' speed)
	double v_ne_ratio = 1.35;  // V_ne = v_ne_ratio x V_A (when speeds_from_va)
	double v_c_k = 1.0;        // the cruise speed as a multiple of V_A (the dialog's; the optimiser overrides it)
	double v_c_k_min = 0.9;    // the optimiser's cruise band
	double v_c_k_max = 1.3;

	// The stall boundary's load factor at a speed: q CL S / W (0 without
	// a weight and area).
	static double StallLoadFactor(double cl, double speed, double density, double weight, double area) {
		return weight > 0.0 && area > 0.0 ? 0.5 * density * speed * speed * cl * area / weight : 0.0;
	}
	// The speed at which the stall boundary meets a load factor: sqrt(2 n W / (rho CL S)).
	static double StallSpeed(double cl, double n, double density, double weight, double area);

	// The cruise lift coefficient a given cruise ratio flies at:
	// CL_max / (k^2 n_max) -- constant in weight and area, because V_C and
	// the cruise dynamic pressure both scale with V_A.
	double CruiseLiftCoefficient(double k) const { return n_max != 0.0 && k != 0.0 ? cl_max / (k * k * n_max) : 0.0; }
};

// The speeds of the envelope, resolved for one weight and area (the stall
// speeds need them; the rest are ratios of V_A). v_a_negative is the
// negative stall boundary meeting n_min.
struct VnSpeeds {
	double v_a = 0.0;          // positive stall boundary at n_max (the manoeuvre speed)
	double v_a_negative = 0.0; // negative stall boundary at n_min
	double v_c = 0.0;          // the cruise speed (k x V_A, clamped to the band and to V_ne)
	double v_d = 0.0;          // the dive speed
	double v_ne = 0.0;         // never-exceed
	double k_c = 1.0;          // the cruise ratio used
};
// Resolves the envelope's speeds. `k_override` > 0 sets the cruise ratio
// (the optimiser's); otherwise the spec's v_c_k is used. Both are clamped to
// [v_c_k_min, v_c_k_max]. With speeds_from_va false, v_ne is the typed value
// and v_d is left at v_ne.
VnSpeeds ResolveVnSpeeds(const VnDiagramSpec& vn, double weight, double area, double k_override = 0.0);

struct AeroLoadCaseSpec {
	std::string name = "Case";
	double speed = 20.0;       // m/s EAS (used when the anchor is not set)
	double load_factor = 1.0;  // used when the anchor is not set
	// The flap the trim turns ("<entity>", "<flap name>"); empty: the angle
	// of attack alone, the moment untrimmed.
	std::string control_entity, control_flap;
	std::vector<LoadCaseBody> bodies;

	// PARAMETRIC PLACEMENT on the V-n envelope (2026-12-02): when `speed`
	// below names a reference speed, the case follows the moving envelope;
	// empty leaves it at the absolute `speed` / `load_factor` above.
	struct VnAnchor {
		std::string speed;        // "" | "VA" | "VAN" (negative stall) | "VC" | "VD" | "VNE"
		std::string load;         // "" | "n_max" | "n_min" | "one" | "value"
		double load_value = 1.0;  // when load == "value"
		bool IsSet() const { return !speed.empty(); }
	} anchor;
};

// A support plane or patch (AerotelicStructuralFea.h FSupport, as typed).
struct LoadCaseSupportSpec {
	char axis = 'y';
	std::string at = "value";   // "value" | "min" | "max"
	double value = 0.0;
	double tolerance = 0.0;     // 0: the pre-processor's default
	bool bounded = false;
	std::array<double, 2> lo{0.0, 0.0}, hi{0.0, 0.0};
	// Whose minimum / maximum (at = min | max): a body, or none for the
	// whole mesh.
	bool has_of = false;
	LoadCaseBody of;
};

struct LoadCasePointForceSpec {
	std::array<double, 3> at{0.0, 0.0, 0.0};
	std::array<double, 3> force{0.0, 0.0, -1000.0};
};

struct StaticLoadCaseSpec {
	std::string name = "Case";
	double load_factor = 1.0;
	double pressure = 0.0;      // the project's stress unit, positive inward
	bool free_flight = false;
	bool reference_given = false;   // free flight: a typed reference point rather than the mass centre
	std::array<double, 3> reference{0.0, 0.0, 0.0};
	std::vector<LoadCaseSupportSpec> supports;
	std::vector<LoadCasePointForceSpec> point_forces;
	std::vector<LoadCaseBody> bodies;
};

struct LoadCasesSpec {
	VnDiagramSpec vn;
	std::vector<AeroLoadCaseSpec> aero;
	std::vector<StaticLoadCaseSpec> structural;
	bool IsEmpty() const { return aero.empty() && structural.empty(); }
};

// One aero case placed on the envelope: its speed and load factor for the
// given weight, area and cruise ratio. An unanchored case passes its stored
// speed and load factor through unchanged.
struct ResolvedAeroCase {
	std::string name;
	double speed = 0.0;
	double load_factor = 0.0;
	bool parametric = false;   // the anchor placed it
};
ResolvedAeroCase ResolveAeroCase(const AeroLoadCaseSpec& c, const VnDiagramSpec& vn, const VnSpeeds& speeds);

// Why a spec cannot be used, or empty: a case without a name, two cases
// of one kind with the same name, a support axis other than x, y, z, an
// `at` other than the three words, a V-n envelope with n_min >= n_max or
// CL_min >= CL_max.
std::string LoadCasesProblem(const LoadCasesSpec& spec);

} // namespace aerotelic
