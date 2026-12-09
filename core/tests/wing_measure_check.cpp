// Known-answer checks for MeasureWing (wing_measure.hpp): the three wings
// the authoring agent was first asked for -- a cranked transonic wing of
// aspect ratio 10, a constant-chord wing of aspect ratio 7 with flaps,
// ailerons and 3 degrees of dihedral, and an elliptic wing of aspect ratio 6
// with 2.5 degrees of washout -- read back as the numbers their descriptions
// gave, plus the JSON writer.

#include <cmath>
#include <cstdio>
#include <string>

#include "aerotelic/airfoil.hpp"
#include "aerotelic/wing_measure.hpp"
#include "aerotelic/wing_model.hpp"

using namespace aerotelic;

namespace {

int g_pass = 0, g_fail = 0;

void Check(bool ok, const std::string& what) {
	std::printf("%s: %s\n", ok ? "ok  " : "FAIL", what.c_str());
	if (ok) ++g_pass; else ++g_fail;
}

void CheckClose(double a, double b, double tol, const std::string& what) {
	char buf[200];
	std::snprintf(buf, sizeof buf, " (%.6g vs %.6g)", a, b);
	Check(std::fabs(a - b) <= tol, what + buf);
}

constexpr double kPi = 3.14159265358979323846;

NurbsSpec QuarterEllipse(double x_root, double x_tip) {
	// From (eta 0, x_root) with a horizontal tangent to (eta 1, x_tip) with a
	// vertical one: the rational quadratic with the corner control point and
	// the middle weight sqrt(2)/2 is exactly a quarter of the ellipse centred
	// on (0, x_tip) with semi-axes 1 and |x_root - x_tip|.
	NurbsSpec s;
	s.degree = 2;
	s.poles = Mat::FromRows({{0.0, x_root}, {1.0, x_root}, {1.0, x_tip}});
	s.weights = {1.0, std::sqrt(0.5), 1.0};
	return s;
}

void CrankedWing() {
	// Aspect ratio 10, 20 degrees of leading-edge sweep, inboard trailing
	// edge unswept, kink at 25% of the semi-span: root 1.672, tip 0.487 on a
	// 10 m span give an area of 10.0 (both halves).
	PlanformSpec ps;
	ps.type = "double_trap";
	ps.semi_span = 5.0;
	ps.root_chord = 1.672;
	ps.tip_chord = 0.487;
	ps.kink_fraction = 0.25;
	ps.leading_edge_sweep_angle = 20.0;
	ps.trailing_edge_sweep_angle = 0.0;
	WingModel wing(ps, "Cranked");
	wing.AddSection(Airfoil::Naca4("2410"), 0.0);
	wing.AddSection(Airfoil::Naca4("2410"), 1.0);
	std::vector<NamedMesh> meshes = wing.BuildMeshes(2e-3);
	WingMeasurement m = MeasureWing(wing, &meshes);

	Check(m.planform_type == "double_trap", "cranked: planform type");
	CheckClose(m.span, 10.0, 1e-12, "cranked: span");
	CheckClose(m.area, 10.0, 0.01, "cranked: area (both halves)");
	CheckClose(m.aspect_ratio, 10.0, 0.01, "cranked: aspect ratio");
	CheckClose(m.root_chord, 1.672, 1e-12, "cranked: root chord");
	CheckClose(m.tip_chord, 0.487, 1e-12, "cranked: tip chord");
	Check(m.kink_fraction && std::fabs(*m.kink_fraction - 0.25) < 1e-9, "cranked: the kink is found at 25% of the semi-span");
	const double kink_le = 0.25 * 5.0 * std::tan(20.0 * kPi / 180.0);
	CheckClose(m.kink_chord.value_or(0.0), 1.672 - kink_le, 1e-9, "cranked: kink chord = root chord less the leading edge's advance");
	Check(m.panels.size() == 2, "cranked: two straight panels (" + std::to_string(m.panels.size()) + ")");
	if (m.panels.size() == 2) {
		CheckClose(m.panels[0].le_sweep_deg, 20.0, 1e-6, "cranked: inboard leading-edge sweep");
		CheckClose(m.panels[0].te_sweep_deg, 0.0, 1e-6, "cranked: inboard trailing edge orthogonal to the flow");
		CheckClose(m.panels[1].le_sweep_deg, 20.0, 1e-6, "cranked: outboard leading-edge sweep");
		const double x_te_tip = 5.0 * std::tan(20.0 * kPi / 180.0) + 0.487;
		const double te_out = std::atan2(x_te_tip - 1.672, 3.75) * 180.0 / kPi;
		CheckClose(m.panels[1].te_sweep_deg, te_out, 1e-6, "cranked: outboard trailing-edge sweep");
		CheckClose(m.panels[0].area + m.panels[1].area, m.area, 1e-6, "cranked: the panels' areas add up to the wing's");
		CheckClose(m.panels[0].eta_tip, 0.25, 1e-12, "cranked: the panel break is the kink");
	}
	CheckClose(m.le_sweep_deg, 20.0, 1e-6, "cranked: root-to-tip leading-edge sweep");
	// MAC of each trapezoid, area weighted, equals the integral definition.
	auto trap_mac = [](double cr, double ct) { return 2.0 / 3.0 * cr * (1.0 + ct / cr + (ct / cr) * (ct / cr)) / (1.0 + ct / cr); };
	const double ck = 1.672 - kink_le;
	const double a_in = 0.25 * 5.0 * (1.672 + ck), a_out = 0.75 * 5.0 * (ck + 0.487);
	const double mac_ref = (trap_mac(1.672, ck) * a_in + trap_mac(ck, 0.487) * a_out) / (a_in + a_out);
	CheckClose(m.mac, mac_ref, 2e-3, "cranked: mean aerodynamic chord");
	Check(m.sections.size() == 2 && std::fabs(m.sections[0].thickness_ratio - 0.10) < 0.004, "cranked: the root section reads 10% thick (" + std::to_string(m.sections.size() ? m.sections[0].thickness_ratio : 0.0) + ")");
	Check(m.sections.size() == 2 && std::fabs(m.sections[0].camber_ratio - 0.02) < 0.003, "cranked: the root section reads 2% camber");
	Check(m.bodies.size() == 1 && m.bodies[0].closed && m.bodies[0].volume > 0.0, "cranked: one closed body with positive volume");
	Check(m.trapezoid_rms_deviation > 0.01, "cranked: the chord law is not a single trapezoid");
	Check(m.notes.empty(), "cranked: no notes");
	const std::string js = WingMeasurementToJson(m);
	Check(js.find("\"aspect_ratio\": ") != std::string::npos && js.find("\"panels\": [{") != std::string::npos && js.find("\"kink_fraction\": 0.25") != std::string::npos, "cranked: JSON carries the scalars and the panel list");
}

void HersheyBar() {
	// Constant chord 1, span 7 (aspect ratio 7), 3 degrees of dihedral,
	// flaps over 10-50% and ailerons over 60-95% of the semi-span at a 75%
	// hinge.
	PlanformSpec ps;
	ps.type = "standard";
	ps.semi_span = 3.5;
	ps.root_chord = 1.0;
	ps.tip_chord = 1.0;
	ps.sweep_angle = 0.0;
	ps.dihedral_curve = LinearCurveSpec(0.0, std::tan(3.0 * kPi / 180.0));
	WingModel wing(ps, "Hershey");
	wing.AddSection(Airfoil::Naca4("4415"), 0.0);
	wing.AddSection(Airfoil::Naca4("4415"), 1.0);
	FlapSpec flap, ail;
	flap.name = "Flap"; flap.eta_root = 0.10; flap.eta_tip = 0.50; flap.hinge_root = flap.hinge_tip = 0.75;
	ail.name = "Aileron"; ail.eta_root = 0.60; ail.eta_tip = 0.95; ail.hinge_root = ail.hinge_tip = 0.75; ail.deflection_deg = 10.0;
	wing.flaps = {flap, ail};
	std::vector<NamedMesh> meshes = wing.BuildMeshes(2e-3);
	WingMeasurement m = MeasureWing(wing, &meshes);

	CheckClose(m.aspect_ratio, 7.0, 1e-9, "hershey: aspect ratio");
	CheckClose(m.taper_ratio, 1.0, 1e-12, "hershey: taper ratio 1");
	CheckClose(m.mac, 1.0, 1e-9, "hershey: MAC is the chord");
	CheckClose(m.y_mac, 1.75, 1e-6, "hershey: the MAC station is mid semi-span");
	CheckClose(m.le_sweep_deg, 0.0, 1e-9, "hershey: no leading-edge sweep");
	CheckClose(m.te_sweep_deg, 0.0, 1e-9, "hershey: no trailing-edge sweep");
	CheckClose(m.dihedral_deg, 3.0, 1e-6, "hershey: 3 degrees of dihedral root to tip");
	Check(m.panels.size() == 1, "hershey: one panel");
	Check(!m.kink_fraction, "hershey: no kink");
	CheckClose(m.trapezoid_rms_deviation, 0.0, 1e-9, "hershey: exactly a trapezoid");
	Check(m.stations.size() >= 41 && std::fabs(m.stations[20].dihedral_deg - 3.0) < 1e-3, "hershey: local dihedral reads 3 degrees mid-span");
	Check(m.flaps.size() == 2 && m.flaps[0].name == "Flap" && m.flaps[1].name == "Aileron", "hershey: two flaps by name");
	if (m.flaps.size() == 2) {
		CheckClose(m.flaps[0].span, 0.4 * 3.5, 1e-9, "hershey: flap span");
		CheckClose(m.flaps[0].area, 0.25 * 1.0 * 0.4 * 3.5, 1e-6, "hershey: flap area = 25% chord over its span");
		CheckClose(m.flaps[0].mean_chord_fraction, 0.25, 1e-9, "hershey: flap chord fraction");
		CheckClose(m.flaps[1].deflection_deg, 10.0, 1e-12, "hershey: aileron deflection carried");
	}
	Check(m.bodies.size() == 3, "hershey: main element plus two flap bodies (" + std::to_string(m.bodies.size()) + ")");
	for (const WingBodyMeasure& b : m.bodies) Check(b.closed && b.volume > 0.0, "hershey: body '" + b.name + "' closed and outward");
	Check(m.sections.size() == 2 && std::fabs(m.max_thickness_ratio - 0.15) < 0.004, "hershey: 15% thick sections");
	// Symmetric flag reaches the measurement; the body count doubles the flaps.
	wing.symmetric = true;
	std::vector<NamedMesh> sym = wing.BuildMeshes(2e-3);
	WingMeasurement ms = MeasureWing(wing, &sym);
	Check(ms.symmetric && ms.bodies.size() == 5, "hershey symmetric: tip-to-tip body plus port and starboard flaps (" + std::to_string(ms.bodies.size()) + ")");
	CheckClose(ms.area, m.area, 1e-12, "hershey symmetric: the planform area is the same (both halves either way)");
}

void EllipticWing() {
	// Chord c_r sqrt(1 - eta^2) on a straight quarter-chord line, aspect
	// ratio 6: semi-span = 6 pi c_r / 8. Washout 2.5 degrees, 13% root to 6%
	// tip.
	const double cr = 1.0;
	const double semi = 6.0 * kPi * cr / 8.0;
	PlanformSpec ps;
	ps.type = "nurbs";
	ps.semi_span = semi;
	ps.rotation_fraction = 0.25;
	ps.le_curve = QuarterEllipse(0.0, 0.25 * cr);
	ps.te_curve = QuarterEllipse(cr, 0.25 * cr);
	ps.twist_curve = LinearCurveSpec(0.0, -2.5);
	WingModel wing(ps, "Elliptic");
	wing.AddSection(Airfoil::Naca4("2413"), 0.0);
	wing.AddSection(Airfoil::Naca4("2406"), 1.0);
	WingMeasurement m = MeasureWing(wing);

	Check(m.planform_type == "nurbs", "elliptic: planform type");
	CheckClose(m.root_chord, cr, 1e-9, "elliptic: root chord");
	CheckClose(m.tip_chord, 0.0, 1e-9, "elliptic: pointed tip");
	// The exact area is pi/2 semi c_r; the model integrates it on 201 points.
	CheckClose(m.area, kPi / 2.0 * semi * cr, 0.01 * kPi / 2.0 * semi * cr, "elliptic: area within 1% of pi/2 s c_r");
	CheckClose(m.aspect_ratio, 6.0, 0.06, "elliptic: aspect ratio 6 within 1%");
	CheckClose(m.mac, cr * (2.0 / 3.0) / (kPi / 4.0), 0.01, "elliptic: MAC = 8 c_r / 3 pi");
	Check(m.elliptic_rms_deviation < 0.01, "elliptic: chord law within 1% rms of an ellipse (" + std::to_string(m.elliptic_rms_deviation) + ")");
	Check(m.trapezoid_rms_deviation > 0.05, "elliptic: and far from a trapezoid (" + std::to_string(m.trapezoid_rms_deviation) + ")");
	CheckClose(m.washout_deg, 2.5, 1e-9, "elliptic: 2.5 degrees of washout");
	CheckClose(m.twist_tip_deg, -2.5, 1e-9, "elliptic: tip twist -2.5");
	Check(m.panels.size() == 1, "elliptic: a curved edge is one panel (" + std::to_string(m.panels.size()) + ")");
	Check(!m.notes.empty() && m.notes[0].find("curved") != std::string::npos, "elliptic: the curved edge is noted");
	Check(m.sections.size() == 2 && std::fabs(m.sections[0].thickness_ratio - 0.13) < 0.004 && std::fabs(m.sections[1].thickness_ratio - 0.06) < 0.004, "elliptic: 13% root, 6% tip sections");
	CheckClose(m.max_thickness_ratio, m.sections.empty() ? 0.0 : m.sections[0].thickness_ratio, 1e-12, "elliptic: max thickness ratio is the root's");
	// The quarter-chord line is straight and unswept by construction.
	CheckClose(m.qc_sweep_deg, 0.0, 1e-6, "elliptic: quarter-chord line unswept");
	// A measured station: chord at eta 0.6 is 0.8 c_r.
	bool found = false;
	for (const WingStationMeasure& s : m.stations) if (std::fabs(s.eta - 0.6) < 1e-9) { found = true; CheckClose(s.chord, 0.8 * cr, 1e-6, "elliptic: chord at eta 0.6 is 0.8 c_r"); }
	Check(found, "elliptic: station at eta 0.6 present");
	const std::string js = WingMeasurementToJson(m, {{"extra", "{\"k\": 1}"}});
	Check(js.find("\"kink_fraction\": null") != std::string::npos && js.find("\"extra\": {\"k\": 1}") != std::string::npos, "elliptic: JSON writes null for no kink and appends extra fields");
}

} // namespace

int main() {
	setvbuf(stdout, nullptr, _IONBF, 0);
	try {
		CrankedWing();
		HersheyBar();
		EllipticWing();
	} catch (const std::exception& e) {
		std::printf("FAIL: exception: %s\n", e.what());
		++g_fail;
	}
	std::printf("\nRESULT: %d passed, %d failed\n", g_pass, g_fail);
	return g_fail == 0 ? 0 : 1;
}
