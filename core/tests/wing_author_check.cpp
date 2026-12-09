// Known-answer checks for the authoring layer (wing_author.hpp): the three
// descriptions the agent was first given, written as intents, come out as
// the wings their numbers describe (measured with wing_measure.hpp), the
// assumptions are recorded, bad intents are refused, and the project file
// round-trips through the YAML.

#include <cmath>
#include <cstdio>
#include <string>

#include <yaml-cpp/yaml.h>

#include "aerotelic/project_yaml.hpp"
#include "aerotelic/wing_author.hpp"
#include "aerotelic/wing_measure.hpp"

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

bool Has(const std::vector<std::string>& v, const char* needle) {
	for (const std::string& s : v) if (s.find(needle) != std::string::npos) return true;
	return false;
}

WingAuthoring Author(const char* yaml) {
	return AuthorWing(ReadWingIntent(YAML::Load(yaml)));
}

WingMeasurement Measure(const WingAuthoring& a, bool mesh = true) {
	WingModel model(a.spec);
	std::vector<NamedMesh> meshes;
	if (mesh) meshes = model.BuildMeshes(2e-3);
	return MeasureWing(model, mesh ? &meshes : nullptr);
}

void Description1() {
	// Transonic, 20 deg leading-edge sweep, aspect ratio 10, inboard trailing
	// edge orthogonal, crank at 25% of the semi-span, a section designed for
	// C_l 0.4 (no supercritical section available: four-digit with the camber
	// the design C_l implies, 10% thick).
	WingAuthoring a = Author(R"(
name: Transonic wing
kind: double_trap
span: 10
aspect_ratio: 10
kink_fraction: 0.25
le_sweep_deg: 20
te_sweep_inboard_deg: 0
tip_chord: 0.487
sections:
  - {thickness: 0.10, design_cl: 0.4}
)");
	Check(a.ok(), "d1: authored" + (a.ok() ? std::string() : " (" + a.errors[0] + ")"));
	if (!a.ok()) return;
	WingMeasurement m = Measure(a);
	CheckClose(m.span, 10.0, 1e-12, "d1: span");
	CheckClose(m.aspect_ratio, 10.0, 1e-6, "d1: aspect ratio exactly 10 (the root chord was solved for)");
	CheckClose(m.root_chord, 1.672, 2e-3, "d1: root chord 1.672");
	CheckClose(m.tip_chord, 0.487, 1e-12, "d1: tip chord as asked");
	Check(m.panels.size() == 2 && std::fabs(m.panels[0].le_sweep_deg - 20.0) < 1e-6 && std::fabs(m.panels[0].te_sweep_deg) < 1e-6, "d1: inboard panel LE 20 deg, TE 0");
	Check(m.kink_fraction && std::fabs(*m.kink_fraction - 0.25) < 1e-9, "d1: crank at 25%");
	Check(m.sections.size() == 2 && std::fabs(m.sections[0].thickness_ratio - 0.10) < 0.004 && m.sections[0].camber_ratio > 0.025 && m.sections[0].camber_ratio < 0.04, "d1: 10% thick with about 3% camber (NACA 3410)");
	Check(Has(a.notes, "design C_l 0.4"), "d1: the design C_l conversion is noted");
	Check(Has(a.assumptions, "one section given"), "d1: the single section's reuse at both ends is an assumption");
	Check(Has(a.assumptions, "tip to tip"), "d1: symmetric by assumption");
	Check(m.bodies.size() == 1 && m.bodies[0].closed, "d1: one closed body");
	// Over-determined: chords that disagree with the aspect ratio are noted, span and chords prevail.
	WingAuthoring o = Author("{kind: double_trap, span: 10, aspect_ratio: 10, kink_fraction: 0.25, le_sweep_deg: 20, root_chord: 2.0, tip_chord: 0.5}");
	Check(o.ok() && Has(o.notes, "over-determined"), "d1: an over-determined size is noted");
	CheckClose(o.spec.planform.root_chord, 2.0, 1e-12, "d1: the chords prevail");
}

void Description2() {
	// Hershey bar, aspect ratio 7, ailerons outboard, flaps inboard, 3 deg
	// dihedral, Mach 0.3, design C_l 0.4.
	WingAuthoring a = Author(R"(
name: Hershey
kind: hershey
aspect_ratio: 7
dihedral_deg: 3
sections:
  - {naca: "NACA 4412"}
controls:
  - {name: Flap, eta_root: 0.1, eta_tip: 0.55, chord_fraction: 0.3}
  - {name: Aileron, eta_root: 0.65, eta_tip: 0.95, chord_fraction: 0.25}
)");
	Check(a.ok(), "d2: authored" + (a.ok() ? std::string() : " (" + a.errors[0] + ")"));
	if (!a.ok()) return;
	Check(Has(a.assumptions, "root chord 1"), "d2: no size given: root chord 1 assumed");
	WingMeasurement m = Measure(a);
	CheckClose(m.aspect_ratio, 7.0, 1e-9, "d2: aspect ratio 7");
	CheckClose(m.span, 7.0, 1e-9, "d2: span 7 with the unit chord");
	CheckClose(m.taper_ratio, 1.0, 1e-12, "d2: constant chord");
	CheckClose(m.dihedral_deg, 3.0, 1e-6, "d2: 3 degrees of dihedral");
	Check(m.flaps.size() == 2 && m.flaps[0].name == "Flap" && std::fabs(m.flaps[0].hinge_root - 0.7) < 1e-12 && std::fabs(m.flaps[1].hinge_root - 0.75) < 1e-12, "d2: flap hinge at 70%, aileron at 75%");
	Check(m.bodies.size() == 5, "d2: tip-to-tip body plus two flap pairs (" + std::to_string(m.bodies.size()) + ")");
	for (const WingBodyMeasure& b : m.bodies) Check(b.closed && b.volume > 0.0, "d2: body '" + b.name + "' closed");
	Check(m.sections.size() == 2 && std::fabs(m.sections[0].thickness_ratio - 0.12) < 0.004 && std::fabs(m.sections[0].camber_ratio - 0.04) < 0.004, "d2: NACA 4412 sections");
	Check(a.entity.bodies.size() == 5 && a.entity.bodies[0].structure.IsSkin() && a.entity.bodies[0].structure.material.name == "Aluminium 2024-T3 sheet", "d2: bodies carry the aluminium skin");
	// A sized variant: span and aspect ratio give the chord.
	WingAuthoring s = Author("{kind: trapezoid, taper_ratio: 1, span: 14, aspect_ratio: 7}");
	Check(s.ok(), "d2: sized by span and aspect ratio");
	CheckClose(s.spec.planform.root_chord, 2.0, 1e-9, "d2: chord 2 from span 14 and AR 7");
	// Overlapping controls are refused with the model's message.
	WingAuthoring bad = Author("{kind: hershey, aspect_ratio: 7, controls: [{name: A, eta_root: 0.1, eta_tip: 0.6}, {name: B, eta_root: 0.5, eta_tip: 0.9}]}");
	Check(!bad.ok(), "d2: overlapping controls refused" + (bad.ok() ? std::string() : " (" + bad.errors[0] + ")"));
}

void Description3() {
	// Elliptic, aspect ratio 6, 2.5 deg washout, 13% root to 6% tip.
	WingAuthoring a = Author(R"(
name: Elliptic
kind: elliptic
aspect_ratio: 6
root_chord: 1.0
washout_deg: 2.5
sections:
  - {eta: 0, thickness: 0.13}
  - {eta: 1, thickness: 0.06}
)");
	Check(a.ok(), "d3: authored" + (a.ok() ? std::string() : " (" + a.errors[0] + ")"));
	if (!a.ok()) return;
	WingMeasurement m = Measure(a);
	Check(m.planform_type == "nurbs", "d3: a NURBS planform");
	CheckClose(m.aspect_ratio, 6.0, 0.03, "d3: aspect ratio 6 within half a percent");
	CheckClose(m.root_chord, 1.0, 1e-9, "d3: root chord 1");
	CheckClose(m.tip_chord, 0.04, 1e-9, "d3: tip capped at 4%");
	Check(m.elliptic_rms_deviation < 0.03, "d3: chord law within 3% rms of the ellipse (" + std::to_string(m.elliptic_rms_deviation) + ")");
	CheckClose(m.washout_deg, 2.5, 1e-9, "d3: 2.5 deg washout");
	CheckClose(m.qc_sweep_deg, 0.0, 1e-6, "d3: straight quarter-chord line");
	Check(m.sections.size() == 2 && std::fabs(m.sections[0].thickness_ratio - 0.13) < 0.004 && std::fabs(m.sections[1].thickness_ratio - 0.06) < 0.004, "d3: 13% to 6%");
	Check(m.bodies.size() == 1 && m.bodies[0].closed && m.bodies[0].volume > 0.0, "d3: one closed body (the capped tip lofts)");
	Check(Has(a.assumptions, "tip chord capped"), "d3: the tip cap is an assumption");
	Check(m.panels.size() == 1 && Has(m.notes, "curved"), "d3: curved edge: one panel, noted");
	// The straight line can be the leading edge instead.
	WingAuthoring le = Author("{kind: elliptic, aspect_ratio: 6, root_chord: 1.0, straight_fraction: 0.0}");
	WingMeasurement ml = Measure(le, false);
	CheckClose(ml.le_sweep_deg, 0.0, 1e-6, "d3: straight_fraction 0 gives a straight leading edge");
	Check(ml.te_sweep_deg < -10.0, "d3: and the trailing edge then curves forward");
}

void FileRoundTrip() {
	WingAuthoring a = Author("{name: RT, kind: trapezoid, span: 8, root_chord: 1.2, taper_ratio: 0.5, sweep_deg: 10, sweep_at: qc, twist_tip_deg: -2, controls: [{name: Aileron, eta_root: 0.6, eta_tip: 0.95, deflection_deg: 5}]}");
	Check(a.ok(), "rt: authored");
	if (!a.ok()) return;
	const std::string path = std::string(AEROTELIC_TESTS_DIR) + "/_wing_author_rt.yaml";
	project_yaml::SaveProjectYaml(ProjectForWing(a), path);
	project_yaml::ProjectFile p = project_yaml::LoadProjectYaml(path);
	std::remove(path.c_str());
	Check(p.entities.size() == 1 && p.entities[0].name == "RT" && p.entities[0].type == project_yaml::EntityType::Wing, "rt: one wing entity");
	const WingModelSpec* ws = p.entities.empty() ? nullptr : std::get_if<WingModelSpec>(&p.entities[0].model);
	Check(ws != nullptr, "rt: the model is a wing spec");
	if (ws == nullptr) return;
	WingModel model(*ws);
	WingMeasurement m = MeasureWing(model);
	CheckClose(m.span, 8.0, 1e-9, "rt: span survives");
	CheckClose(m.qc_sweep_deg, 10.0, 1e-6, "rt: quarter-chord sweep 10 deg survives");
	CheckClose(m.twist_tip_deg, -2.0, 1e-9, "rt: tip twist survives");
	Check(m.flaps.size() == 1 && std::fabs(m.flaps[0].deflection_deg - 5.0) < 1e-12, "rt: the deflected aileron survives");
	Check(p.entities[0].bodies.size() == 3 && p.entities[0].bodies[2].name == "Aileron (port)", "rt: three bodies with the port aileron");
	// Refusals from the reader.
	bool threw = false;
	try { ReadWingIntent(YAML::Load("{kind: trapezoid, spam: 1}")); } catch (const std::invalid_argument&) { threw = true; }
	Check(threw, "rt: an unknown key is refused");
	threw = false;
	try { ReadWingIntent(YAML::Load("{kind: banana}")); } catch (const std::invalid_argument&) { threw = true; }
	Check(threw, "rt: an unknown kind is refused");
	threw = false;
	try { ReadWingIntent(YAML::Load("{sections: [{eta: 0, airfoil: 'SC(2)-0410'}]}")); } catch (const std::invalid_argument&) { threw = true; }
	Check(threw, "rt: a named section that is not a four-digit code is refused (needs a .dat)");
}

} // namespace

int main() {
	setvbuf(stdout, nullptr, _IONBF, 0);
	try {
		Description1();
		Description2();
		Description3();
		FileRoundTrip();
	} catch (const std::exception& e) {
		std::printf("FAIL: exception: %s\n", e.what());
		++g_fail;
	}
	std::printf("\nRESULT: %d passed, %d failed\n", g_pass, g_fail);
	return g_fail == 0 ? 0 : 1;
}
