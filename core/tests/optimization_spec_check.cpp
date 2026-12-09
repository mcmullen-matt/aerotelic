// Checks the standalone optimisation-process file (optimization_spec.hpp):
// the thickness routing rule, the labels, the validator, and a write/read
// round trip through text (not just the in-memory tree), plus a reading of
// a hand-written file in the schema's documented shape.

#include <cmath>
#include <iostream>
#include <string>

#include "aerotelic/optimization_spec.hpp"

using namespace aerotelic;

namespace {

int g_pass = 0, g_fail = 0;

void Check(bool cond, const std::string& msg) {
	if (cond) { g_pass++; return; }
	g_fail++;
	std::cout << "FAIL: " << msg << "\n";
}

void CheckClose(double a, double b, double tol, const std::string& msg) {
	Check(std::abs(a - b) <= tol, msg + " (" + std::to_string(a) + " vs " + std::to_string(b) + ")");
}

void CheckRouting() {
	Check(IsThicknessPath("entities[name=Wing].bodies[name=Main].skin_thickness"), "body skin is a thickness");
	Check(IsThicknessPath("entities[name=Wing].model.structure.ribs.thickness"), "ribs thickness is a thickness");
	Check(IsThicknessPath("entities[name=Wing].model.structure.spars[name=Rear spar].thickness"), "spar thickness is a thickness");
	Check(IsThicknessPath("entities[name=Fuselage].model.structure.frames.thickness"), "frames thickness is a thickness");
	Check(!IsThicknessPath("entities[name=Wing].model.planform.semi_span"), "semi_span is geometry");
	Check(!IsThicknessPath("entities[name=Wing].model.planform.twist_curve.poles[1][1]"), "a pole is geometry");
	Check(!IsThicknessPath("entities[name=Wing].placement.translation[0]"), "a translation is geometry");
	Check(!IsThicknessPath("load_cases.vn_diagram.v_c_k"), "the cruise ratio is not a thickness");
	Check(!IsThicknessPath(""), "empty path");
	Check(!IsThicknessPath("thickness"), "a bare 'thickness' outside a structure is not routed");
}

void CheckLabels() {
	Check(OptimizationShortLabel("entities[name=Wing].bodies[name=Main].skin_thickness") == "Wing/Main skin", "skin label: " + OptimizationShortLabel("entities[name=Wing].bodies[name=Main].skin_thickness"));
	Check(OptimizationShortLabel("entities[name=Wing].model.planform.twist_curve.poles[1][1]") == "Wing twist_curve.poles[1][1]", "pole label: " + OptimizationShortLabel("entities[name=Wing].model.planform.twist_curve.poles[1][1]"));
	Check(OptimizationShortLabel("entities[name=Wing].placement.translation[0]") == "Wing placement.translation[0]", "translation label: " + OptimizationShortLabel("entities[name=Wing].placement.translation[0]"));
	Check(OptimizationShortLabel("entities[name=Wing].model.structure.spars[name=Rear spar].thickness") == "Wing spars[name=Rear spar].thickness", "spar label: " + OptimizationShortLabel("entities[name=Wing].model.structure.spars[name=Rear spar].thickness"));
	Check(OptimizationShortLabel("load_cases.vn_diagram.v_c_k") == "vn_diagram.v_c_k", "no-entity label: " + OptimizationShortLabel("load_cases.vn_diagram.v_c_k"));
}

OptimizationSpec Sample() {
	OptimizationSpec s;
	s.project = "my_drone.yaml";
	s.description = "span and twist, skins sized";
	OptimizationVariable a; a.path = "entities[name=Wing].model.planform.semi_span"; a.min = 1.0; a.max = 2.0;
	OptimizationVariable b; b.path = "entities[name=Wing].model.planform.twist_curve.poles[1][1]"; b.min = -10.0; b.max = 10.0; b.active = false;
	OptimizationVariable c; c.path = "entities[name=Wing].bodies[name=Main].skin_thickness"; c.min = 0.0004; c.max = 0.004; c.group = "wing_skin";
	OptimizationVariable d; d.path = "entities[name=Wing].bodies[name=Flap 2].skin_thickness"; d.min = 0.0004; d.max = 0.004; d.group = "wing_skin";
	OptimizationVariable e; e.path = "entities[name=Fuselage].model.length"; e.max = 5.0;   // unbounded below
	s.variables = {a, b, c, d, e};
	OptimizationConstraintFunction f; f.function = "ht_volume"; f.min = 0.72; f.max = 1.08;
	OptimizationConstraintFunction g; g.function = "vt_volume"; g.min = 0.064;   // no max
	s.functions = {f, g};
	s.ks_limit = 1.0; s.f_min_hz = 6.5;
	s.has_cm_tolerance = true; s.cm_tolerance = 0.05;
	s.cases = {"Pull Up", "Push Over", "Cruise"};
	s.cruise_case = "Cruise";
	s.modes_case = "Pull Up";
	s.output = "my_drone_opt3";
	s.max_evals = 80; s.budget_hours = 12.5; s.passes = 2; s.weight_tolerance = 0.02;
	s.sizing = true; s.sizing_max_iter = 15; s.sizing_ftol = 1e-4;
	return s;
}

void CheckValidator() {
	OptimizationSpec s = Sample();
	Check(OptimizationProblem(s).empty(), "the sample is runnable: " + OptimizationProblem(s));
	{ OptimizationSpec t = s; t.project.clear(); Check(!OptimizationProblem(t).empty(), "no project is a problem"); }
	{ OptimizationSpec t = s; t.variables[0].max = t.variables[0].min; Check(!OptimizationProblem(t).empty(), "max <= min is a problem"); }
	{ OptimizationSpec t = s; t.variables.push_back(t.variables[0]); Check(!OptimizationProblem(t).empty(), "a duplicate path is a problem"); }
	{ OptimizationSpec t = s; t.variables[2].min = 0.0; Check(!OptimizationProblem(t).empty(), "a zero thickness minimum is a problem"); }
	{ OptimizationSpec t = s; t.functions[1].min = OptimizationVariable::kUnbounded; Check(!OptimizationProblem(t).empty(), "an unbounded constraint is a problem"); }
	{ OptimizationSpec t = s; t.cruise_case = "Loiter"; Check(!OptimizationProblem(t).empty(), "a cruise case outside the chosen cases is a problem"); }
	{ OptimizationSpec t = s; t.modes_case = "Cruise"; Check(!OptimizationProblem(t).empty(), "modes on the cruise case is a problem"); }
	{ OptimizationSpec t = s; t.cases.clear(); t.cruise_case = "Anything"; Check(OptimizationProblem(t).empty(), "with no case list (= all) the cruise name is not checked here (the driver checks it against the project)"); }
	{ OptimizationSpec t = s; t.output.clear(); Check(!OptimizationProblem(t).empty(), "no output is a problem"); }
	{ OptimizationSpec t = s; t.max_evals = 0; Check(!OptimizationProblem(t).empty(), "zero evaluations is a problem"); }
	{ OptimizationSpec t = s; t.budget_hours = 0.0; Check(!OptimizationProblem(t).empty(), "zero budget is a problem"); }
	{ OptimizationSpec t = s; t.passes = 6; Check(!OptimizationProblem(t).empty(), "six passes is a problem"); }
	{ OptimizationSpec t; t.project = "p.yaml"; t.output = "o"; Check(OptimizationProblem(t).empty(), "a spec with no variables is still runnable (baseline only): " + OptimizationProblem(t)); }
}

void CheckRoundTrip() {
	const OptimizationSpec s = Sample();
	const std::string text = WriteOptimizationYaml(s);
	Check(text.rfind("# Aerotelic optimisation process", 0) == 0, "the file starts with its header comment");
	Check(text.find("0.00040000000000000002") == std::string::npos, "bounds are written at 12 digits, not full binary precision");
	Check(text.find("group: wing_skin") != std::string::npos, "the group is written");
	Check(text.find("active: false") != std::string::npos, "an inactive variable is marked");
	Check(text.find("cases: [Pull Up, Push Over, Cruise]") != std::string::npos, "the case list is flow style: " + text);
	const OptimizationSpec r = ReadOptimizationYaml(text);
	Check(r.version == 1, "version");
	Check(r.project == s.project, "project");
	Check(r.description == s.description, "description");
	Check(r.variables.size() == 5, "five variables");
	if (r.variables.size() == 5) {
		Check(r.variables[0].path == s.variables[0].path, "variable 0 path");
		CheckClose(r.variables[0].min, 1.0, 1e-12, "variable 0 min");
		CheckClose(r.variables[0].max, 2.0, 1e-12, "variable 0 max");
		Check(r.variables[0].active, "variable 0 active by default");
		Check(!r.variables[1].active, "variable 1 inactive");
		Check(r.variables[2].group == "wing_skin" && r.variables[3].group == "wing_skin", "the skin group");
		CheckClose(r.variables[2].min, 0.0004, 1e-15, "skin min");
		Check(!r.variables[4].HasMin() && r.variables[4].HasMax(), "length is unbounded below only");
		CheckClose(r.variables[4].max, 5.0, 1e-12, "length max");
	}
	Check(r.functions.size() == 2, "two constraint functions");
	if (r.functions.size() == 2) {
		Check(r.functions[0].function == "ht_volume" && r.functions[0].HasMin() && r.functions[0].HasMax(), "ht_volume band");
		Check(r.functions[1].function == "vt_volume" && r.functions[1].HasMin() && !r.functions[1].HasMax(), "vt_volume lower bound only");
	}
	CheckClose(r.ks_limit, 1.0, 1e-12, "ks_limit");
	CheckClose(r.f_min_hz, 6.5, 1e-12, "f_min_hz");
	Check(r.has_cm_tolerance, "cm tolerance present");
	CheckClose(r.cm_tolerance, 0.05, 1e-12, "cm tolerance");
	Check(r.cases == s.cases, "cases");
	Check(r.cruise_case == "Cruise" && r.modes_case == "Pull Up", "cruise + modes");
	Check(r.output == "my_drone_opt3", "output");
	Check(r.max_evals == 80 && r.passes == 2 && r.sizing_max_iter == 15, "integer run settings");
	CheckClose(r.budget_hours, 12.5, 1e-12, "budget");
	CheckClose(r.weight_tolerance, 0.02, 1e-12, "weight tolerance");
	Check(r.sizing, "sizing on");
	CheckClose(r.sizing_ftol, 1e-4, 1e-16, "sizing ftol");
	Check(OptimizationProblem(r).empty(), "the reloaded spec is runnable: " + OptimizationProblem(r));
	// the text is stable: writing the reloaded spec gives the same text
	Check(WriteOptimizationYaml(r) == text, "write(read(write(s))) == write(s)");
}

void CheckHandWritten() {
	// The documented shape, written by hand with the optional parts left out.
	const std::string text =
		"aerotelic_optimization: 1\n"
		"project: ../Projects/my_drone.yaml\n"
		"design_variables:\n"
		"- path: entities[name=Wing].model.planform.semi_span\n"
		"  min: 1\n"
		"  max: 2\n"
		"- path: entities[name=Wing].bodies[name=Main].skin_thickness\n"
		"  min: 0.0004\n"
		"  max: 0.004\n"
		"constraints:\n"
		"  structure: {ks_limit: 1, f_min_hz: 6}\n"
		"load_cases:\n"
		"  cases: []\n"
		"run:\n"
		"  output: run7\n"
		"  sizing: false\n";
	const OptimizationSpec r = ReadOptimizationYaml(text);
	Check(r.variables.size() == 2, "two variables");
	Check(r.functions.empty(), "no constraint functions");
	Check(!r.has_cm_tolerance, "no trim block = the project's own tolerance");
	Check(r.cases.empty() && r.cruise_case.empty() && r.modes_case.empty(), "all cases, inferred cruise/modes");
	Check(!r.sizing, "sizing off");
	Check(r.max_evals == 60 && r.passes == 2, "defaults for the unspecified run settings");
	Check(OptimizationProblem(r).empty(), "hand-written spec is runnable: " + OptimizationProblem(r));
	Check(r.description.empty(), "no description");

	bool threw = false;
	try { ReadOptimizationYaml("entities:\n- name: Wing\n"); } catch (const std::exception&) { threw = true; }
	Check(threw, "a project file is refused as an optimisation file");
	threw = false;
	try { ReadOptimizationYaml("aerotelic_optimization: 1\ndesign_variables:\n- min: 1\n"); } catch (const std::exception&) { threw = true; }
	Check(threw, "a variable without a path is refused");
	threw = false;
	try { ReadOptimizationYaml("   \n"); } catch (const std::exception&) { threw = true; }
	Check(threw, "an empty file is refused");
}

void CheckResolve() {
#ifdef _WIN32
	Check(OptimizationResolvePath("C:\\a\\b\\opt.yaml", "my_drone.yaml") == "C:\\a\\b\\my_drone.yaml", "relative project resolves beside the file: " + OptimizationResolvePath("C:\\a\\b\\opt.yaml", "my_drone.yaml"));
	Check(OptimizationResolvePath("C:\\a\\b\\opt.yaml", "..\\run") == "C:\\a\\run", "parent-relative output: " + OptimizationResolvePath("C:\\a\\b\\opt.yaml", "..\\run"));
	Check(OptimizationResolvePath("C:\\a\\b\\opt.yaml", "D:\\x\\p.yaml") == "D:\\x\\p.yaml", "absolute stays");
#endif
	Check(OptimizationResolvePath("/a/b/opt.yaml", "").empty(), "empty stays empty");
}

}  // namespace

int main() {
	try {
		CheckRouting();
		CheckLabels();
		CheckValidator();
		CheckRoundTrip();
		CheckHandWritten();
		CheckResolve();
	} catch (const std::exception& e) {
		std::cout << "FAIL: exception " << e.what() << "\n";
		g_fail++;
	}
	std::cout << "RESULT: " << g_pass << " passed, " << g_fail << " failed\n";
	return g_fail == 0 ? 0 : 1;
}
