#pragma once

// OPTIMISATION PROCESS (Model > Optimization, 2026-12-07, Matt's decision):
// ONE standalone YAML file drives one run of the range optimiser
// (ue/tools/range_opt.py). It lives beside the project it names, several per
// project (an optimisation set-up never changes the project itself), and it
// replaces three earlier files: the <project>_optimization.json sidecar (the
// variables and constraint bands), groups.json (the sizing's thickness
// groups) and <project>_extra.json (fixed skins + trim warm starts).
//
//   aerotelic_optimization: 1
//   project: my_drone.yaml            # beside this file, or absolute
//   description: ''
//   design_variables:
//   - path: entities[name=Wing].model.planform.semi_span
//     min: 0
//     max: 3
//   - path: entities[name=Wing].bodies[name=Main].skin_thickness
//     min: 0.0004
//     max: 0.004
//     group: wing_skin                # thicknesses in one group share one sized value
//   - path: ...
//     active: false                   # held at the project's value
//   constraints:
//     functions:
//     - function: ht_volume
//       min: 0.72
//       max: 1.08
//     structure: {ks_limit: 1, f_min_hz: 6}
//     trim: {cm_tolerance: 0.05}      # optional: absent = the project's own
//   load_cases:
//     cases: [Pull Up, Push Over, Cruise]   # names from the project's load_cases.aero; empty = all
//     cruise: Cruise                        # the range operating point; empty = V_C anchor / "Cruise"
//     modes: Pull Up                        # the case that carries the modal analysis; empty = first non-cruise
//   run:
//     output: my_drone_opt3           # beside this file, or absolute
//     max_evals: 60
//     budget_hours: 10
//     passes: 2
//     weight_tolerance: 0.02
//     sizing: true
//     sizing_max_iter: 12
//     sizing_ftol: 1.0e-4
//
// WHICH LOOP A VARIABLE BELONGS TO IS NOT A CHOICE. The inner loop is the
// TACS adjoint sizing, and the only quantities it has sensitivities for are
// shell thicknesses; a thickness left to the outer simplex would be
// overwritten by the sizing in the same evaluation (a dead variable). So a
// variable whose path ends in a thickness leaf (IsThicknessPath) is a sizing
// variable, everything else is a simplex variable, and the file carries no
// loop key. What the user does say for a thickness is its GROUP (which
// bodies share one value) and its bounds. With run.sizing false the
// thickness variables are held at their baselines and reported.
//
// Both readers -- this (the dialog) and range_opt.py (PyYAML) -- parse the
// same text; the Python side mirrors IsThicknessPath. A variable's baseline
// is never stored here: it is the value in the project at run time.

#include <string>
#include <vector>

namespace aerotelic {

// One design variable: a path into the project YAML (dotted map keys, list
// elements by `[name=X]` or `[index]`; the grammar range_opt.py navigates),
// absolute bounds in the field's own units (NaN = unbounded on that side),
// and for a thickness its sizing group (empty = its own group).
struct OptimizationVariable {
	std::string path;
	double min = kUnbounded;
	double max = kUnbounded;
	bool active = true;
	std::string group;

	static constexpr double kUnbounded = -1.0e300;   // sentinel for "no bound" (reads as blank)
	bool HasMin() const { return min != kUnbounded; }
	bool HasMax() const { return max != kUnbounded; }
};

// A bounded derived quantity (a CONSTRAINT_FUNCTIONS key in range_opt.py:
// ht_volume, vt_volume, ...) held inside [min, max] by a penalty.
struct OptimizationConstraintFunction {
	std::string function;
	double min = OptimizationVariable::kUnbounded;
	double max = OptimizationVariable::kUnbounded;
	bool HasMin() const { return min != OptimizationVariable::kUnbounded; }
	bool HasMax() const { return max != OptimizationVariable::kUnbounded; }
};

struct OptimizationSpec {
	int version = 1;
	std::string project;         // path of the project YAML, relative to this file or absolute
	std::string description;
	std::vector<OptimizationVariable> variables;

	// constraints
	std::vector<OptimizationConstraintFunction> functions;
	double ks_limit = 1.0;       // every component's discrete-KS failure index <= this
	double f_min_hz = 6.0;       // first elastic mode >= this
	bool has_cm_tolerance = false;
	double cm_tolerance = 0.05;  // |C_m| a trim must reach; only when has_cm_tolerance

	// load cases (names from the project's load_cases.aero)
	std::vector<std::string> cases;   // empty: all of the project's aero cases
	std::string cruise_case;          // empty: the V_C-anchored case or one named "Cruise"
	std::string modes_case;           // empty: the first non-cruise case

	// run
	std::string output;          // the run directory, relative to this file or absolute
	int max_evals = 60;
	double budget_hours = 10.0;
	int passes = 2;
	double weight_tolerance = 0.02;
	bool sizing = true;
	int sizing_max_iter = 12;
	double sizing_ftol = 1.0e-4;
};

// The routing rule: a path whose last component is a shell thickness
// (`skin_thickness`, or `thickness` under a structure's ribs / spars /
// frames / stringers) is sized by the inner loop. Mirrored in range_opt.py.
bool IsThicknessPath(const std::string& path);

// A compact label for a path ("Wing planform.semi_span", "Wing/Main skin"),
// the same range_opt.py prints; and the default group name of a thickness
// path when the user gives none (one group per variable).
std::string OptimizationShortLabel(const std::string& path);

// Why the spec cannot be run (empty when it can): no project, a variable
// without a path or with max <= min, a duplicate path, a constraint with no
// bound, a cruise/modes case not among the chosen cases, a non-positive
// budget, ...
std::string OptimizationProblem(const OptimizationSpec& spec);

// The file text (with a header comment) and its reader. The reader throws
// std::runtime_error with the reason on malformed text; it does NOT run
// OptimizationProblem (a half-written file from the dialog must still load),
// callers that are about to run do.
std::string WriteOptimizationYaml(const OptimizationSpec& spec);
OptimizationSpec ReadOptimizationYaml(const std::string& text);

// Resolve `project` / `output` against the directory of the spec file.
std::string OptimizationResolvePath(const std::string& spec_file, const std::string& path);

}  // namespace aerotelic
