#include "aerotelic/optimization_spec.hpp"

#include <cmath>
#include <filesystem>
#include <set>
#include <stdexcept>

#include "yaml-cpp/yaml.h"

namespace aerotelic {

namespace {

// The path grammar's tokens: map keys split on '.', and each bracketed
// selector ("[name=Wing]", "[0]") as its own token.
std::vector<std::string> PathTokens(const std::string& path) {
	std::vector<std::string> out;
	std::string cur;
	for (size_t i = 0; i < path.size(); ++i) {
		const char c = path[i];
		if (c == '.') {
			if (!cur.empty()) { out.push_back(cur); cur.clear(); }
		} else if (c == '[') {
			if (!cur.empty()) { out.push_back(cur); cur.clear(); }
			std::string b = "[";
			++i;
			while (i < path.size() && path[i] != ']') b += path[i++];
			b += ']';
			out.push_back(b);
		} else {
			cur += c;
		}
	}
	if (!cur.empty()) out.push_back(cur);
	return out;
}

std::string NameOf(const std::string& selector) {   // "[name=Wing]" -> "Wing", else ""
	if (selector.rfind("[name=", 0) == 0 && selector.size() > 7) return selector.substr(6, selector.size() - 7);
	return std::string();
}

double ReadBound(const YAML::Node& n, const char* key) {
	const YAML::Node v = n[key];
	if (!v || !v.IsScalar()) return OptimizationVariable::kUnbounded;
	const std::string s = v.Scalar();
	if (s.empty() || s == "~" || s == "null") return OptimizationVariable::kUnbounded;
	return v.as<double>();
}

void WriteBound(YAML::Emitter& out, const char* key, double value) {
	if (value == OptimizationVariable::kUnbounded) return;
	out << YAML::Key << key << YAML::Value << value;
}

}  // namespace

bool IsThicknessPath(const std::string& path) {
	const std::vector<std::string> toks = PathTokens(path);
	if (toks.empty()) return false;
	const std::string& last = toks.back();
	if (last == "skin_thickness") return true;
	if (last != "thickness") return false;
	for (size_t i = 0; i + 1 < toks.size(); ++i)
		if (toks[i] == "structure") return true;
	return false;
}

std::string OptimizationShortLabel(const std::string& path) {
	const std::vector<std::string> toks = PathTokens(path);
	if (toks.empty()) return path;
	// the entity: the first [name=...] selector
	std::string entity;
	size_t after_entity = 0;
	for (size_t i = 0; i < toks.size(); ++i) {
		const std::string n = NameOf(toks[i]);
		if (!n.empty()) { entity = n; after_entity = i + 1; break; }
	}
	// a body skin: "Wing/Main skin"
	for (size_t i = after_entity; i + 2 < toks.size(); ++i) {
		if (toks[i] == "bodies" && !NameOf(toks[i + 1]).empty() && toks.back() == "skin_thickness")
			return (entity.empty() ? "" : entity + "/") + NameOf(toks[i + 1]) + " skin";
	}
	// else the last two components (indices kept), e.g. "twist_curve.poles[1][1]"
	// -- a component is a key plus any selectors that follow it.
	std::vector<std::string> comps;
	for (size_t i = after_entity; i < toks.size(); ++i) {
		if (toks[i][0] == '[' && !comps.empty()) comps.back() += toks[i];
		else comps.push_back(toks[i]);
	}
	std::string tail;
	if (comps.size() >= 2) tail = comps[comps.size() - 2] + "." + comps.back();
	else if (!comps.empty()) tail = comps.back();
	else tail = path;
	return entity.empty() ? tail : entity + " " + tail;
}

std::string OptimizationProblem(const OptimizationSpec& spec) {
	if (spec.project.empty()) return "no project file is named";
	std::set<std::string> seen;
	for (const OptimizationVariable& v : spec.variables) {
		if (v.path.empty()) return "a design variable has no path";
		if (!seen.insert(v.path).second) return "the design variable '" + v.path + "' is listed twice";
		if (v.HasMin() && v.HasMax() && v.max <= v.min) return "design variable '" + v.path + "': max <= min";
		if (IsThicknessPath(v.path) && v.HasMin() && v.min <= 0.0) return "design variable '" + v.path + "': a thickness needs a positive minimum";
	}
	for (const OptimizationConstraintFunction& c : spec.functions) {
		if (c.function.empty()) return "a constraint has no function";
		if (!c.HasMin() && !c.HasMax()) return "constraint '" + c.function + "' has neither a min nor a max";
		if (c.HasMin() && c.HasMax() && c.max <= c.min) return "constraint '" + c.function + "': max <= min";
	}
	if (!(spec.ks_limit > 0.0)) return "the failure-index limit must be positive";
	if (!(spec.f_min_hz >= 0.0)) return "the first-mode floor cannot be negative";
	if (spec.has_cm_tolerance && !(spec.cm_tolerance > 0.0)) return "the C_m tolerance must be positive";
	if (!spec.cases.empty()) {
		std::set<std::string> names(spec.cases.begin(), spec.cases.end());
		if (names.size() != spec.cases.size()) return "a load case is listed twice";
		if (!spec.cruise_case.empty() && !names.count(spec.cruise_case)) return "the cruise case '" + spec.cruise_case + "' is not among the chosen cases";
		if (!spec.modes_case.empty() && !names.count(spec.modes_case)) return "the modes case '" + spec.modes_case + "' is not among the chosen cases";
	}
	if (!spec.cruise_case.empty() && spec.cruise_case == spec.modes_case) return "the cruise case cannot also carry the modes (a structural case does)";
	if (spec.output.empty()) return "no output folder is named";
	if (spec.max_evals < 1) return "max_evals must be at least 1";
	if (!(spec.budget_hours > 0.0)) return "the budget must be positive";
	if (spec.passes < 1 || spec.passes > 5) return "passes must be 1..5";
	if (!(spec.weight_tolerance > 0.0)) return "the weight tolerance must be positive";
	if (spec.sizing_max_iter < 1) return "sizing_max_iter must be at least 1";
	if (!(spec.sizing_ftol > 0.0)) return "sizing_ftol must be positive";
	return std::string();
}

std::string WriteOptimizationYaml(const OptimizationSpec& spec) {
	YAML::Emitter out;
	out.SetDoublePrecision(12);   // a double through a Node would stringify at full precision (materials.cpp)
	out << YAML::BeginMap;
	out << YAML::Key << "aerotelic_optimization" << YAML::Value << spec.version;
	out << YAML::Key << "project" << YAML::Value << spec.project;
	out << YAML::Key << "description" << YAML::Value << spec.description;

	out << YAML::Key << "design_variables" << YAML::Value << YAML::BeginSeq;
	for (const OptimizationVariable& v : spec.variables) {
		out << YAML::BeginMap;
		out << YAML::Key << "path" << YAML::Value << v.path;
		WriteBound(out, "min", v.min);
		WriteBound(out, "max", v.max);
		if (!v.active) out << YAML::Key << "active" << YAML::Value << false;
		if (!v.group.empty()) out << YAML::Key << "group" << YAML::Value << v.group;
		out << YAML::EndMap;
	}
	out << YAML::EndSeq;

	out << YAML::Key << "constraints" << YAML::Value << YAML::BeginMap;
	out << YAML::Key << "functions" << YAML::Value << YAML::BeginSeq;
	for (const OptimizationConstraintFunction& c : spec.functions) {
		out << YAML::BeginMap;
		out << YAML::Key << "function" << YAML::Value << c.function;
		WriteBound(out, "min", c.min);
		WriteBound(out, "max", c.max);
		out << YAML::EndMap;
	}
	out << YAML::EndSeq;
	out << YAML::Key << "structure" << YAML::Value << YAML::Flow << YAML::BeginMap
	    << YAML::Key << "ks_limit" << YAML::Value << spec.ks_limit
	    << YAML::Key << "f_min_hz" << YAML::Value << spec.f_min_hz << YAML::EndMap;
	if (spec.has_cm_tolerance)
		out << YAML::Key << "trim" << YAML::Value << YAML::Flow << YAML::BeginMap
		    << YAML::Key << "cm_tolerance" << YAML::Value << spec.cm_tolerance << YAML::EndMap;
	out << YAML::EndMap;

	out << YAML::Key << "load_cases" << YAML::Value << YAML::BeginMap;
	out << YAML::Key << "cases" << YAML::Value << YAML::Flow << YAML::BeginSeq;
	for (const std::string& c : spec.cases) out << c;
	out << YAML::EndSeq;
	out << YAML::Key << "cruise" << YAML::Value << spec.cruise_case;
	out << YAML::Key << "modes" << YAML::Value << spec.modes_case;
	out << YAML::EndMap;

	out << YAML::Key << "run" << YAML::Value << YAML::BeginMap;
	out << YAML::Key << "output" << YAML::Value << spec.output;
	out << YAML::Key << "max_evals" << YAML::Value << spec.max_evals;
	out << YAML::Key << "budget_hours" << YAML::Value << spec.budget_hours;
	out << YAML::Key << "passes" << YAML::Value << spec.passes;
	out << YAML::Key << "weight_tolerance" << YAML::Value << spec.weight_tolerance;
	out << YAML::Key << "sizing" << YAML::Value << spec.sizing;
	out << YAML::Key << "sizing_max_iter" << YAML::Value << spec.sizing_max_iter;
	out << YAML::Key << "sizing_ftol" << YAML::Value << spec.sizing_ftol;
	out << YAML::EndMap;
	out << YAML::EndMap;
	return std::string(
		"# Aerotelic optimisation process (Model > Optimization): one run of ue/tools/range_opt.py.\n"
		"# Paths are relative to this file. A thickness variable is sized by the inner TACS loop\n"
		"# (its group shares one value); every other variable belongs to the outer simplex.\n") + out.c_str() + "\n";
}

OptimizationSpec ReadOptimizationYaml(const std::string& text) {
	OptimizationSpec spec;
	if (text.find_first_not_of(" \t\r\n") == std::string::npos) throw std::runtime_error("optimisation file: the file is empty");
	YAML::Node root;
	try {
		root = YAML::Load(text);
	} catch (const YAML::Exception& e) {
		throw std::runtime_error(std::string("optimisation file: ") + e.what());
	}
	if (!root.IsMap()) throw std::runtime_error("optimisation file: the file is not a mapping");
	if (!root["aerotelic_optimization"]) throw std::runtime_error("optimisation file: not an Aerotelic optimisation file (no 'aerotelic_optimization' key)");
	try {
		spec.version = root["aerotelic_optimization"].as<int>();
		if (root["project"]) spec.project = root["project"].as<std::string>();
		if (root["description"]) spec.description = root["description"].as<std::string>();

		const YAML::Node vars = root["design_variables"];
		if (vars && !vars.IsNull()) {
			if (!vars.IsSequence()) throw std::runtime_error("optimisation file: design_variables is not a list");
			for (const YAML::Node& n : vars) {
				if (!n.IsMap() || !n["path"]) throw std::runtime_error("optimisation file: a design variable has no path");
				OptimizationVariable v;
				v.path = n["path"].as<std::string>();
				v.min = ReadBound(n, "min");
				v.max = ReadBound(n, "max");
				if (n["active"]) v.active = n["active"].as<bool>();
				if (n["group"]) v.group = n["group"].as<std::string>();
				spec.variables.push_back(v);
			}
		}

		const YAML::Node con = root["constraints"];
		if (con && con.IsMap()) {
			const YAML::Node fns = con["functions"];
			if (fns && !fns.IsNull()) {
				if (!fns.IsSequence()) throw std::runtime_error("optimisation file: constraints.functions is not a list");
				for (const YAML::Node& n : fns) {
					if (!n.IsMap() || !n["function"]) throw std::runtime_error("optimisation file: a constraint has no function");
					OptimizationConstraintFunction c;
					c.function = n["function"].as<std::string>();
					c.min = ReadBound(n, "min");
					c.max = ReadBound(n, "max");
					spec.functions.push_back(c);
				}
			}
			const YAML::Node st = con["structure"];
			if (st && st.IsMap()) {
				if (st["ks_limit"]) spec.ks_limit = st["ks_limit"].as<double>();
				if (st["f_min_hz"]) spec.f_min_hz = st["f_min_hz"].as<double>();
			}
			const YAML::Node tr = con["trim"];
			if (tr && tr.IsMap() && tr["cm_tolerance"]) {
				spec.has_cm_tolerance = true;
				spec.cm_tolerance = tr["cm_tolerance"].as<double>();
			}
		}

		const YAML::Node lc = root["load_cases"];
		if (lc && lc.IsMap()) {
			const YAML::Node cases = lc["cases"];
			if (cases && cases.IsSequence())
				for (const YAML::Node& n : cases) spec.cases.push_back(n.as<std::string>());
			if (lc["cruise"] && !lc["cruise"].IsNull()) spec.cruise_case = lc["cruise"].as<std::string>();
			if (lc["modes"] && !lc["modes"].IsNull()) spec.modes_case = lc["modes"].as<std::string>();
		}

		const YAML::Node run = root["run"];
		if (run && run.IsMap()) {
			if (run["output"] && !run["output"].IsNull()) spec.output = run["output"].as<std::string>();
			if (run["max_evals"]) spec.max_evals = run["max_evals"].as<int>();
			if (run["budget_hours"]) spec.budget_hours = run["budget_hours"].as<double>();
			if (run["passes"]) spec.passes = run["passes"].as<int>();
			if (run["weight_tolerance"]) spec.weight_tolerance = run["weight_tolerance"].as<double>();
			if (run["sizing"]) spec.sizing = run["sizing"].as<bool>();
			if (run["sizing_max_iter"]) spec.sizing_max_iter = run["sizing_max_iter"].as<int>();
			if (run["sizing_ftol"]) spec.sizing_ftol = run["sizing_ftol"].as<double>();
		}
	} catch (const YAML::Exception& e) {
		throw std::runtime_error(std::string("optimisation file: ") + e.what());
	}
	return spec;
}

std::string OptimizationResolvePath(const std::string& spec_file, const std::string& path) {
	if (path.empty()) return path;
	std::filesystem::path p(path);
	if (p.is_absolute()) return p.lexically_normal().string();
	const std::filesystem::path dir = std::filesystem::path(spec_file).parent_path();
	return (dir / p).lexically_normal().string();
}

}  // namespace aerotelic
