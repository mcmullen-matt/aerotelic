// wing_author_cli: the wing-authoring agent's hands and eyes without the
// application (2026-12-08). Reads a wing intent (wing_author.hpp; YAML or
// JSON), authors the wing, writes a project file holding it, builds its
// bodies and writes the measurement (wing_measure.hpp) with the authoring's
// assumptions, notes and errors; or measures a wing already in a project.
//
//   wing_author_cli author  <intent.yaml> --project <out.yaml> [--measure <out.json>] [--no-mesh]
//   wing_author_cli measure <project.yaml> <entity> --measure <out.json> [--no-mesh]
//
// Exit 0 when the wing was authored (or measured) and the files written; 2
// when the intent could not be authored (the JSON still carries the errors);
// 1 on a malformed intent or a file that cannot be read or written.
// Needs the OCCT DLLs on PATH (the core library links them).

#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>

#include <yaml-cpp/yaml.h>

#include "aerotelic/project_yaml.hpp"
#include "aerotelic/wing_author.hpp"
#include "aerotelic/wing_measure.hpp"
#include "aerotelic/wing_model.hpp"

using namespace aerotelic;

namespace {

int Usage() {
	std::fprintf(stderr, "usage:\n  wing_author_cli author <intent.yaml> --project <out.yaml> [--measure <out.json>] [--no-mesh]\n"
		"  wing_author_cli measure <project.yaml> <entity> --measure <out.json> [--no-mesh]\n");
	return 1;
}

bool WriteText(const std::string& path, const std::string& text) {
	std::ofstream out(path, std::ios::binary);
	if (!out) return false;
	out << text;
	return static_cast<bool>(out);
}

std::string MeasureJson(const WingModel& model, bool mesh, const WingAuthoring* authoring, const std::string& project_path) {
	std::vector<NamedMesh> meshes;
	std::vector<std::string> build_errors;
	if (mesh) {
		try {
			meshes = model.BuildMeshes(2e-3);
		} catch (const std::exception& e) {
			build_errors.push_back(std::string("the bodies could not be built: ") + e.what());
		}
	}
	WingMeasurement m = MeasureWing(model, mesh ? &meshes : nullptr);
	for (const std::string& e : build_errors) m.notes.push_back(e);
	std::vector<std::pair<std::string, std::string>> extra;
	if (authoring) {
		std::string auth = "{\"ok\": " + std::string(authoring->ok() && build_errors.empty() ? "true" : "false")
			+ ", \"assumptions\": " + JsonStringArray(authoring->assumptions)
			+ ", \"notes\": " + JsonStringArray(authoring->notes)
			+ ", \"errors\": " + JsonStringArray(authoring->errors) + "}";
		extra.emplace_back("authoring", auth);
	}
	extra.emplace_back("meta", "{\"project\": " + JsonQuote(project_path) + ", \"entity\": " + JsonQuote(model.name) + ", \"built\": " + (mesh ? "true" : "false") + "}");
	return WingMeasurementToJson(m, extra);
}

} // namespace

int main(int argc, char** argv) {
	if (argc < 3) return Usage();
	const std::string mode = argv[1];
	std::string project_out, measure_out, project_in, entity, intent_path;
	bool mesh = true;
	std::vector<std::string> positional;
	for (int i = 2; i < argc; ++i) {
		const std::string a = argv[i];
		if (a == "--project" && i + 1 < argc) project_out = argv[++i];
		else if (a == "--measure" && i + 1 < argc) measure_out = argv[++i];
		else if (a == "--no-mesh") mesh = false;
		else positional.push_back(a);
	}
	try {
		if (mode == "author") {
			if (positional.size() != 1 || project_out.empty()) return Usage();
			intent_path = positional[0];
			std::ifstream in(intent_path);
			if (!in) { std::fprintf(stderr, "cannot read %s\n", intent_path.c_str()); return 1; }
			std::stringstream ss;
			ss << in.rdbuf();
			YAML::Node node = YAML::Load(ss.str());
			WingIntent intent = ReadWingIntent(node);
			WingAuthoring a = AuthorWing(intent);
			if (!a.ok()) {
				if (!measure_out.empty()) {
					std::string js = "{\"authoring\": {\"ok\": false, \"assumptions\": " + JsonStringArray(a.assumptions) + ", \"notes\": " + JsonStringArray(a.notes)
						+ ", \"errors\": " + JsonStringArray(a.errors) + "}}\n";
					WriteText(measure_out, js);
				}
				for (const std::string& e : a.errors) std::fprintf(stderr, "error: %s\n", e.c_str());
				return 2;
			}
			project_yaml::SaveProjectYaml(ProjectForWing(a), project_out);
			WingModel model(a.spec);
			const std::string js = MeasureJson(model, mesh, &a, project_out);
			if (!measure_out.empty() && !WriteText(measure_out, js)) { std::fprintf(stderr, "cannot write %s\n", measure_out.c_str()); return 1; }
			std::printf("RESULT: authored '%s' into %s (%zu assumption(s), %zu note(s))\n", a.spec.name.c_str(), project_out.c_str(), a.assumptions.size(), a.notes.size());
			for (const std::string& s : a.assumptions) std::printf("  assumed: %s\n", s.c_str());
			for (const std::string& s : a.notes) std::printf("  note: %s\n", s.c_str());
			return 0;
		}
		if (mode == "measure") {
			if (positional.size() != 2 || measure_out.empty()) return Usage();
			project_in = positional[0];
			entity = positional[1];
			project_yaml::ProjectFile p = project_yaml::LoadProjectYaml(project_in);
			for (const project_yaml::ProjectEntity& e : p.entities) {
				if (e.name != entity) continue;
				const WingModelSpec* ws = std::get_if<WingModelSpec>(&e.model);
				if (ws == nullptr) { std::fprintf(stderr, "'%s' is not a wing\n", entity.c_str()); return 1; }
				WingModel model(*ws);
				const std::string js = MeasureJson(model, mesh, nullptr, project_in);
				if (!WriteText(measure_out, js)) { std::fprintf(stderr, "cannot write %s\n", measure_out.c_str()); return 1; }
				std::printf("RESULT: measured '%s' of %s\n", entity.c_str(), project_in.c_str());
				return 0;
			}
			std::fprintf(stderr, "no entity named '%s' in %s\n", entity.c_str(), project_in.c_str());
			return 1;
		}
		return Usage();
	} catch (const std::exception& e) {
		std::fprintf(stderr, "error: %s\n", e.what());
		if (!measure_out.empty()) WriteText(measure_out, "{\"authoring\": {\"ok\": false, \"assumptions\": [], \"notes\": [], \"errors\": [" + JsonQuote(e.what()) + "]}}\n");
		return 1;
	}
}
