// Build-and-measure for the wing-authoring agent (2026-12-08).
//
// An agent that writes a wing parameterisation from an English description
// cannot see the wing it wrote. This measures a WingModel the way a designer
// reads a three-view: the planform's span, area, aspect ratio, taper, mean
// aerodynamic chord and where it sits, the sweep of each straight panel
// (leading edge, quarter chord, trailing edge), the kink of a cranked wing,
// twist and dihedral along the span, each section's thickness and camber,
// each flap's extent, hinge and area, how far the chord law is from an
// ellipse, and (when the bodies are given) what the mesh builder made of it.
// The planform outline is returned as arrays so a plot can be drawn without
// the application. Everything is in the model's own units and frame
// (starboard half, eta in [0, 1]); areas count both halves, as
// Planform::PlanformArea does.
//
// The JSON writer is here too, so a commandlet or a check writes the same
// file: a flat object whose keys are the field names below.

#pragma once

#include <optional>
#include <string>
#include <vector>

#include "aerotelic/mesh.hpp"
#include "aerotelic/wing_model.hpp"

namespace aerotelic {

// One spanwise station of the planform.
struct WingStationMeasure {
	double eta = 0.0;         // span fraction
	double y = 0.0;           // eta * semi-span
	double x_le = 0.0, x_te = 0.0;
	double chord = 0.0;
	double twist_deg = 0.0;   // the twist curve's value here
	double z = 0.0;           // the dihedral curve's height here
	double dihedral_deg = 0.0;// local slope dz/dy of the dihedral curve
};

// A stretch of span over which the leading and trailing edges are straight
// (a trapezoid has one, a cranked wing two, a polyline planform one per
// segment; a curved edge is cut into pieces where its direction turns).
struct WingPanelMeasure {
	double eta_root = 0.0, eta_tip = 0.0;
	double span = 0.0;             // one side
	double root_chord = 0.0, tip_chord = 0.0;
	double taper_ratio = 0.0;
	double le_sweep_deg = 0.0, qc_sweep_deg = 0.0, te_sweep_deg = 0.0; // positive aft
	double dihedral_deg = 0.0;     // the straight line from the panel's root to its tip
	double area = 0.0;             // both halves
};

struct WingSectionMeasure {
	double eta = 0.0;
	std::string name;
	double thickness_ratio = 0.0;  // t/c, max over the chord
	double x_max_thickness = 0.0;  // chord fraction of that maximum
	double camber_ratio = 0.0;     // max camber / c
	double x_max_camber = 0.0;
	double chord = 0.0;            // the planform's chord at the station
	double le_radius_hint = 0.0;   // 0 when not measured (kept for the agent's report)
};

struct WingFlapMeasure {
	std::string name;
	double eta_root = 0.0, eta_tip = 0.0;
	double span = 0.0;             // one side
	double hinge_root = 0.0, hinge_tip = 0.0; // chord fractions at the flap's ends
	double mean_chord_fraction = 0.0;         // area-weighted (1 - hinge)
	double area = 0.0;             // the flap's plan area, one side
	double deflection_deg = 0.0;   // positive trailing edge down
	double span_fraction_of_semi = 0.0;
};

struct WingBodyMeasure {
	std::string name;
	int vertices = 0, triangles = 0;
	bool closed = false;
	double volume = 0.0;
	double surface_area = 0.0;
	Box3 bounds;
};

struct WingMeasurement {
	std::string name;
	std::string planform_type;     // "standard" | "taper" | "double_trap" | "nurbs"
	bool symmetric = false;

	// Whole wing.
	double semi_span = 0.0, span = 0.0;
	double area = 0.0;             // both halves
	double aspect_ratio = 0.0;
	double root_chord = 0.0, tip_chord = 0.0, taper_ratio = 0.0;
	double mac = 0.0;              // mean aerodynamic chord
	double y_mac = 0.0;            // chord-weighted mean quarter-chord y (the MAC station)
	double x_mac_le = 0.0;         // leading edge at that station (qc_x - mac / 4)
	double qc_x = 0.0, qc_y = 0.0, qc_z = 0.0;
	std::optional<double> kink_fraction, kink_chord; // double_trap, or the first interior panel break
	double le_sweep_deg = 0.0, qc_sweep_deg = 0.0, te_sweep_deg = 0.0; // root to tip, straight line
	double twist_root_deg = 0.0, twist_tip_deg = 0.0;
	double washout_deg = 0.0;      // root twist minus tip twist (positive = tip nose-down relative to the root)
	double dihedral_deg = 0.0;     // root to tip, straight line
	double max_thickness_ratio = 0.0, min_thickness_ratio = 0.0; // over the user sections
	// How far the chord law is from an ellipse of the same root chord and
	// span: rms of (c - c_root sqrt(1 - eta^2)) / c_root over the stations.
	double elliptic_rms_deviation = 0.0;
	// Ditto for a straight taper between the root and tip chords.
	double trapezoid_rms_deviation = 0.0;

	std::vector<WingStationMeasure> stations;
	std::vector<WingPanelMeasure> panels;
	std::vector<WingSectionMeasure> sections;
	std::vector<WingFlapMeasure> flaps;
	std::vector<WingBodyMeasure> bodies;
	std::vector<std::string> notes;
};

// Measures `wing`. `meshes` (the entity's BuildMeshes() result) is optional:
// without it the body list is empty. `n_stations` points along the span for
// the outline and the fits. Never throws for a planform the model would
// build; a planform with a negative chord is measured anyway and noted.
WingMeasurement MeasureWing(const WingModel& wing, const std::vector<NamedMesh>* meshes = nullptr, int n_stations = 41);

// The measurement as JSON text (one object; arrays for the stations, panels,
// sections, flaps and bodies; non-finite numbers written as null).
// `extra_fields` are appended as (key, raw JSON text) pairs.
std::string WingMeasurementToJson(const WingMeasurement& m, const std::vector<std::pair<std::string, std::string>>& extra_fields = {});

// JSON helpers for callers that append extra fields: a quoted, escaped
// string and an array of them.
std::string JsonQuote(const std::string& s);
std::string JsonStringArray(const std::vector<std::string>& v);

} // namespace aerotelic
