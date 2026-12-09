// The translation layer of the wing-authoring agent (2026-12-08): from the
// DESIGN QUANTITIES a description gives -- a planform kind, an aspect ratio,
// a span or a chord, sweeps, a crank, sections by NACA code or by thickness
// and camber or from a .dat file, control surfaces by chord fraction, twist,
// dihedral -- to the WingModelSpec the application builds, deterministically,
// with every figure it had to assume written down. The language model
// writes the WingIntent (a small YAML/JSON form, ReadWingIntent); this code
// does the algebra, so the geometry never depends on the model's arithmetic.
//
// Sizing rules. The span prevails, then the chords, then the area and the
// aspect ratio: give any two of {span, area, aspect ratio, root chord} (with
// a taper) and the rest follow; an over-determined set is honoured in that
// order and noted. With no dimension at all the root chord is taken as 1.
//
//   trapezoid   root/tip chords (or a taper ratio), one sweep at a chord
//               fraction (le | qc | te | a number)
//   double_trap a kink at kink_fraction, leading-edge sweep, inboard
//               trailing-edge sweep (0 = orthogonal to the flow), the tip
//               chord or an outboard taper (tip / kink chord)
//   elliptic    chord c_r sqrt(1 - eta^2) on a straight line at
//               straight_fraction of the chord (0.25 by default), the tip
//               capped at tip_chord_fraction of the root (0.04) so the loft
//               has a section to end on; exact rational quadratics
//
// Sections: "NACA 2412" / "2412"; {thickness, camber, camber_position} or
// {thickness, design_cl} rounded to the nearest four-digit code (noted);
// {dat: path} for a Selig file. One section is used at both ends; none
// means NACA 0012 (noted). Controls become FlapSpecs with the hinge at
// 1 - chord_fraction. The wing is symmetric (one body tip to tip) unless
// told otherwise; the bodies carry the named material preset as a skin.

#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "aerotelic/project_yaml.hpp"
#include "aerotelic/wing_model.hpp"

namespace aerotelic {

struct WingIntentSection {
	double eta = 0.0;
	std::string naca;                 // four digits, with or without "NACA "
	std::string dat_path;             // a Selig .dat file
	std::optional<double> thickness;  // t/c
	std::optional<double> camber;     // max camber / c
	std::optional<double> camber_position; // chord fraction, default 0.4
	std::optional<double> design_cl;  // thin-airfoil: camber ~ 0.08 C_l (noted)
	std::string label;                // display name override
};

struct WingIntentControl {
	std::string name = "Flap";
	double eta_root = 0.55, eta_tip = 0.95;
	std::optional<double> chord_fraction;  // the flap's share of the local chord (default 0.25)
	std::optional<double> hinge_fraction;  // alternatively the hinge's chord fraction
	double deflection_deg = 0.0;           // positive trailing edge down
};

struct WingIntent {
	std::string name = "Wing";
	std::string kind = "trapezoid";        // trapezoid | double_trap | elliptic
	std::optional<double> span, semi_span, area, aspect_ratio, root_chord, tip_chord, taper_ratio;
	// trapezoid
	std::optional<double> sweep_deg;
	std::string sweep_at = "le";           // le | qc | te | mid, or a chord fraction in sweep_fraction
	std::optional<double> sweep_fraction;
	// double_trap
	std::optional<double> kink_fraction, le_sweep_deg, te_sweep_inboard_deg, outboard_taper;
	// elliptic
	std::optional<double> tip_chord_fraction, straight_fraction;
	// twist and dihedral
	std::optional<double> twist_root_deg, twist_tip_deg, washout_deg, dihedral_deg;
	std::vector<std::array<double, 2>> twist_curve;    // (eta, degrees) polyline, overrides the above
	std::vector<std::array<double, 2>> dihedral_curve; // (eta, z / semi-span) polyline
	std::vector<WingIntentSection> sections;
	std::vector<WingIntentControl> controls;
	std::optional<bool> symmetric;
	std::string material = "Aluminium 2024-T3 sheet";
	double skin_thickness = 0.001;
	std::optional<double> rotation_fraction; // the twist axis, default 0.25
};

struct WingAuthoring {
	WingModelSpec spec;
	project_yaml::ProjectEntity entity;  // the wing entity with its bodies
	std::vector<std::string> assumptions; // figures that were not given and were filled in
	std::vector<std::string> notes;       // roundings and approximations
	std::vector<std::string> errors;      // why it cannot be built; empty when ok
	bool ok() const { return errors.empty(); }
};

// The intent from a YAML (or JSON) mapping. Throws std::invalid_argument on
// an unknown key or a malformed value, naming it.
WingIntent ReadWingIntent(const YAML::Node& node);
// The authoring. Never throws for a well-formed intent: problems land in
// `errors` (a flap set the model refuses, a .dat file that cannot be read).
WingAuthoring AuthorWing(const WingIntent& intent);
// A project holding that one entity (metres, kilograms; no masses, no load cases).
project_yaml::ProjectFile ProjectForWing(const WingAuthoring& a);

} // namespace aerotelic
