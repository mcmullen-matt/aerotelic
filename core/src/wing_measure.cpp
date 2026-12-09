// See wing_measure.hpp.

#include "aerotelic/wing_measure.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <limits>
#include <sstream>

namespace aerotelic {

namespace {

constexpr double kPiLocal = 3.14159265358979323846;

double RadToDegLocal(double r) { return r * 180.0 / kPiLocal; }

// The dihedral curve's parameter at which its eta channel reads `eta`. Every
// planform takes the dihedral parameter, not eta, in AirfoilCoordsToXyz; for
// the default linear curve the two coincide, for an edited curve they do not.
double SAtEta(const NurbsCurve& dihedral, double eta) {
	if (eta <= 0.0) return 0.0;
	if (eta >= 1.0) return 1.0;
	std::optional<double> s = dihedral.Inverse(0, eta, eta);
	if (s && *s >= 0.0 && *s <= 1.0) return *s;
	return eta;
}

struct Outline {
	std::vector<double> eta, x_le, x_te, chord, twist, z;
};

Outline SampleOutline(const Planform& p, const std::vector<double>& etas) {
	Outline o;
	const double semi = p.SemiSpan();
	const double rf = p.RotationFraction();
	const Mat probe = Mat::FromRows({{rf, 0.0}});
	for (double eta : etas) {
		const double s = SAtEta(p.DihedralCurveRef(), eta);
		// The rotation point does not move with twist, so the plan-view
		// leading edge is that point less the rotation fraction of the chord.
		const Mat q = p.AirfoilCoordsToXyz(s, probe);
		const double c = p.ChordAt(eta);
		const double x_le = q(0, 0) - rf * c;
		o.eta.push_back(eta);
		o.x_le.push_back(x_le);
		o.x_te.push_back(x_le + c);
		o.chord.push_back(c);
		o.twist.push_back(NURBSPlanform::ValueAtEta(p.TwistCurveRef(), eta));
		o.z.push_back(NURBSPlanform::ValueAtEta(p.DihedralCurveRef(), eta) * semi);
	}
	return o;
}

double SweepDeg(double x0, double x1, double dy) {
	return dy > 0.0 ? RadToDegLocal(std::atan2(x1 - x0, dy)) : 0.0;
}

// The eta values at which the leading or trailing edge changes direction: a
// double trapezoid's kink, a polyline planform's interior poles, or (for any
// other curve) the places a fine sample turns by more than a degree. A
// smoothly curved edge turns everywhere; then there is one panel and a note.
std::vector<double> PanelBreaks(const Planform& p, std::vector<std::string>& notes) {
	std::vector<double> breaks;
	if (p.IsDoubleTrap()) {
		const double k = p.KinkFraction();
		if (k > 1e-9 && k < 1.0 - 1e-9) breaks.push_back(k);
		return breaks;
	}
	if (const auto* np = dynamic_cast<const NURBSPlanform*>(&p)) {
		bool polyline = np->le_curve().degree() == 1 && np->te_curve().degree() == 1;
		if (polyline) {
			for (const NurbsCurve* c : {&np->le_curve(), &np->te_curve()}) {
				const Mat poles = c->poles();
				for (int i = 1; i + 1 < poles.rows(); ++i) breaks.push_back(poles(i, 0));
			}
		} else {
			// Sampled turning test. A crank is an ISOLATED turn -- more than
			// a degree at one sample with the edge straight on both sides;
			// a curved edge turns a little at every sample, and the sum of
			// that smooth turning is what marks it as curved.
			const int n = 201;
			std::vector<double> etas(n);
			for (int i = 0; i < n; ++i) etas[i] = static_cast<double>(i) / (n - 1);
			Outline o = SampleOutline(p, etas);
			const double semi = p.SemiSpan();
			std::vector<double> found;
			double smooth_turning = 0.0;
			for (const std::vector<double>* x : {&o.x_le, &o.x_te}) {
				std::vector<double> turn(n, 0.0); // at sample i, the change of direction between the segments either side
				for (int i = 1; i + 1 < n; ++i) {
					const double a0 = SweepDeg((*x)[i - 1], (*x)[i], semi / (n - 1));
					const double a1 = SweepDeg((*x)[i], (*x)[i + 1], semi / (n - 1));
					turn[i] = a1 - a0;
				}
				for (int i = 1; i + 1 < n; ++i) {
					const bool isolated = std::fabs(turn[i]) > 1.0 && std::fabs(turn[i - 1]) < 0.25 && std::fabs(turn[i + 1]) < 0.25;
					if (isolated) found.push_back(etas[i]);
					else smooth_turning += std::fabs(turn[i]);
				}
			}
			if (smooth_turning > 2.0) notes.push_back("curved leading/trailing edge: the sweeps are the straight root-to-tip lines, the chord law is in the stations");
			std::sort(found.begin(), found.end());
			for (double e : found) {
				if (breaks.empty() || e - breaks.back() > 0.02) breaks.push_back(e);
			}
		}
	}
	std::sort(breaks.begin(), breaks.end());
	std::vector<double> out;
	for (double b : breaks) {
		if (b <= 1e-6 || b >= 1.0 - 1e-6) continue;
		if (out.empty() || b - out.back() > 1e-6) out.push_back(b);
	}
	return out;
}

std::string JsonString(const std::string& s) { return JsonQuote(s); }

} // namespace

std::string JsonQuote(const std::string& s) {
	std::string out = "\"";
	for (char ch : s) {
		switch (ch) {
			case '"': out += "\\\""; break;
			case '\\': out += "\\\\"; break;
			case '\n': out += "\\n"; break;
			case '\r': out += "\\r"; break;
			case '\t': out += "\\t"; break;
			default:
				if (static_cast<unsigned char>(ch) < 0x20) {
					char buf[8];
					std::snprintf(buf, sizeof buf, "\\u%04x", static_cast<unsigned>(static_cast<unsigned char>(ch)));
					out += buf;
				} else {
					out += ch;
				}
		}
	}
	return out + "\"";
}

std::string JsonStringArray(const std::vector<std::string>& v) {
	std::string out = "[";
	for (size_t i = 0; i < v.size(); ++i) {
		if (i) out += ", ";
		out += JsonQuote(v[i]);
	}
	return out + "]";
}

namespace {

std::string JsonNumber(double v) {
	if (!std::isfinite(v)) return "null";
	std::ostringstream ss;
	ss << std::setprecision(12) << v;
	return ss.str();
}

std::string JsonArray(const std::vector<double>& v) {
	std::string out = "[";
	for (size_t i = 0; i < v.size(); ++i) {
		if (i) out += ", ";
		out += JsonNumber(v[i]);
	}
	return out + "]";
}

struct JsonObject {
	std::string text = "{";
	bool first = true;
	void Sep() { if (!first) text += ", "; first = false; }
	void Num(const char* k, double v) { Sep(); text += JsonString(k) + ": " + JsonNumber(v); }
	void Int(const char* k, long long v) { Sep(); text += JsonString(k) + ": " + std::to_string(v); }
	void Bool(const char* k, bool v) { Sep(); text += JsonString(k) + ": " + (v ? "true" : "false"); }
	void Str(const char* k, const std::string& v) { Sep(); text += JsonString(k) + ": " + JsonString(v); }
	void Raw(const char* k, const std::string& v) { Sep(); text += JsonString(k) + ": " + v; }
	void OptNum(const char* k, const std::optional<double>& v) { Sep(); text += JsonString(k) + ": " + (v ? JsonNumber(*v) : std::string("null")); }
	std::string Close() { return text + "}"; }
};

} // namespace

WingMeasurement MeasureWing(const WingModel& wing, const std::vector<NamedMesh>* meshes, int n_stations) {
	WingMeasurement m;
	const Planform& p = wing.planform();
	m.name = wing.name;
	m.planform_type = p.Serialize().type;
	m.symmetric = wing.symmetric;
	m.semi_span = p.SemiSpan();
	m.span = p.Span();
	m.area = p.PlanformArea();
	m.aspect_ratio = p.AspectRatio();
	m.root_chord = p.RootChord();
	m.tip_chord = p.TipChord();
	m.taper_ratio = std::fabs(m.root_chord) > 1e-12 ? m.tip_chord / m.root_chord : 0.0;
	const MacGeometry mac = ComputeMacGeometry(p);
	m.mac = mac.mac;
	m.qc_x = mac.qc_x; m.qc_y = mac.qc_y; m.qc_z = mac.qc_z;
	m.y_mac = mac.qc_y;
	m.x_mac_le = mac.qc_x - 0.25 * mac.mac;

	if (auto neg = wing.NegativeChordRange()) {
		std::ostringstream ss;
		ss << std::setprecision(4) << "negative chord between eta " << neg->first << " and " << neg->second << ": the model will refuse to build this planform";
		m.notes.push_back(ss.str());
	}

	// Stations.
	n_stations = std::max(n_stations, 3);
	std::vector<double> etas(n_stations);
	for (int i = 0; i < n_stations; ++i) etas[i] = static_cast<double>(i) / (n_stations - 1);
	std::vector<double> breaks = PanelBreaks(p, m.notes);
	for (double b : breaks) etas.push_back(b);
	std::sort(etas.begin(), etas.end());
	etas.erase(std::unique(etas.begin(), etas.end(), [](double a, double b) { return std::fabs(a - b) < 1e-9; }), etas.end());
	const Outline o = SampleOutline(p, etas);
	for (size_t i = 0; i < etas.size(); ++i) {
		WingStationMeasure st;
		st.eta = etas[i];
		st.y = etas[i] * m.semi_span;
		st.x_le = o.x_le[i];
		st.x_te = o.x_te[i];
		st.chord = o.chord[i];
		st.twist_deg = o.twist[i];
		st.z = o.z[i];
		// Local dihedral: central difference of the dihedral curve.
		const double h = 1e-3;
		const double e0 = std::max(0.0, etas[i] - h), e1 = std::min(1.0, etas[i] + h);
		const double z0 = NURBSPlanform::ValueAtEta(p.DihedralCurveRef(), e0), z1 = NURBSPlanform::ValueAtEta(p.DihedralCurveRef(), e1);
		st.dihedral_deg = (e1 > e0) ? RadToDegLocal(std::atan2(z1 - z0, e1 - e0)) : 0.0;
		m.stations.push_back(st);
	}

	// Whole-wing lines, root to tip.
	const Outline ends = SampleOutline(p, {0.0, 1.0});
	m.le_sweep_deg = SweepDeg(ends.x_le[0], ends.x_le[1], m.semi_span);
	m.te_sweep_deg = SweepDeg(ends.x_te[0], ends.x_te[1], m.semi_span);
	m.qc_sweep_deg = SweepDeg(ends.x_le[0] + 0.25 * ends.chord[0], ends.x_le[1] + 0.25 * ends.chord[1], m.semi_span);
	m.twist_root_deg = ends.twist[0];
	m.twist_tip_deg = ends.twist[1];
	m.washout_deg = ends.twist[0] - ends.twist[1];
	m.dihedral_deg = RadToDegLocal(std::atan2(ends.z[1] - ends.z[0], m.semi_span));

	// Panels between the breaks.
	{
		std::vector<double> edges = {0.0};
		for (double b : breaks) edges.push_back(b);
		edges.push_back(1.0);
		const Outline at = SampleOutline(p, edges);
		for (size_t k = 0; k + 1 < edges.size(); ++k) {
			WingPanelMeasure pm;
			pm.eta_root = edges[k];
			pm.eta_tip = edges[k + 1];
			pm.span = (pm.eta_tip - pm.eta_root) * m.semi_span;
			pm.root_chord = at.chord[k];
			pm.tip_chord = at.chord[k + 1];
			pm.taper_ratio = std::fabs(pm.root_chord) > 1e-12 ? pm.tip_chord / pm.root_chord : 0.0;
			pm.le_sweep_deg = SweepDeg(at.x_le[k], at.x_le[k + 1], pm.span);
			pm.te_sweep_deg = SweepDeg(at.x_te[k], at.x_te[k + 1], pm.span);
			pm.qc_sweep_deg = SweepDeg(at.x_le[k] + 0.25 * at.chord[k], at.x_le[k + 1] + 0.25 * at.chord[k + 1], pm.span);
			pm.dihedral_deg = pm.span > 0.0 ? RadToDegLocal(std::atan2(at.z[k + 1] - at.z[k], pm.span)) : 0.0;
			// Both halves, trapezoidal on the sampled stations inside the panel.
			double a = 0.0;
			for (size_t i = 0; i + 1 < m.stations.size(); ++i) {
				const WingStationMeasure& s0 = m.stations[i];
				const WingStationMeasure& s1 = m.stations[i + 1];
				if (s0.eta < pm.eta_root - 1e-9 || s1.eta > pm.eta_tip + 1e-9) continue;
				a += 0.5 * (s0.chord + s1.chord) * (s1.y - s0.y);
			}
			pm.area = 2.0 * a;
			m.panels.push_back(pm);
		}
		if (!breaks.empty()) {
			m.kink_fraction = breaks.front();
			m.kink_chord = p.ChordAt(breaks.front());
		}
	}

	// Sections.
	double t_max = -1.0, t_min = 1e300;
	for (const WingSection& sec : wing.sections()) {
		WingSectionMeasure sm;
		sm.eta = sec.s;
		if (sec.airfoil) {
			sm.name = sec.airfoil->name;
			const auto [xt, t] = sec.airfoil->MaxThickness();
			const auto [xc, c] = sec.airfoil->MaxCamber();
			sm.thickness_ratio = t;
			sm.x_max_thickness = xt;
			sm.camber_ratio = c;
			sm.x_max_camber = xc;
			t_max = std::max(t_max, t);
			t_min = std::min(t_min, t);
		}
		sm.chord = p.ChordAt(sec.s);
		m.sections.push_back(sm);
	}
	if (!m.sections.empty()) {
		m.max_thickness_ratio = t_max;
		m.min_thickness_ratio = t_min;
	}
	if (m.sections.empty()) m.notes.push_back("no sections: the wing has a planform but no airfoils, nothing can be built");

	// Flaps.
	for (const FlapSpec& f : wing.flaps) {
		WingFlapMeasure fm;
		fm.name = f.name;
		fm.eta_root = f.eta_root;
		fm.eta_tip = f.eta_tip;
		fm.span = (f.eta_tip - f.eta_root) * m.semi_span;
		fm.span_fraction_of_semi = f.eta_tip - f.eta_root;
		fm.hinge_root = f.hinge_root;
		fm.hinge_tip = f.hinge_tip;
		fm.deflection_deg = f.deflection_deg;
		const int n = 50;
		double area = 0.0, chord_int = 0.0;
		double prev_c = 0.0, prev_fc = 0.0;
		for (int i = 0; i <= n; ++i) {
			const double eta = f.eta_root + (f.eta_tip - f.eta_root) * i / n;
			double h = f.hinge_root + (f.hinge_tip - f.hinge_root) * (n > 0 ? static_cast<double>(i) / n : 0.0);
			try { h = wing.HingeFraction(f, eta); } catch (const std::exception&) {}
			const double c = p.ChordAt(eta);
			const double fc = (1.0 - h) * c;
			if (i > 0) {
				const double dy = (f.eta_tip - f.eta_root) * m.semi_span / n;
				area += 0.5 * (prev_fc + fc) * dy;
				chord_int += 0.5 * (prev_c + c) * dy;
			}
			prev_c = c; prev_fc = fc;
		}
		fm.area = area;
		fm.mean_chord_fraction = chord_int > 0.0 ? area / chord_int : 0.0;
		m.flaps.push_back(fm);
	}

	// Chord-law fits.
	{
		double se = 0.0, st = 0.0;
		int n = 0;
		const double cr = m.root_chord, ct = m.tip_chord;
		for (const WingStationMeasure& s : m.stations) {
			const double c_ell = cr * std::sqrt(std::max(0.0, 1.0 - s.eta * s.eta));
			const double c_trap = cr + (ct - cr) * s.eta;
			se += (s.chord - c_ell) * (s.chord - c_ell);
			st += (s.chord - c_trap) * (s.chord - c_trap);
			++n;
		}
		const double scale = std::fabs(cr) > 1e-12 ? std::fabs(cr) : 1.0;
		m.elliptic_rms_deviation = n ? std::sqrt(se / n) / scale : 0.0;
		m.trapezoid_rms_deviation = n ? std::sqrt(st / n) / scale : 0.0;
	}

	// Bodies.
	if (meshes) {
		for (const NamedMesh& nm : *meshes) {
			WingBodyMeasure bm;
			bm.name = nm.name;
			bm.vertices = static_cast<int>(nm.mesh.vertices.size());
			bm.triangles = static_cast<int>(nm.mesh.triangles.size());
			bm.closed = nm.mesh.IsClosedManifold();
			bm.volume = nm.mesh.SignedVolume();
			bm.surface_area = nm.mesh.SurfaceArea();
			bm.bounds = nm.mesh.Bounds();
			if (!bm.closed) m.notes.push_back("body '" + nm.name + "' is not a closed manifold");
			if (bm.volume <= 0.0) m.notes.push_back("body '" + nm.name + "' has non-positive volume (inside out or empty)");
			m.bodies.push_back(bm);
		}
	}
	return m;
}

std::string WingMeasurementToJson(const WingMeasurement& m, const std::vector<std::pair<std::string, std::string>>& extra_fields) {
	JsonObject j;
	j.Str("name", m.name);
	j.Str("planform_type", m.planform_type);
	j.Bool("symmetric", m.symmetric);
	j.Num("semi_span", m.semi_span);
	j.Num("span", m.span);
	j.Num("area", m.area);
	j.Num("aspect_ratio", m.aspect_ratio);
	j.Num("root_chord", m.root_chord);
	j.Num("tip_chord", m.tip_chord);
	j.Num("taper_ratio", m.taper_ratio);
	j.Num("mac", m.mac);
	j.Num("y_mac", m.y_mac);
	j.Num("x_mac_le", m.x_mac_le);
	j.Num("qc_x", m.qc_x);
	j.Num("qc_y", m.qc_y);
	j.Num("qc_z", m.qc_z);
	j.OptNum("kink_fraction", m.kink_fraction);
	j.OptNum("kink_chord", m.kink_chord);
	j.Num("le_sweep_deg", m.le_sweep_deg);
	j.Num("qc_sweep_deg", m.qc_sweep_deg);
	j.Num("te_sweep_deg", m.te_sweep_deg);
	j.Num("twist_root_deg", m.twist_root_deg);
	j.Num("twist_tip_deg", m.twist_tip_deg);
	j.Num("washout_deg", m.washout_deg);
	j.Num("dihedral_deg", m.dihedral_deg);
	j.Num("max_thickness_ratio", m.max_thickness_ratio);
	j.Num("min_thickness_ratio", m.min_thickness_ratio);
	j.Num("elliptic_rms_deviation", m.elliptic_rms_deviation);
	j.Num("trapezoid_rms_deviation", m.trapezoid_rms_deviation);

	// Stations as parallel arrays (easy to plot).
	{
		std::vector<double> eta, y, x_le, x_te, chord, twist, z, dihedral;
		for (const WingStationMeasure& s : m.stations) {
			eta.push_back(s.eta); y.push_back(s.y); x_le.push_back(s.x_le); x_te.push_back(s.x_te);
			chord.push_back(s.chord); twist.push_back(s.twist_deg); z.push_back(s.z); dihedral.push_back(s.dihedral_deg);
		}
		JsonObject st;
		st.Raw("eta", JsonArray(eta));
		st.Raw("y", JsonArray(y));
		st.Raw("x_le", JsonArray(x_le));
		st.Raw("x_te", JsonArray(x_te));
		st.Raw("chord", JsonArray(chord));
		st.Raw("twist_deg", JsonArray(twist));
		st.Raw("z", JsonArray(z));
		st.Raw("dihedral_deg", JsonArray(dihedral));
		j.Raw("stations", st.Close());
	}
	{
		std::string arr = "[";
		for (size_t i = 0; i < m.panels.size(); ++i) {
			const WingPanelMeasure& pm = m.panels[i];
			JsonObject o;
			o.Num("eta_root", pm.eta_root); o.Num("eta_tip", pm.eta_tip); o.Num("span", pm.span);
			o.Num("root_chord", pm.root_chord); o.Num("tip_chord", pm.tip_chord); o.Num("taper_ratio", pm.taper_ratio);
			o.Num("le_sweep_deg", pm.le_sweep_deg); o.Num("qc_sweep_deg", pm.qc_sweep_deg); o.Num("te_sweep_deg", pm.te_sweep_deg);
			o.Num("dihedral_deg", pm.dihedral_deg); o.Num("area", pm.area);
			if (i) arr += ", ";
			arr += o.Close();
		}
		j.Raw("panels", arr + "]");
	}
	{
		std::string arr = "[";
		for (size_t i = 0; i < m.sections.size(); ++i) {
			const WingSectionMeasure& s = m.sections[i];
			JsonObject o;
			o.Num("eta", s.eta); o.Str("name", s.name); o.Num("thickness_ratio", s.thickness_ratio); o.Num("x_max_thickness", s.x_max_thickness);
			o.Num("camber_ratio", s.camber_ratio); o.Num("x_max_camber", s.x_max_camber); o.Num("chord", s.chord);
			if (i) arr += ", ";
			arr += o.Close();
		}
		j.Raw("sections", arr + "]");
	}
	{
		std::string arr = "[";
		for (size_t i = 0; i < m.flaps.size(); ++i) {
			const WingFlapMeasure& f = m.flaps[i];
			JsonObject o;
			o.Str("name", f.name); o.Num("eta_root", f.eta_root); o.Num("eta_tip", f.eta_tip); o.Num("span", f.span);
			o.Num("span_fraction_of_semi", f.span_fraction_of_semi); o.Num("hinge_root", f.hinge_root); o.Num("hinge_tip", f.hinge_tip);
			o.Num("mean_chord_fraction", f.mean_chord_fraction); o.Num("area", f.area); o.Num("deflection_deg", f.deflection_deg);
			if (i) arr += ", ";
			arr += o.Close();
		}
		j.Raw("flaps", arr + "]");
	}
	{
		std::string arr = "[";
		for (size_t i = 0; i < m.bodies.size(); ++i) {
			const WingBodyMeasure& b = m.bodies[i];
			JsonObject o;
			o.Str("name", b.name); o.Int("vertices", b.vertices); o.Int("triangles", b.triangles); o.Bool("closed", b.closed);
			o.Num("volume", b.volume); o.Num("surface_area", b.surface_area);
			o.Raw("bounds_min", JsonArray({b.bounds.min.x, b.bounds.min.y, b.bounds.min.z}));
			o.Raw("bounds_max", JsonArray({b.bounds.max.x, b.bounds.max.y, b.bounds.max.z}));
			if (i) arr += ", ";
			arr += o.Close();
		}
		j.Raw("bodies", arr + "]");
	}
	j.Raw("notes", JsonStringArray(m.notes));
	for (const auto& [k, raw] : extra_fields) j.Raw(k.c_str(), raw);
	return j.Close() + "\n";
}

} // namespace aerotelic
