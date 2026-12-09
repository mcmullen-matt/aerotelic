// See wing_author.hpp.

#include "aerotelic/wing_author.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>

#include "aerotelic/airfoil.hpp"
#include "aerotelic/airfoil_dat.hpp"
#include "aerotelic/materials.hpp"

namespace aerotelic {

namespace {

constexpr double kPiA = 3.14159265358979323846;

double Deg(double r) { return r * 180.0 / kPiA; }
double Rad(double d) { return d * kPiA / 180.0; }

std::string Fmt(double v, int prec = 4) {
	std::ostringstream ss;
	ss << std::setprecision(prec) << v;
	return ss.str();
}

// ---- reading the intent ----

void RequireKeys(const YAML::Node& node, const std::set<std::string>& allowed, const std::string& where) {
	if (!node.IsMap()) throw std::invalid_argument(where + ": expected a mapping");
	for (const auto& kv : node) {
		const std::string k = kv.first.as<std::string>();
		if (!allowed.count(k)) throw std::invalid_argument(where + ": unknown key '" + k + "'");
	}
}

std::optional<double> OptNum(const YAML::Node& node, const char* key, const std::string& where) {
	const YAML::Node n = node[key];
	if (!n || n.IsNull()) return std::nullopt;
	try {
		return n.as<double>();
	} catch (const std::exception&) {
		throw std::invalid_argument(where + ": '" + key + "' must be a number");
	}
}

std::string OptStr(const YAML::Node& node, const char* key, const std::string& def) {
	const YAML::Node n = node[key];
	if (!n || n.IsNull()) return def;
	return n.as<std::string>();
}

std::vector<std::array<double, 2>> Pairs(const YAML::Node& node, const char* key, const std::string& where) {
	std::vector<std::array<double, 2>> out;
	const YAML::Node n = node[key];
	if (!n || n.IsNull()) return out;
	if (!n.IsSequence()) throw std::invalid_argument(where + ": '" + key + "' must be a list of [eta, value] pairs");
	for (const YAML::Node& p : n) {
		if (!p.IsSequence() || p.size() != 2) throw std::invalid_argument(where + ": '" + key + "' must be a list of [eta, value] pairs");
		out.push_back({p[0].as<double>(), p[1].as<double>()});
	}
	return out;
}

// ---- curves ----

NurbsSpec PolylineCurve(const std::vector<std::array<double, 2>>& pts) {
	std::vector<std::array<double, 2>> sorted = pts;
	std::sort(sorted.begin(), sorted.end(), [](const auto& a, const auto& b) { return a[0] < b[0]; });
	NurbsSpec s;
	s.degree = 1;
	std::vector<std::vector<double>> rows;
	std::vector<double> knots;
	for (size_t i = 0; i < sorted.size(); ++i) {
		rows.push_back({sorted[i][0], sorted[i][1]});
		if (i > 0 && i + 1 < sorted.size()) knots.push_back(sorted[i][0]);
	}
	s.poles = Mat::FromRows(rows);
	s.weights = std::vector<double>(sorted.size(), 1.0);
	s.interior_knots = knots;
	return s;
}

// A quarter ellipse from (eta 0, x0) with a horizontal tangent to (eta 1,
// x1) with a vertical one: the rational quadratic with the corner control
// point and the middle weight sqrt(2)/2.
NurbsSpec QuarterEllipseCurve(double x0, double x1) {
	NurbsSpec s;
	s.degree = 2;
	s.poles = Mat::FromRows({{0.0, x0}, {1.0, x0}, {1.0, x1}});
	s.weights = std::vector<double>{1.0, std::sqrt(0.5), 1.0};
	s.interior_knots = std::vector<double>{};
	return s;
}

// ---- sizing ----

struct Dims {
	double b = 0.0, S = 0.0, cr = 0.0, ct = 0.0;
};

std::string Strip(const std::string& s) {
	size_t b = s.find_first_not_of(" \t\r\n"), e = s.find_last_not_of(" \t\r\n");
	return b == std::string::npos ? "" : s.substr(b, e - b + 1);
}

std::string NacaDigits(const std::string& text) {
	std::string t = Strip(text);
	// "NACA 2412", "naca2412", "2412"
	std::string digits;
	for (char c : t) if (std::isdigit(static_cast<unsigned char>(c))) digits += c;
	if (digits.size() == 4 && (t.size() == 4 || t.find("naca") != std::string::npos || t.find("NACA") != std::string::npos || t.find("Naca") != std::string::npos)) return digits;
	return "";
}

std::string Stem(const std::string& path) {
	size_t s = path.find_last_of("/\\");
	std::string f = s == std::string::npos ? path : path.substr(s + 1);
	size_t d = f.find_last_of('.');
	return d == std::string::npos ? f : f.substr(0, d);
}

} // namespace

WingIntent ReadWingIntent(const YAML::Node& node) {
	WingIntent w;
	const std::string where = "wing intent";
	RequireKeys(node, {"name", "kind", "span", "semi_span", "area", "aspect_ratio", "root_chord", "tip_chord", "taper_ratio",
		"sweep_deg", "sweep_at", "sweep_fraction", "kink_fraction", "le_sweep_deg", "te_sweep_inboard_deg", "outboard_taper",
		"tip_chord_fraction", "straight_fraction", "twist_root_deg", "twist_tip_deg", "washout_deg", "dihedral_deg",
		"twist_curve", "dihedral_curve", "sections", "controls", "symmetric", "material", "skin_thickness", "rotation_fraction"}, where);
	w.name = OptStr(node, "name", "Wing");
	w.kind = OptStr(node, "kind", "trapezoid");
	if (w.kind == "hershey" || w.kind == "constant_chord" || w.kind == "rectangular") { w.kind = "trapezoid"; w.taper_ratio = 1.0; }
	if (w.kind == "cranked" || w.kind == "crank" || w.kind == "double_trapezoid") w.kind = "double_trap";
	if (w.kind == "ellipse" || w.kind == "elliptical") w.kind = "elliptic";
	if (w.kind != "trapezoid" && w.kind != "double_trap" && w.kind != "elliptic") throw std::invalid_argument(where + ": kind must be trapezoid, double_trap or elliptic (got '" + w.kind + "')");
	w.span = OptNum(node, "span", where);
	w.semi_span = OptNum(node, "semi_span", where);
	w.area = OptNum(node, "area", where);
	w.aspect_ratio = OptNum(node, "aspect_ratio", where);
	w.root_chord = OptNum(node, "root_chord", where);
	w.tip_chord = OptNum(node, "tip_chord", where);
	w.taper_ratio = OptNum(node, "taper_ratio", where);
	w.sweep_deg = OptNum(node, "sweep_deg", where);
	w.sweep_at = OptStr(node, "sweep_at", "le");
	w.sweep_fraction = OptNum(node, "sweep_fraction", where);
	w.kink_fraction = OptNum(node, "kink_fraction", where);
	w.le_sweep_deg = OptNum(node, "le_sweep_deg", where);
	w.te_sweep_inboard_deg = OptNum(node, "te_sweep_inboard_deg", where);
	w.outboard_taper = OptNum(node, "outboard_taper", where);
	w.tip_chord_fraction = OptNum(node, "tip_chord_fraction", where);
	w.straight_fraction = OptNum(node, "straight_fraction", where);
	w.twist_root_deg = OptNum(node, "twist_root_deg", where);
	w.twist_tip_deg = OptNum(node, "twist_tip_deg", where);
	w.washout_deg = OptNum(node, "washout_deg", where);
	w.dihedral_deg = OptNum(node, "dihedral_deg", where);
	w.twist_curve = Pairs(node, "twist_curve", where);
	w.dihedral_curve = Pairs(node, "dihedral_curve", where);
	if (node["symmetric"] && !node["symmetric"].IsNull()) w.symmetric = node["symmetric"].as<bool>();
	w.material = OptStr(node, "material", w.material);
	if (auto t = OptNum(node, "skin_thickness", where)) w.skin_thickness = *t;
	w.rotation_fraction = OptNum(node, "rotation_fraction", where);
	if (const YAML::Node secs = node["sections"]) {
		if (!secs.IsSequence()) throw std::invalid_argument(where + ": 'sections' must be a list");
		int i = 0;
		for (const YAML::Node& s : secs) {
			const std::string sw = "section " + std::to_string(++i);
			WingIntentSection sec;
			if (s.IsScalar()) {
				// "NACA 2412" alone: a section at the root and the tip is meant
				sec.naca = NacaDigits(s.as<std::string>());
				if (sec.naca.empty()) throw std::invalid_argument(sw + ": '" + s.as<std::string>() + "' is not a NACA four-digit code; give {dat: <file>} for another section");
				sec.eta = -1.0; // both ends
			} else {
				RequireKeys(s, {"eta", "naca", "airfoil", "dat", "thickness", "camber", "camber_position", "design_cl", "label"}, sw);
				sec.eta = OptNum(s, "eta", sw).value_or(-1.0);
				const std::string code = OptStr(s, "naca", OptStr(s, "airfoil", ""));
				if (!code.empty()) {
					sec.naca = NacaDigits(code);
					if (sec.naca.empty()) throw std::invalid_argument(sw + ": '" + code + "' is not a NACA four-digit code; give {dat: <file>} for another section");
				}
				sec.dat_path = OptStr(s, "dat", "");
				sec.thickness = OptNum(s, "thickness", sw);
				sec.camber = OptNum(s, "camber", sw);
				sec.camber_position = OptNum(s, "camber_position", sw);
				sec.design_cl = OptNum(s, "design_cl", sw);
				sec.label = OptStr(s, "label", "");
			}
			w.sections.push_back(sec);
		}
	}
	if (const YAML::Node ctrls = node["controls"]) {
		if (!ctrls.IsSequence()) throw std::invalid_argument(where + ": 'controls' must be a list");
		int i = 0;
		for (const YAML::Node& c : ctrls) {
			const std::string cw = "control " + std::to_string(++i);
			RequireKeys(c, {"name", "eta_root", "eta_tip", "chord_fraction", "hinge_fraction", "deflection_deg"}, cw);
			WingIntentControl ctl;
			ctl.name = OptStr(c, "name", "Flap " + std::to_string(i));
			ctl.eta_root = OptNum(c, "eta_root", cw).value_or(ctl.eta_root);
			ctl.eta_tip = OptNum(c, "eta_tip", cw).value_or(ctl.eta_tip);
			ctl.chord_fraction = OptNum(c, "chord_fraction", cw);
			ctl.hinge_fraction = OptNum(c, "hinge_fraction", cw);
			ctl.deflection_deg = OptNum(c, "deflection_deg", cw).value_or(0.0);
			w.controls.push_back(ctl);
		}
	}
	return w;
}

WingAuthoring AuthorWing(const WingIntent& w) {
	WingAuthoring a;
	auto assume = [&](const std::string& s) { a.assumptions.push_back(s); };
	auto note = [&](const std::string& s) { a.notes.push_back(s); };
	auto fail = [&](const std::string& s) { a.errors.push_back(s); };

	// ---- the span ----
	std::optional<double> b = w.span;
	if (!b && w.semi_span) b = 2.0 * *w.semi_span;
	std::optional<double> S = w.area, AR = w.aspect_ratio, cr = w.root_chord, ct = w.tip_chord;
	std::optional<double> lambda = w.taper_ratio;
	if (cr && ct && !lambda) lambda = *ct / *cr;
	for (const auto& [v, name] : {std::pair<std::optional<double>, const char*>{b, "span"}, {S, "area"}, {AR, "aspect ratio"}, {cr, "root chord"}, {ct, "tip chord"}}) {
		if (v && !(*v > 0.0)) fail(std::string(name) + " must be positive");
	}
	if (!a.ok()) return a;

	Dims d;
	PlanformSpec ps;
	const double rf = w.rotation_fraction.value_or(0.25);
	ps.rotation_fraction = rf;

	if (w.kind == "trapezoid") {
		if (!lambda) {
			// a taper from the chords if both are known; else constant chord
			lambda = 1.0;
			if (!(cr && ct)) assume("taper ratio 1 (constant chord)");
		}
		const double lam = *lambda;
		if (!b) {
			if (AR && S) b = std::sqrt(*AR * *S);
			else if (AR && cr) b = *AR * *cr * (1.0 + lam) / 2.0;
			else if (S && cr) b = 2.0 * *S / (*cr * (1.0 + lam));
			else {
				if (!cr) { cr = 1.0; assume("no size given: root chord 1"); }
				if (!AR) { AR = 8.0; assume("aspect ratio 8"); }
				b = *AR * *cr * (1.0 + lam) / 2.0;
			}
		}
		d.b = *b;
		if (cr) {
			d.cr = *cr;
			d.ct = ct ? *ct : lam * d.cr;
			d.S = d.b * 0.5 * (d.cr + d.ct);
			if (S && std::fabs(*S - d.S) > 0.01 * *S) note("over-determined: the span and chords give area " + Fmt(d.S) + ", not the " + Fmt(*S) + " asked");
			if (AR && std::fabs(*AR - d.b * d.b / d.S) > 0.01 * *AR) note("over-determined: the span and chords give aspect ratio " + Fmt(d.b * d.b / d.S) + ", not the " + Fmt(*AR) + " asked");
		} else {
			if (!S) {
				if (AR) S = d.b * d.b / *AR;
				else { AR = 8.0; assume("aspect ratio 8"); S = d.b * d.b / *AR; }
			} else if (AR && std::fabs(*AR - d.b * d.b / *S) > 0.01 * *AR) {
				note("over-determined: the span and area give aspect ratio " + Fmt(d.b * d.b / *S) + ", not the " + Fmt(*AR) + " asked");
			}
			d.S = *S;
			d.cr = 2.0 * d.S / (d.b * (1.0 + lam));
			d.ct = lam * d.cr;
		}
		ps.type = "standard";
		ps.semi_span = 0.5 * d.b;
		ps.root_chord = d.cr;
		ps.tip_chord = d.ct;
		ps.sweep_angle = w.sweep_deg.value_or(0.0);
		double sf = 0.0;
		if (w.sweep_fraction) sf = *w.sweep_fraction;
		else if (w.sweep_at == "le" || w.sweep_at == "leading_edge") sf = 0.0;
		else if (w.sweep_at == "qc" || w.sweep_at == "quarter_chord" || w.sweep_at == "c/4") sf = 0.25;
		else if (w.sweep_at == "mid" || w.sweep_at == "half_chord") sf = 0.5;
		else if (w.sweep_at == "te" || w.sweep_at == "trailing_edge") sf = 1.0;
		else { fail("sweep_at must be le, qc, mid or te (got '" + w.sweep_at + "')"); return a; }
		ps.sweep_fraction = sf;
		if (!w.sweep_deg) assume("no sweep");
	} else if (w.kind == "double_trap") {
		const double k = w.kink_fraction.value_or(0.3);
		if (!w.kink_fraction) assume("kink at 30% of the semi-span");
		if (!(k > 0.0 && k < 1.0)) { fail("kink_fraction must be between 0 and 1"); return a; }
		const double le = w.le_sweep_deg.value_or(w.sweep_deg.value_or(0.0));
		if (!w.le_sweep_deg && !w.sweep_deg) assume("no leading-edge sweep");
		const double te = w.te_sweep_inboard_deg.value_or(0.0);
		if (!w.te_sweep_inboard_deg) assume("inboard trailing edge orthogonal to the flow");
		const double dprime = 0.5 * k * (std::tan(Rad(te)) - std::tan(Rad(le))); // kink chord = root chord + dprime * b
		// What fixes the tip: the tip chord, an outboard taper (tip / kink), or a taper (tip / root).
		auto tip_of = [&](double cr_, double ck_) {
			if (ct) return *ct;
			if (w.outboard_taper) return *w.outboard_taper * ck_;
			if (lambda) return *lambda * cr_;
			return 0.4 * cr_;
		};
		if (!ct && !w.outboard_taper && !lambda) assume("tip chord 0.4 of the root");
		if (!b) {
			if (AR && S) b = std::sqrt(*AR * *S);
			else {
				if (!cr) { cr = 1.0; assume("no size given: root chord 1"); }
				if (!AR) { AR = 8.0; assume("aspect ratio 8"); }
				// 2S/b = k cr + ck + (1-k) ct with ck = cr + d' b, S = b^2/AR: solve the linear equation in b.
				// ct depends on b only through the outboard taper (ct = lo ck).
				double lo = w.outboard_taper ? *w.outboard_taper : -1.0;
				double ct_fixed = ct ? *ct : (lambda ? *lambda * *cr : 0.4 * *cr);
				// 2b/AR = k cr + (cr + d' b)(1 + (1-k) lo)   [outboard taper]   or   k cr + cr + d' b + (1-k) ct_fixed
				double m = lo >= 0.0 ? (1.0 + (1.0 - k) * lo) : 1.0;
				double rhs0 = lo >= 0.0 ? (k * *cr + *cr * m) : (k * *cr + *cr + (1.0 - k) * ct_fixed);
				double coef = 2.0 / *AR - dprime * m;
				if (!(coef > 1e-9)) { fail("the sweeps and aspect ratio leave no positive span"); return a; }
				b = rhs0 / coef;
			}
		}
		d.b = *b;
		const double dd = dprime * d.b;
		if (cr) {
			d.cr = *cr;
			const double ck = d.cr + dd;
			d.ct = tip_of(d.cr, ck);
			d.S = 0.5 * d.b * (k * (d.cr + ck) + (1.0 - k) * (ck + d.ct));
			if (S && std::fabs(*S - d.S) > 0.01 * *S) note("over-determined: the span and chords give area " + Fmt(d.S) + ", not the " + Fmt(*S) + " asked");
			if (AR && std::fabs(*AR - d.b * d.b / d.S) > 0.01 * *AR) note("over-determined: the span and chords give aspect ratio " + Fmt(d.b * d.b / d.S) + ", not the " + Fmt(*AR) + " asked");
		} else {
			if (!S) {
				if (AR) S = d.b * d.b / *AR;
				else { AR = 8.0; assume("aspect ratio 8"); S = d.b * d.b / *AR; }
			} else if (AR && std::fabs(*AR - d.b * d.b / *S) > 0.01 * *AR) {
				note("over-determined: the span and area give aspect ratio " + Fmt(d.b * d.b / *S) + ", not the " + Fmt(*AR) + " asked");
			}
			d.S = *S;
			const double twoS_b = 2.0 * d.S / d.b;
			if (ct) d.cr = (twoS_b - dd - (1.0 - k) * *ct) / (1.0 + k);
			else if (w.outboard_taper) { const double m = 1.0 + (1.0 - k) * *w.outboard_taper; d.cr = (twoS_b - dd * m) / (k + m); }
			else { const double lam = lambda.value_or(0.4); d.cr = (twoS_b - dd) / (1.0 + k + (1.0 - k) * lam); }
			d.ct = tip_of(d.cr, d.cr + dd);
		}
		if (!(d.cr > 0.0) || !(d.cr + dd > 0.0) || !(d.ct >= 0.0)) { fail("the sweeps leave a chord that is not positive (root " + Fmt(d.cr) + ", kink " + Fmt(d.cr + dd) + ", tip " + Fmt(d.ct) + ")"); return a; }
		ps.type = "double_trap";
		ps.semi_span = 0.5 * d.b;
		ps.root_chord = d.cr;
		ps.tip_chord = d.ct;
		ps.kink_fraction = k;
		ps.leading_edge_sweep_angle = le;
		ps.trailing_edge_sweep_angle = te;
	} else { // elliptic
		const double tf = w.tip_chord_fraction.value_or(0.04);
		if (!w.tip_chord_fraction) assume("tip chord capped at 4% of the root (the loft needs a section to end on)");
		if (!(tf >= 0.0 && tf < 1.0)) { fail("tip_chord_fraction must be in [0, 1)"); return a; }
		const double r = kPiA / 4.0 + tf * (1.0 - kPiA / 4.0); // S = b cr r
		if (!b) {
			if (AR && S) b = std::sqrt(*AR * *S);
			else {
				if (!cr) { cr = 1.0; assume("no size given: root chord 1"); }
				if (!AR) { AR = 8.0; assume("aspect ratio 8"); }
				b = *AR * *cr * r;
			}
		}
		d.b = *b;
		if (cr) {
			d.cr = *cr;
			d.S = d.b * d.cr * r;
			if (S && std::fabs(*S - d.S) > 0.01 * *S) note("over-determined: the span and root chord give area " + Fmt(d.S) + ", not the " + Fmt(*S) + " asked");
			if (AR && std::fabs(*AR - d.b * d.b / d.S) > 0.01 * *AR) note("over-determined: the span and root chord give aspect ratio " + Fmt(d.b * d.b / d.S) + ", not the " + Fmt(*AR) + " asked");
		} else {
			if (!S) {
				if (AR) S = d.b * d.b / *AR;
				else { AR = 8.0; assume("aspect ratio 8"); S = d.b * d.b / *AR; }
			} else if (AR && std::fabs(*AR - d.b * d.b / *S) > 0.01 * *AR) {
				note("over-determined: the span and area give aspect ratio " + Fmt(d.b * d.b / *S) + ", not the " + Fmt(*AR) + " asked");
			}
			d.S = *S;
			d.cr = d.S / (d.b * r);
		}
		d.ct = tf * d.cr;
		const double f = w.straight_fraction.value_or(rf);
		if (!(f >= 0.0 && f <= 1.0)) { fail("straight_fraction must be in [0, 1]"); return a; }
		// chord c(eta) = ct + (cr - ct) sqrt(1 - eta^2); the line at fraction f of the chord is straight at x = f cr.
		ps.type = "nurbs";
		ps.semi_span = 0.5 * d.b;
		ps.le_curve = QuarterEllipseCurve(0.0, f * (d.cr - d.ct));
		ps.te_curve = QuarterEllipseCurve(d.cr, f * d.cr + (1.0 - f) * d.ct);
		ps.rotation_fraction = rf;
	}

	// ---- twist and dihedral ----
	if (!w.twist_curve.empty()) {
		ps.twist_curve = PolylineCurve(w.twist_curve);
	} else {
		const double root = w.twist_root_deg.value_or(0.0);
		double tip = root;
		if (w.twist_tip_deg) tip = *w.twist_tip_deg;
		else if (w.washout_deg) tip = root - *w.washout_deg;
		if (w.washout_deg && w.twist_tip_deg && std::fabs(root - *w.twist_tip_deg - *w.washout_deg) > 1e-9) note("both twist_tip_deg and washout_deg given: the tip twist prevails");
		ps.twist_curve = LinearCurveSpec(root, tip);
	}
	if (!w.dihedral_curve.empty()) {
		ps.dihedral_curve = PolylineCurve(w.dihedral_curve);
	} else {
		ps.dihedral_curve = LinearCurveSpec(0.0, std::tan(Rad(w.dihedral_deg.value_or(0.0))));
	}

	// ---- sections ----
	std::vector<WingIntentSection> secs = w.sections;
	if (secs.empty()) {
		WingIntentSection s;
		s.naca = "0012";
		s.eta = -1.0;
		secs.push_back(s);
		assume("no section given: NACA 0012 throughout");
	}
	if (secs.size() == 1) {
		WingIntentSection r = secs[0], t = secs[0];
		r.eta = 0.0; t.eta = 1.0;
		secs = {r, t};
		if (w.sections.size() == 1) assume("one section given: used at the root and the tip");
	}
	for (WingIntentSection& s : secs) {
		if (s.eta < 0.0) { fail("every section needs an eta when more than one is given"); return a; }
	}
	std::sort(secs.begin(), secs.end(), [](const WingIntentSection& x, const WingIntentSection& y) { return x.eta < y.eta; });
	if (secs.front().eta > 1e-9) { WingIntentSection r = secs.front(); r.eta = 0.0; secs.insert(secs.begin(), r); assume("the first section repeated at the root"); }
	if (secs.back().eta < 1.0 - 1e-9) { WingIntentSection t = secs.back(); t.eta = 1.0; secs.push_back(t); assume("the last section repeated at the tip"); }
	for (const WingIntentSection& s : secs) {
		std::shared_ptr<Airfoil> af;
		std::string name = s.label;
		try {
			if (!s.dat_path.empty()) {
				std::ifstream in(s.dat_path);
				if (!in) { fail("section at eta " + Fmt(s.eta) + ": cannot read " + s.dat_path); continue; }
				std::stringstream ss;
				ss << in.rdbuf();
				af = AirfoilFromDatText(ss.str(), Stem(s.dat_path));
				if (name.empty()) name = af->name;
			} else {
				std::string code = s.naca;
				if (code.empty()) {
					// thickness + camber (or design C_l) -> the nearest four-digit code
					const double t = s.thickness.value_or(0.12);
					if (!s.thickness) assume("section at eta " + Fmt(s.eta) + ": 12% thick");
					double m = s.camber.value_or(0.0);
					if (!s.camber && s.design_cl) {
						m = 0.08 * *s.design_cl; // thin-airfoil: a four-digit mean line at p = 0.4 gives C_l(alpha = 0) of about 0.125 per 1% camber
						note("section at eta " + Fmt(s.eta) + ": design C_l " + Fmt(*s.design_cl) + " taken as " + Fmt(100.0 * m, 3) + "% camber (thin-airfoil estimate; verify with the section method)");
					}
					const double p = s.camber_position.value_or(0.4);
					int mi = static_cast<int>(std::lround(m * 100.0)), pi = static_cast<int>(std::lround(p * 10.0)), ti = static_cast<int>(std::lround(t * 100.0));
					mi = std::clamp(mi, 0, 9); pi = std::clamp(pi, 0, 9); ti = std::clamp(ti, 1, 40);
					if (mi == 0) pi = 0;
					if (std::fabs(mi / 100.0 - m) > 5e-4 || std::fabs(ti / 100.0 - t) > 5e-4 || (mi > 0 && std::fabs(pi / 10.0 - p) > 5e-3))
						note("section at eta " + Fmt(s.eta) + ": rounded to the four-digit code (thickness " + Fmt(ti / 100.0) + ", camber " + Fmt(mi / 100.0) + " at " + Fmt(pi / 10.0) + ")");
					char buf[8];
					std::snprintf(buf, sizeof buf, "%d%d%02d", mi, pi, ti);
					code = buf;
				}
				af = Airfoil::Naca4(code);
				if (name.empty()) name = "NACA " + code;
			}
		} catch (const std::exception& e) {
			fail("section at eta " + Fmt(s.eta) + ": " + e.what());
			continue;
		}
		af->name = name;
		WingSectionSpec ws;
		ws.s = s.eta;
		ws.airfoil_curve = af->Serialize();
		ws.airfoil_name = name;
		a.spec.sections.push_back(ws);
	}
	if (!a.ok()) return a;

	// ---- controls ----
	for (const WingIntentControl& c : w.controls) {
		FlapSpec f;
		f.name = c.name;
		f.eta_root = c.eta_root;
		f.eta_tip = c.eta_tip;
		double hinge = 0.75;
		if (c.hinge_fraction) hinge = *c.hinge_fraction;
		else if (c.chord_fraction) hinge = 1.0 - *c.chord_fraction;
		else assume("control '" + c.name + "': 25% of the chord");
		f.hinge_root = f.hinge_tip = hinge;
		f.deflection_deg = c.deflection_deg;
		a.spec.flaps.push_back(f);
	}

	a.spec.name = w.name;
	a.spec.planform = ps;
	a.spec.structure = WingStructureSpec::DefaultFor(a.spec.flaps);
	a.spec.symmetric = w.symmetric.value_or(true);
	if (!w.symmetric) assume("symmetric: one body from tip to tip");

	// The model's own checks, and the canonical (materialised) spec.
	try {
		WingModel model(a.spec);
		model.RequirePositiveChord();
		model.ValidateFlaps();
		model.ValidateStructure();
		a.spec = model.Serialize();
	} catch (const std::exception& e) {
		fail(e.what());
		return a;
	}

	// ---- the entity and its bodies ----
	a.entity.name = w.name;
	a.entity.type = project_yaml::EntityType::Wing;
	a.entity.model = a.spec;
	const Material* mat = FindMaterialPreset(w.material);
	if (mat == nullptr) note("material '" + w.material + "' is not a preset: the bodies carry no material");
	std::vector<std::string> body_names = {"Main"};
	for (const FlapSpec& f : a.spec.flaps) {
		body_names.push_back(f.name);
		if (a.spec.symmetric) body_names.push_back(f.name + " (port)");
	}
	for (const std::string& bn : body_names) {
		project_yaml::ProjectBody pb;
		pb.name = bn;
		if (mat) {
			pb.structure.material = *mat;
			pb.structure.skin_thickness = w.skin_thickness;
		}
		a.entity.bodies.push_back(pb);
	}
	return a;
}

project_yaml::ProjectFile ProjectForWing(const WingAuthoring& a) {
	project_yaml::ProjectFile p;
	p.entities.push_back(a.entity);
	return p;
}

} // namespace aerotelic
