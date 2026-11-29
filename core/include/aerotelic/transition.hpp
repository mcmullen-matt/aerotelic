#pragma once

// The one default for the simple transition criterion shared by the
// Section Aerodynamics cue (section_aero.hpp, SectionAeroRequest) and the
// Panel Method's flat-plate skin friction (tri_panel.hpp,
// SkinFrictionOptions): a laminar run is taken to turn turbulent where its
// running-length Reynolds number Re_x = V_e s / nu reaches this value. Both
// sides must quote this constant so that the two analyses agree; each
// dialog exposes the value for the user to override per run.
//
// Literature (2026-11-28 review, see SESSION_LOG): for a smooth flat plate
// at zero pressure gradient the engineering default is Re_x 5e5 (White,
// Anderson, Incropera, Fox & McDonald; range 3e5-3e6 quoted). Schlichting
// gives 3.5e5-1e6 depending on free-stream turbulence. The quiet-flow upper
// bound is Schubauer & Skramstad's 2.8e6 (NACA Rep. 909, turbulence below
// ~0.08%), which the e^N method with N = 9 reproduces and Michel's
// criterion puts near 2e6; through Mack's N = -8.43 - 2.4 ln(Tu) the
// textbook 5e5 corresponds to N about 3 (Tu about 1%), 3.5e6 to N about
// 10 (Tu about 0.05%, flight or a very quiet tunnel). The default was
// 3.5e6 from 2026-11-11 to 2026-11-28.

namespace aerotelic {

inline constexpr double kDefaultTransitionReX = 5.0e5;

}  // namespace aerotelic
