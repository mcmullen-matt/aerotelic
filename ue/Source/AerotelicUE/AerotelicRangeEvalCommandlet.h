#pragma once

#include "CoreMinimal.h"
#include "Commandlets/Commandlet.h"
#include "AerotelicRangeEvalCommandlet.generated.h"

// ONE EVALUATION of an aerostructural design, headless (2026-12-01, Matt:
// "perform an aerostructural optimization that attempts to maximize the
// range of this electric vehicle"). The optimiser itself is a Python
// driver (ue/tools/range_opt.py, a Nelder-Mead simplex as the span-load
// optimiser's) that calls this once per design point; this commandlet does
// everything that needs the document:
//
//   1. opens the project and APPLIES THE DESIGN (a JSON file): the main
//      wing's semi-span, chord multipliers at root and tip (anchored on the
//      quarter-chord line, so the wing does not move), twist pole
//      increments; the tailplane's chord multiplier; skin thicknesses per
//      body; the wings' rib and spar web thicknesses; the fuselage's frame
//      and longeron thicknesses -- then rebuilds everything (the structure
//      layers, the boolean result);
//   2. weighs the chosen boolean result with the project's point masses;
//   3. RECOMPUTES THE V-n CASES for that weight (Matt's rule): Case 1 at
//      the positive stall line and n_max (V_A), Case 2 at 1.5 V_A and n_max,
//      Case 3 at 1.5 V_A and n_min, Case 4 at the negative stall line and
//      n_min; writes them into the document's load cases;
//   4. TRIMS each case (the application's TrimDriver, driven synchronously
//      as the Boolean probe does) with |C_m| < 0.05 about the mass centre
//      (Matt's tolerance; the lift tolerance stays the application's) and
//      stores the pressure field as the dialogs would;
//   5. builds each case's FEA model (the shared FeaCaseState engine: skins
//      and layers, mass items on RBE3, hinge ties, mapped pressures, free
//      flight) and runs it on TACS, keeping the job directory for the
//      Python sizing loop (FRequest::JobDir); the first case also asks for
//      the natural frequencies and their thickness sensitivities;
//   6. trims the CRUISE condition (n = 1 at the design's cruise speed) and
//      reports L/D with the flat-plate skin friction at that speed, plus the
//      configuration's span loading for the Trefftz-plane induced drag the
//      driver computes;
//   7. saves the design as a project file and everything measured as
//      result.json in the output directory.
//
//   -run=AerotelicRangeEval -RangeProject=<path to .yaml> -Design=<path to .json>
//        -Out=<directory> [-NoFea] [-NoCruise] [-Modes=3]
//
// (-Project= is Unreal's own switch; the project path goes in -RangeProject=.)
// Exit 0 when every requested step produced a result (converged or not --
// the driver reads the figures), 1 when the design could not be built at
// all.
UCLASS()
class UAerotelicRangeEvalCommandlet : public UCommandlet
{
	GENERATED_BODY()

public:
	virtual int32 Main(const FString& Params) override;
};
