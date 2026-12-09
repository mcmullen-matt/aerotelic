#pragma once

#include "CoreMinimal.h"
#include "Commandlets/Commandlet.h"
#include "AerotelicMeasureCommandlet.generated.h"

// BUILD AND MEASURE one wing, headless (2026-12-08): the eyes of the
// wing-authoring agent (ue/tools/wing_author.py), which writes a wing
// parameterisation from an English description and cannot see what it
// wrote. Opens the project exactly as the application does (anchors
// resolved, booleans built, rebuilds drained), finds the named wing entity,
// and writes measure.json in the output directory: the core's MeasureWing
// (wing_measure.hpp -- span, area, aspect ratio, chords, MAC and its
// station, the sweeps of each straight panel, kink, twist, dihedral,
// sections' thickness and camber, flaps, the bodies the mesh builder made,
// the planform outline as arrays) plus, with -Panel, one panel-method solve
// of the wing alone at -Alpha (default 4 degrees) and a second one two
// degrees higher for the lift-curve slope: C_L (pressures and from the
// wake), C_m about the origin, the span loading binned along y for the
// Trefftz-plane span efficiency the Python side fits. No trim, no FEA.
//
//   -run=AerotelicMeasure -MeasureProject=<path to .yaml> -Entity=<wing name>
//        -Out=<directory> [-Panel] [-Alpha=4] [-Bins=40]
//
// (-Project= is Unreal's own switch; the project path goes in -MeasureProject=.)
// Exit 0 when measure.json was written, 1 when the project or the wing could
// not be opened; a failed panel solve is reported inside the file and does
// not change the exit code.
UCLASS()
class UAerotelicMeasureCommandlet : public UCommandlet
{
	GENERATED_BODY()

public:
	virtual int32 Main(const FString& Params) override;
};
