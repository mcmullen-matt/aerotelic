#pragma once

#include "CoreMinimal.h"

// Model > Optimization (2026-12-03): choose which design variables the range
// optimiser (ue/tools/range_opt.py) is allowed to change over a single run, and
// set the minimum, maximum and baseline of each. A variable left unticked is
// held frozen at its baseline and dropped from the simplex, shrinking the
// search. The choices are written to a sidecar JSON beside the project
// (<project>_optimization.json) that the driver reads with --config; the YAML
// project file is untouched.
//
// Modeless; Status receives the status-bar line.
void ShowAerotelicOptimizationDialog(TFunction<void(const FText&)> Status);
