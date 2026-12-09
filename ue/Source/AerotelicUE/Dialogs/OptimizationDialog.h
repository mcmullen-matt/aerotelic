#pragma once

#include "CoreMinimal.h"

// Model > Optimization (2026-12-03; one-file form 2026-12-07): edit ONE
// standalone optimisation YAML beside the project -- the design variables with
// their bounds (a thickness carries its sizing group and is the inner TACS
// loop's; everything else the outer simplex's), the constraints, which of the
// project's load cases run, and the run settings -- and launch/watch
// ue/tools/range_opt.py on it. Several files may sit beside one project; the
// project itself is never touched. core/optimization_spec.hpp is the schema.
//
// Modeless; Status receives the status-bar line.
void ShowAerotelicOptimizationDialog(TFunction<void(const FText&)> Status);
