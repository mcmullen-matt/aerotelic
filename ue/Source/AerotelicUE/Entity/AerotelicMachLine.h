#pragma once

#include "CoreMinimal.h"

#include "aerotelic/tri_panel.hpp"

#include <string>
#include <vector>

// MachLine as a second panel-flow solver (2026-12-11, a spike): the USU
// AeroLab's linear panel method on unstructured triangles -- doublets at
// the VERTICES (linear over each panel, so the potential is continuous
// across edges), constant sources on the panels, the Dirichlet
// (Morino) formulation, automatic wake shedding from edges sharper than an
// angle with a panel facing downstream, GMRES -- run as a child process:
// one VTK polydata of the bodies + one JSON go in, a body VTK with Cp per
// cell and a JSON report come out. Subsonic and supersonic (the
// Prandtl-Glauert equation); only the incompressible case is used here.
//
// The result is poured into the in-house solver's Solution so that
// everything downstream -- Derive, the dialogs, the trims, the loads
// mapping, the commandlets -- reads it unchanged: per body the same
// triangles with centre, normal, area and Cp; the total force and moment
// coefficients over the setup's reference area; the doublet strength at
// each panel as the mean of its vertices' mu. No wake strips are returned
// (MachLine's wake is its own), so the pressure-vs-wake lift check is
// skipped (Solution::lift_from_wake stays unset) and the Trefftz loading
// comes from the binned pressures as before.
//
// The executable: AEROTELIC_MACHLINE (a path to machline.exe), else
// ue/tools/machline/machline.exe (built from the spike with the gfortran
// runtime DLLs beside it). CWD-relative paths and a path with a dot before
// the extension confuse its input reader, so the job directory is a
// dot-free temp folder and the process runs with that folder as its CWD.
namespace AerotelicMachLine
{
	// Where machline.exe is, or empty; OutWhy says what to install.
	FString FindExecutable();
	bool IsAvailable(FString& OutWhy);

	struct FOptions
	{
		// Formulation: "dirichlet-morino" (default) or "dirichlet-source-free".
		FString Formulation = TEXT("dirichlet-morino");
		// "lower" (linear doublet, constant source) or "higher" (quadratic doublet, linear source).
		FString SingularityOrder = TEXT("lower");
		double WakeSheddingAngleDeg = 90.0;
		double ControlPointOffset = 1.1e-5;
		FString MatrixSolver = TEXT("GMRES");
		// Keep the job directory (for a look at the files); default deleted.
		bool bKeepJob = false;
		FString JobDir;   // when set, used instead of a temp folder (kept)
	};

	// Solves the bodies (as tripanel::Solve would: closed, outward, placed)
	// in a free stream of that direction with the in-house Options'
	// symmetry, reference area and moment reference, through MachLine.
	// Throws std::runtime_error with the reason when the process or its
	// files fail.
	aerotelic::tripanel::Solution Solve(const std::vector<aerotelic::tripanel::Body>& Bodies, const aerotelic::Vec3& FreeStream,
		const aerotelic::tripanel::Options& Options, const FOptions& MachLineOptions = FOptions());
}
