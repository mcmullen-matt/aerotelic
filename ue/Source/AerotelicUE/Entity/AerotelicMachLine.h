#pragma once

#include "CoreMinimal.h"

#include "aerotelic/tri_panel.hpp"

#include <string>
#include <vector>

// MachLine as a second panel-flow solver (2026-12-11, a spike): the USU
// AeroLab's linear panel method on unstructured triangles -- doublets at
// the VERTICES (linear over each panel, so the potential is continuous
// across edges), constant sources on the panels, the Dirichlet
// (Morino) formulation, GMRES -- run as a child process: one VTK polydata
// of the bodies + one JSON (+ the wake file below) go in, a body VTK with
// Cp per cell and mu per vertex and a JSON report come out. Subsonic and
// supersonic (the Prandtl-Glauert equation); only the incompressible case
// is used here.
//
// THE WAKE (2026-12-11, after my_drone's fused airframe came out as C_L
// 423). MachLine's own wake rule sheds from every edge sharper than an
// angle with a panel facing downstream and runs every sheet straight along
// the stream; on a fused airframe that shed from a cowling's nose rim, ran
// a boom's sheet through the fuselage, and -- because MachLine names the
// "top" panel of a shedding edge by TRIANGLE FILE ORDER -- gave the wing
// no circulation where the boolean had emitted its trailing-edge pairs in
// alternating order. So, by default, the wake is the in-house solver's:
// tripanel::PlanWakes prepares the bodies and plans the strips (the tagged
// trailing edges, the rim/centreline/buried rules, the routing around
// bodies downstream) and the strips go to MachLine as a prescribed wake
// (our patch: wake_model.wake_edges_file, see ue/tools/machline/PATCHES.md),
// and the two triangles of every shedding edge are written lower side
// first. FOptions::bTaggedTrailingEdges off gives MachLine's own rule back.
//
// The result is poured into the in-house solver's Solution so that
// everything downstream -- Derive, the dialogs, the trims, the loads
// mapping, the commandlets -- reads it unchanged: per body the same
// triangles with centre, normal, area and Cp; the total force and moment
// coefficients over the setup's reference area; the doublet strength at
// each panel as the mean of its vertices' mu; the wake strips with the
// circulation MachLine found at each (so the pressure-vs-wake lift check
// runs as with the in-house solver).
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
		// The wake: the bodies' tagged trailing edges, routed as the in-house
		// solver routes them (default), or MachLine's own rule -- every edge
		// whose panel normals differ by more than WakeSheddingAngleDeg with a
		// panel facing downstream, sheets straight along the stream.
		bool bTaggedTrailingEdges = true;
		double WakeSheddingAngleDeg = 120.0;
		// A prescribed sheet has as many points as the longest routed path,
		// capped here (every strip gets the same count).
		int MaxWakeSegments = 24;
		double ControlPointOffset = 1.1e-5;
		FString MatrixSolver = TEXT("GMRES");
		// Keep the job directory (for a look at the files); default deleted.
		bool bKeepJob = false;
		FString JobDir;   // when set, used instead of a temp folder (kept)
	};

	// The session's options: what the Panel dialog edits and every solve
	// reads (the Load Cases trims and the commandlets included). Initial
	// values from the environment: AEROTELIC_MACHLINE_WAKES=sharp for
	// MachLine's own rule, AEROTELIC_MACHLINE_WAKE_ANGLE=<deg>.
	FOptions& SessionOptions();

	// Solves the bodies (as tripanel::Solve would: closed, outward, placed,
	// with their trailing edges) in a free stream of that direction with
	// the in-house Options' symmetry, reference area, moment reference and
	// wake length, through MachLine. Throws std::runtime_error with the
	// reason when the process or its files fail, std::invalid_argument on a
	// mesh the in-house preparation refuses.
	aerotelic::tripanel::Solution Solve(const std::vector<aerotelic::tripanel::Body>& Bodies, const aerotelic::Vec3& FreeStream,
		const aerotelic::tripanel::Options& Options, const FOptions& MachLineOptions = SessionOptions());
}
