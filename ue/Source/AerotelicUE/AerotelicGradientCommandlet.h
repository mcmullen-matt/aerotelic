#pragma once

#include "CoreMinimal.h"
#include "Commandlets/Commandlet.h"
#include "AerotelicGradientCommandlet.generated.h"

// THE AERO GRADIENT, headless (2026-12-23): the aerodynamic functionals of
// the whole configuration and their derivatives with respect to the
// optimisation file's WING PLANFORM variables, with no finite difference
// anywhere -- the chain of core/docs/geometry_ad_survey.md as the
// application assembles it:
//
//   planform parameter --(WingAeroMeshSensitivity: forward-mode AD of the
//   wing's aero copy on its frozen loft grid)--> d(model vertices)/dp
//   --(the entity's placement and mirror, affine)--> d(placed vertices)/dp
//   --(the fuse with the other bodies: MeshBooleanDerivative over the
//   boolean's provenance records)--> d(solved body's vertices)/dp
//   --(galerkin::Adjoint, through the symmetry-plane cut)--> dJ/dp
//
// for J in CFx, CFy, CFz, CMx, CMy, CMz (body axes, the solve's reference
// area and moment reference held fixed), the lift from the wake, the
// Trefftz-plane induced drag, and the wind-axis CL, CD (pressure), CY, Cl,
// Cm, Cn derived from them. One angle of attack, no trim, the Galerkin
// backend (the only one with the adjoint).
//
//   -run=AerotelicGradient -Optimization=<optimization .yaml> -Out=<directory>
//        [-GradientProject=<project .yaml>] [-Alpha=4] [-Beta=0] [-WakeChords=20]
//        [-Entities=Wing,Fuselage] [-MomentReference=x,y,z] [-NoFuse]
//        [-ReferenceArea=S] [-ReferenceLength=L] [-Speed=V_eas] [-Density=1.225]
//
// -MomentReference=cg takes the moment about the chosen entities' centre of
// gravity (the mass report); mass_kg, weight_n and the centre are reported
// every time. With -Speed= the DIMENSIONAL functionals are added (Matt's
// formulation, 2026-12-23: a lift constraint in newtons, a pitching-moment
// band about the centre of gravity, no trim): Lift_N, Lift_wake_N,
// Drag_pressure_N, Drag_induced_N, My_Nm at q = rho V^2 / 2 over the run's
// fixed reference area and length, each with its gradient row.
//
// The references: by default the project's own (the wings' planform area,
// the largest wing's root chord), which a planform variable CHANGES, so
// across an optimisation the driver passes the baseline's values with
// -ReferenceArea= / -ReferenceLength= (the wake length is WakeChords times
// the latter) and every evaluation reports the force per dynamic pressure
// over one constant area -- the quantity the gradient rows differentiate.
//
// The project defaults to the one the optimisation file names
// (-Project= is Unreal's own switch). The entities default to every
// panelable entity of the scene (a boolean's operands through it). Every
// variable of the file is reported; the ones of the form
// entities[name=<wing>].model.planform.<parameter> get a gradient column,
// the others (thicknesses: the inner sizing's; placements, fuselage
// lengths: not differentiated yet) are listed as unsupported. result.json
// holds the functionals' values and gradient rows, the variables with
// their current values, and the notes (mesh match, frozen pieces,
// timings). Exit 0 when result.json was written with ok = true.
UCLASS()
class UAerotelicGradientCommandlet : public UCommandlet
{
	GENERATED_BODY()

public:
	virtual int32 Main(const FString& Params) override;
};
