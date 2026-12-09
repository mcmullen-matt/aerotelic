#pragma once

#include "CoreMinimal.h"
#include "Framework/Commands/Commands.h"

// Every menu, toolbar and keyboard action of the application, with the same
// labels and shortcuts as main_window.py's QActions. Items whose backend is
// not in the C++ port yet still appear (disabled) so the menus match the
// Qt version item for item; see SAerotelicMainShell::BindCommands.
class FAerotelicCommands : public TCommands<FAerotelicCommands>
{
public:
	FAerotelicCommands();
	virtual void RegisterCommands() override;

	// File
	TSharedPtr<FUICommandInfo> NewProject;
	TSharedPtr<FUICommandInfo> Save;
	TSharedPtr<FUICommandInfo> SaveAs;
	TSharedPtr<FUICommandInfo> OpenProject;
	TSharedPtr<FUICommandInfo> ExportStep;
	TSharedPtr<FUICommandInfo> ExportStl;
	TSharedPtr<FUICommandInfo> Export3DPdf;
	TSharedPtr<FUICommandInfo> Quit;

	// Edit
	TSharedPtr<FUICommandInfo> CopyEntity;
	TSharedPtr<FUICommandInfo> PasteEntity;
	// Edit -> Preferences
	TSharedPtr<FUICommandInfo> ColorTheme;

	// Model (was "Geometry" until 2026-11-07)
	TSharedPtr<FUICommandInfo> Airfoils;
	TSharedPtr<FUICommandInfo> BooleanOperation;
	TSharedPtr<FUICommandInfo> MaterialLibrary;
	// Model > Optimization (2026-12-03): which design variables the range
	// optimiser may change, and each one's min/max/baseline.
	TSharedPtr<FUICommandInfo> Optimization;
	// Model > Agent (2026-12-08): the language-model agents in a chat window.
	TSharedPtr<FUICommandInfo> Agent;

	// Analysis
	TSharedPtr<FUICommandInfo> MassProperties;
	TSharedPtr<FUICommandInfo> LoadCases;
	TSharedPtr<FUICommandInfo> StructuralFea;
	// Analysis > TACS (FEA) (2026-11-17): the same structural analysis on
	// TACS, and the check that TACS is installed.
	TSharedPtr<FUICommandInfo> StructuralTacs;
	TSharedPtr<FUICommandInfo> TacsCheck;
	TSharedPtr<FUICommandInfo> PotentialFlow;
	TSharedPtr<FUICommandInfo> HighOrderPanel;
	TSharedPtr<FUICommandInfo> DustVpm;
	TSharedPtr<FUICommandInfo> SectionAero;

	// View
	TSharedPtr<FUICommandInfo> ViewIsometric;
	TSharedPtr<FUICommandInfo> ViewTop;
	TSharedPtr<FUICommandInfo> ViewFront;
	TSharedPtr<FUICommandInfo> ViewSide;
	TSharedPtr<FUICommandInfo> GroundGrid;
	TSharedPtr<FUICommandInfo> NavigationCube;
	TSharedPtr<FUICommandInfo> ShowIntermediateFeatures;
	TSharedPtr<FUICommandInfo> SurfaceStyle;
	TSharedPtr<FUICommandInfo> ShadowStyle;
	TSharedPtr<FUICommandInfo> Rebuild;

	// Left toolbar dropdowns
	TSharedPtr<FUICommandInfo> StyleShaded;
	TSharedPtr<FUICommandInfo> StyleShadedEdges;
	TSharedPtr<FUICommandInfo> StyleWireframe;
	TSharedPtr<FUICommandInfo> SectionNone;
	TSharedPtr<FUICommandInfo> SectionX;
	TSharedPtr<FUICommandInfo> SectionY;
	TSharedPtr<FUICommandInfo> SectionZ;
	TSharedPtr<FUICommandInfo> SectionFlip;

	// Help
	TSharedPtr<FUICommandInfo> WelcomeScreen;
	TSharedPtr<FUICommandInfo> TutorialProjects;
	TSharedPtr<FUICommandInfo> About;

	// Top toolbar: add entity
	TSharedPtr<FUICommandInfo> AddWingTrapezoid;
	TSharedPtr<FUICommandInfo> AddWingCranked;
	TSharedPtr<FUICommandInfo> AddWingNurbs;
	TSharedPtr<FUICommandInfo> AddFuselage;
	TSharedPtr<FUICommandInfo> AddNacelleRevolved;
	TSharedPtr<FUICommandInfo> AddNacelleLofted;
	TSharedPtr<FUICommandInfo> AddPropeller;
	TSharedPtr<FUICommandInfo> AddSphere;
	TSharedPtr<FUICommandInfo> AddBox;
	TSharedPtr<FUICommandInfo> AddCylinder;
	TSharedPtr<FUICommandInfo> AddRevolution;
};
