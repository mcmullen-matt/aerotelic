#include "AerotelicCommands.h"

#include "Styling/CoreStyle.h"

#define LOCTEXT_NAMESPACE "AerotelicCommands"

FAerotelicCommands::FAerotelicCommands()
	: TCommands<FAerotelicCommands>(TEXT("Aerotelic"), LOCTEXT("Context", "Aerotelic"), NAME_None, FCoreStyle::Get().GetStyleSetName())
{
}

void FAerotelicCommands::RegisterCommands()
{
	// File (main_window.py _setup_menu)
	UI_COMMAND(NewProject, "New Project", "Clear the scene and start a new, empty project", EUserInterfaceActionType::Button, FInputChord(EModifierKey::Control, EKeys::N));
	UI_COMMAND(Save, "Save", "Save to the file this project was opened from or last saved as; asks for a file only if there is none yet.", EUserInterfaceActionType::Button, FInputChord(EModifierKey::Control, EKeys::S));
	UI_COMMAND(SaveAs, "Save As", "Save the project to a new file", EUserInterfaceActionType::Button, FInputChord(EModifierKey::Control | EModifierKey::Shift, EKeys::S));
	UI_COMMAND(OpenProject, "Open Project", "Open a project file", EUserInterfaceActionType::Button, FInputChord(EModifierKey::Control, EKeys::O));
	UI_COMMAND(ExportStep, "Export STEP", "Write chosen bodies to one STEP file as named parts, rebuilt at the export tolerance", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(ExportStl, "Export STL", "Mesh chosen bodies at one density and write them to one STL file", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(Export3DPdf, "Export 3D PDF", "Write chosen bodies to a PDF page as one interactive 3D model, each body a named part in its scene colour", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(Quit, "Quit", "Close the application", EUserInterfaceActionType::Button, FInputChord());

	// Edit
	UI_COMMAND(CopyEntity, "Copy", "Copy the selected parameterisation. Paste makes a second, independent entity from it -- edits to one never reach the other. Boolean results cannot be copied: they are solids built from other entities, not parameterisations of their own.", EUserInterfaceActionType::Button, FInputChord(EModifierKey::Control, EKeys::C));
	UI_COMMAND(PasteEntity, "Paste", "Add a copy of the parameterisation on the clipboard, placed where the original sits and ready to be transformed or edited on its own", EUserInterfaceActionType::Button, FInputChord(EModifierKey::Control, EKeys::V));
	// Edit -> Preferences
	UI_COMMAND(ColorTheme, "Color Theme", "Pick the application's colour theme (dark, light and operational palettes)", EUserInterfaceActionType::Button, FInputChord());

	// Model
	UI_COMMAND(Airfoils, "Airfoils", "The airfoil library: the Selig database, NACA codes and .dat files, with a preview (assign one from a wing's Sections tab)", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(BooleanOperation, "Boolean Operation", "Fuse/Cut/Common two entities (or previously-created boolean results)", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(MaterialLibrary, "Material Properties", "The materials a body can be made of: a table of every preset (metals, composites, wood, foam, SLA resins, FDM thermoplastics) and of your own, with density, Young's modulus, Poisson's ratio, allowable stress and the source of the figures, sortable by any column; a tab to define your own materials, kept per user for every project; and a Help tab with the conventions and citations. Assign one to an entity with Material Properties on its row in the Scene tree", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(Agent, "Agent...", "A chat window over the language-model agents: author a wing from an English description (built, measured, and added to the scene), or diagnose an optimisation run. Runs tools/agent_server.py in the diagnostic python environment; needs an Anthropic API key.", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(Optimization, "Optimization...", "Choose which design variables the range optimiser (range_opt.py) may change over a single run, and set each one's minimum, maximum and baseline. Unticking a variable holds it frozen at its baseline and drops it from the search. The choices are written to a sidecar JSON beside the project that the driver reads with --config.", EUserInterfaceActionType::Button, FInputChord());

	// Analysis
	UI_COMMAND(LoadCases, "Load Cases...", "Define the load cases the structural analysis is run for: aero cases picked on the V-n diagram (a speed and a load factor, trimmed by the panel method and flown free) and structural cases (bodies, constraints, inertial load, pressure, point forces). Saved with the project.", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(MassProperties, "Mass Properties", "Weigh selected bodies: the mass, centre of mass and inertia of each, by the density or asserted mass set on its entity in the Scene tree, and of all of them as one assembly about its own centre (parallel-axis theorem)", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(StructuralFea, "Structural (Kratos FEA)", "A linear static finite-element analysis of bodies as shells on KratosMultiphysics: each body's skin as shells of its skin thickness and material on its own grid, and its generated structure -- a wing's ribs, spars and stringers -- as shells inside it sharing the skin's nodes, clamped on coordinate planes or patches of them, under an inertial load factor, a uniform pressure on its surface and point forces. Displacement and von Mises stress to a VTK file; the peaks, margins, force balance and natural frequencies in the dialog", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(StructuralTacs, "Structural Analysis...", "The same linear static shell analysis of a load case -- the bodies' skins and generated structure as shells, the mass items, hinges and pushrods, clamped or in free flight -- solved on TACS, the Toolkit for the Analysis of Composite Structures (pyTACS, inside the Windows Subsystem for Linux: TACS has no Windows build). Its shell is a first-order shear deformation triangle; the job is identical to the Kratos solver's, so a case can be run on both and compared. TACS also runs the adjoint: the gradients of the mass and of each region's failure index with respect to its thickness come back with the result", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(TacsCheck, "Check Installation...", "Look for the TACS environment (AEROTELIC_TACS_PYTHON, else the default WSL distribution's ~/micromamba/envs/tacs), report the versions of tacs, mpi4py, pyNastran and numpy, and solve a small plate in it", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(DustVpm, "DUST (Vortex Particle Method)", "Write a DUST case for selected geometry: surface panels shedding a free vortex-particle wake, which -- unlike the potential flow above -- lifts. The dialog writes the input files and its Help tab gives the commands that run them", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(HighOrderPanel, "Panel Method", "Solve the incompressible flow about the chosen bodies with the panel method on their own triangles -- the mesh the viewport draws and the structure is built on -- constant sources and doublets per triangle, a wake shed from every tagged trailing edge, bodies that overlap fused into one surface first. Shows the mesh and its statistics, the pressures on the triangles, the span loading and the lift, drag and moment coefficients", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(SectionAero, "Section Aerodynamics", "Two-dimensional aerodynamics of one airfoil from the library, per unit span: re-represent it with fewer control points (least squares, the error reported), drag its poles with the sensitivity of the lift, moment or pressure to each pole shown, and see the pressure distribution, the force and moment coefficients, a transition cue and Stratford's turbulent separation cue -- by Theodorsen's conformal map computed as Ives (1976) does, with more methods to come side by side. Mach 0, your Reynolds number", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(PotentialFlow, "Potential Flow (Kratos)", "Compute the potential flow around selected geometry on KratosMultiphysics: the air around it is meshed with tetrahedra bounded by the bodies' own triangulation, and the velocity potential, the velocity and the pressure coefficient are written to a VTK file. No wake, so no lift: the pressure distribution is real, the lift is zero by construction", EUserInterfaceActionType::Button, FInputChord());

	// View
	UI_COMMAND(ViewIsometric, "Isometric", "Look at the scene from the isometric direction", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(ViewTop, "Top", "Look straight down on the scene", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(ViewFront, "Front", "Look at the scene from the front", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(ViewSide, "Side", "Look at the scene from the side", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(GroundGrid, "Ground Grid", "Show or hide the ground lattice, sized to the model", EUserInterfaceActionType::ToggleButton, FInputChord(EModifierKey::Control, EKeys::G));
	UI_COMMAND(NavigationCube, "Navigation Cube", "Orientation widget in the top-right corner of the view: click a face, edge or corner to look from there", EUserInterfaceActionType::ToggleButton, FInputChord());
	UI_COMMAND(ShowIntermediateFeatures, "Show Intermediate Features", "List the individual steps that make up each authored operation. Not available yet in this version.", EUserInterfaceActionType::ToggleButton, FInputChord());
	UI_COMMAND(SurfaceStyle, "Surface", "Metallic, glossiness, blur and Fresnel edge sheen of every rendered surface", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(ShadowStyle, "Shadows", "Whether the key light casts shadows, and the depth and slope (normal) bias its shadow map is read with", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(Rebuild, "Rebuild Wing", "Rebuild the selected entity's geometry", EUserInterfaceActionType::Button, FInputChord(EKeys::F5));

	// Left toolbar dropdowns (_setup_panel_toolbar)
	UI_COMMAND(StyleShaded, "Shaded", "Draw the bodies shaded", EUserInterfaceActionType::RadioButton, FInputChord());
	UI_COMMAND(StyleShadedEdges, "Shaded with Edges", "Draw the bodies shaded, with the triangulation's edges", EUserInterfaceActionType::RadioButton, FInputChord());
	UI_COMMAND(StyleWireframe, "Wireframe", "Draw the triangulation's edges alone", EUserInterfaceActionType::RadioButton, FInputChord());
	UI_COMMAND(SectionNone, "None", "No section cut", EUserInterfaceActionType::RadioButton, FInputChord());
	UI_COMMAND(SectionX, "X Plane", "Cut the bodies with a plane normal to X; drag the arrow in the view to move it", EUserInterfaceActionType::RadioButton, FInputChord());
	UI_COMMAND(SectionY, "Y Plane", "Cut the bodies with a plane normal to Y; drag the arrow in the view to move it", EUserInterfaceActionType::RadioButton, FInputChord());
	UI_COMMAND(SectionZ, "Z Plane", "Cut the bodies with a plane normal to Z; drag the arrow in the view to move it", EUserInterfaceActionType::RadioButton, FInputChord());
	UI_COMMAND(SectionFlip, "Flip Side", "Hide the other side of the section plane", EUserInterfaceActionType::ToggleButton, FInputChord());

	// Help
	UI_COMMAND(WelcomeScreen, "Welcome Screen", "The welcome screen: licence state, the legal text, the tutorial projects", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(TutorialProjects, "Tutorial Projects", "The example projects delivered with the application", EUserInterfaceActionType::Button, FInputChord(EKeys::F1));
	UI_COMMAND(About, "About", "About Aerotelic", EUserInterfaceActionType::Button, FInputChord());

	// Top toolbar (_setup_horizontal_toolbar)
	UI_COMMAND(AddWingTrapezoid, "Trapezoid", "Add wing -- trapezoidal planform (Ct/Cr or taper ratio)", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(AddWingCranked, "Cranked", "Add wing -- cranked (double-trapezoid) planform", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(AddWingNurbs, "NURBS", "Add wing -- NURBS LE/TE planform", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(AddFuselage, "Conic", "Add new Fuselage entity", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(AddNacelleRevolved, "Revolved", "Add new Nacelle entity -- a cowl swept around its axis, with optional trailing-edge chevrons", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(AddNacelleLofted, "Lofted", "Add new Nacelle entity -- the second parameterisation: a cowl whose wall is carried on a mean line, drawn as a NURBS centreline and closed guide curves, with outer and inner skins offset from it and optional trailing-edge chevrons", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(AddPropeller, "Propeller", "Add new Propeller entity -- blades defined like a NURBS wing (planform, sections, rake, blade angle) in units of the tip radius, and a spinner revolved from one curve", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(AddSphere, "Sphere", "Add new Primitive entity -- a sphere, sized by its radius and stretched along any axis into an ellipsoid, centred on the origin until moved with Transform", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(AddBox, "Box", "Add new Primitive entity -- a box, sized along X, Y and Z (a cube by default), centred on the origin until moved with Transform", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(AddCylinder, "Cylinder", "Add new Primitive entity -- a cylinder, sized by its radius and length, with its axis along X and centred on the origin until moved with Transform", EUserInterfaceActionType::Button, FInputChord());
	UI_COMMAND(AddRevolution, "Body of Revolution", "Add new Primitive entity -- a body of revolution: a profile of radius against length (the propeller spinner's editor) revolved about X, sized by its length along the axis, centred on the origin until moved with Transform", EUserInterfaceActionType::Button, FInputChord());
}

#undef LOCTEXT_NAMESPACE
