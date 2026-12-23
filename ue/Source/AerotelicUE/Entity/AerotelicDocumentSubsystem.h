#pragma once

#include "CoreMinimal.h"
#include "Subsystems/EngineSubsystem.h"
#include "Containers/Ticker.h"
#include "HAL/PlatformProcess.h"
#include <memory>

#include "aerotelic/project_yaml.hpp"
#include "AerotelicEntityActor.h"

#include "AerotelicDocumentSubsystem.generated.h"

class AAerotelicEntityActor;
class UWorld;
struct FAerotelicAeroLoadCase;
namespace AerotelicAeroTrim { enum class EAeroBackend : uint8; }
namespace aerotelic { class Airfoil; struct BodyStructurePlan; }

// Owns the current project: the entity list, the file path and the current
// selection, with New/Save/SaveAs/Open mirroring aerotelic/ui/main_window.py's
// _new_project/_save_project/_save_project_as/_load_project_path --
// including the "scene non-empty, replace it?" confirmation on New/Open,
// and no dirty-flag (neither does the Python app).
//
// An *engine* subsystem (not an editor one) so the very same object serves
// the standalone application (GEngine is a UGameEngine, entities live in the
// game world) and the Editor/commandlet hosts (GEngine is the editor engine,
// entities live in the editor world). GetTargetWorld() picks the right one.
//
// Deliberately does NOT own a FeatureTree in this phase: with no
// boolean-creation UI, nothing yet needs EntityShapeFeature's placed-shape
// computation -- an entity actor's own Unreal transform *is* its placement
// (see AerotelicEntityActor::GetEntityTransform/ApplyPlacement). Wire a
// FeatureTree in when boolean operations get a UI.
UCLASS()
class UAerotelicDocumentSubsystem : public UEngineSubsystem
{
	GENERATED_BODY()

public:
	// The one document, wherever this module is hosted. Null only before
	// the engine has initialised its subsystems.
	static UAerotelicDocumentSubsystem* Get();

	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;

	// Returns false (and leaves the scene alone) if the user cancels the
	// "replace the scene?" confirmation.
	bool NewProject();
	bool OpenProjectWithDialog();
	// bAdopt = false (a tutorial project): the scene is loaded but the file
	// is not adopted as the current one, so the first Save asks for a
	// location rather than overwriting the shipped file.
	bool OpenProjectPath(const FString& Path, bool bAdopt = true);
	bool SaveProject();
	bool SaveProjectAsWithDialog();
	// Saves without a file dialog -- what SaveProject()/SaveProjectAsWithDialog()
	// both call once they have a path; also lets headless tests exercise
	// Save/Open without a native file picker in the loop.
	bool SaveProjectToPath(const FString& Path);
	// The open document as the project file it would be saved as (2026-12-09,
	// the Agent window's live-scene tools): entities, booleans, mass items,
	// load cases, units and scale, nothing written. `ForPath` is where it
	// would be saved (reference-image paths are made relative to it; empty
	// leaves them as they are).
	aerotelic::project_yaml::ProjectFile BuildProjectFile(const FString& ForPath) const;

	// ---- surface anchors (Transform dialog, 2026-12-03) ----
	// A placement anchored to a point on another entity's surface. (u, v) are
	// the source loft's own coordinates (a wing's span fraction and chord-curve
	// parameter), picked on the 3D view or typed; the driven entity's
	// translation is set to the full-scale point they name. Wing sources only
	// for now (they carry the per-vertex (u, v) these need); false otherwise.

	// The full-scale world-over-scale point at (U, V) on Source's body Body
	// (empty = the first body). The point an anchor resolves to.
	bool SurfaceAnchorPoint(const AAerotelicEntityActor* Source, const FString& Body, double U, double V, FVector& OutPoint) const;
	// Invert a world-space view ray to the (Body, U, V) of the nearest surface
	// hit on Source (for the dialog's mouse pick). False if the ray misses.
	bool PickSurfaceUV(const AAerotelicEntityActor* Source, const FVector& RayOrigin, const FVector& RayDir, FString& OutBody, double& OutU, double& OutV) const;
	// Resolve Driven's PlacementAnchor to a translation and apply it. False (with
	// OutError) if the source is missing or the (u, v) cannot be resolved.
	bool ResolveSurfaceAnchor(AAerotelicEntityActor* Driven, FString& OutError);
	// Whether an entity can be an anchor SOURCE (a built wing with surface params).
	static bool CanAnchorToSource(const AAerotelicEntityActor* Source);

	bool HasCurrentPath() const { return !CurrentPath.IsEmpty(); }
	FString GetCurrentPath() const { return CurrentPath; }

	// ---- the range optimisation run (Model > Optimization, 2026-12-04) ----
	// The driver (ue/tools/range_opt.py) runs for hours as a detached child; the
	// handle lives here, not on the dialog, so the run survives the dialog being
	// closed and a re-opened dialog reconnects to it. Launch builds the command;
	// IsOptimizationRunning polls (and tidies the handle when the run ends).
	bool StartOptimization(const FString& Exe, const FString& Params, const FString& WorkingDir, const FString& OutDir, FString& OutError);
	bool IsOptimizationRunning();
	void StopOptimization();
	const FString& OptimizationOutDir() const { return OptOutDir; }

	// ---- the panel-flow solver for the session (2026-12-11) ----
	// Chosen on the Panel Method dialog's set-up tab; the Load Cases trims
	// and the commandlets (AEROTELIC_AERO_BACKEND=machline) follow it. Not
	// saved with the project.
	AerotelicAeroTrim::EAeroBackend GetAeroBackend() const;
	void SetAeroBackend(AerotelicAeroTrim::EAeroBackend B);

	// The project's units (Geometry -> Units; aerotelic/units.hpp): what
	// every typed length and mass means. Changing them converts nothing --
	// the numbers keep their values and mean the new unit from then on --
	// and everything handed to an analysis code is converted to SI from
	// these. Saved with the project; New resets them to metres and
	// kilograms, Open takes the file's (absent means the same).
	const aerotelic::UnitSystem& GetUnits() const { return Units; }
	void SetUnits(const aerotelic::UnitSystem& InUnits) { Units = InUnits; }

	// The model scale (Geometry -> Scale; project_yaml.hpp
	// ProjectFile::scale): the size the vehicle is BUILT at as a fraction
	// of the size it is DRAWN at. Every parameterisation stays the
	// full-scale aircraft, as typed into its panel and as saved; the
	// entity actors are placed at the scaled translation with a uniform
	// scale (AAerotelicEntityActor::ApplyPlacement), so the viewport, the
	// placed meshes and solids, the booleans, the generated structures and
	// every analysis see the replica -- a 1:4 model at 0.25. The structures'
	// build figures (skin, rib thickness) are not scaled: they are what the
	// replica is to be built from. Saved with the project
	// (written when it is not 1); New resets it to 1, Open takes the file's.
	// SetModelScale re-places every entity, which rebuilds the booleans and
	// regenerates the structures over them; false, and nothing changed, for
	// anything but a positive number.
	double GetModelScale() const { return ModelScale; }
	bool SetModelScale(double InScale);

	const TArray<TWeakObjectPtr<AAerotelicEntityActor>>& GetEntities() const { return Entities; }

	// The MASS ITEMS (2026-11-13; mass_properties.hpp MassItem): the
	// concentrated masses -- a battery, a motor, the payload -- that are
	// not part of any body's shells, each hung on a body of a scene item by
	// name. Saved with the project under `masses:`; New clears them, Open
	// takes the file's. An item whose entity has left the scene is kept
	// (it still weighs) and saved hanging on nothing. Edited in Analysis >
	// Structural's Masses tab.
	const TArray<aerotelic::MassItem>& GetMassItems() const { return MassItems; }
	void SetMassItems(const TArray<aerotelic::MassItem>& Items) { MassItems = Items; }

	// The AERODYNAMIC LOAD CASES (2026-11-14, stage 4; AerotelicAeroLoads.h):
	// panel-method pressure fields the Load Cases trim stores for
	// the Structural dialog to apply. Session data: New and Open clear
	// them, nothing saves them. Set replaces a case of the same name.
	const TArray<TSharedPtr<FAerotelicAeroLoadCase>>& GetAeroLoadCases() const { return AeroLoadCases; }
	void SetAeroLoadCase(TSharedPtr<FAerotelicAeroLoadCase> Case);
	void RemoveAeroLoadCase(const FString& Name);
	TSharedPtr<FAerotelicAeroLoadCase> FindAeroLoadCase(const FString& Name) const;
	// Fired after the list changes (a case stored or removed), so an open
	// Structural dialog can refresh its choice.
	DECLARE_MULTICAST_DELEGATE(FOnAeroLoadCasesChanged);
	FOnAeroLoadCasesChanged OnAeroLoadCasesChanged;

	// The LOAD CASE DEFINITIONS (Model > Load Cases, 2026-11-15;
	// load_cases.hpp): the V-n envelope, the aero cases and the structural
	// cases. Saved with the project under `load_cases:`; New clears them,
	// Open takes the file's. The solved pressure field of an aero case is
	// the session's (GetAeroLoadCases above, keyed by the case's name).
	const aerotelic::LoadCasesSpec& GetLoadCases() const { return LoadCases; }
	void SetLoadCases(const aerotelic::LoadCasesSpec& Spec);
	DECLARE_MULTICAST_DELEGATE(FOnLoadCasesChanged);
	FOnLoadCasesChanged OnLoadCasesChanged;

	// Every section airfoil on any Wing or Propeller blade in the scene --
	// the Sections tab's airfoil picker offers these first, matching
	// section_panel.py's project_airfoils()/_project_airfoil_source.
	TArray<std::shared_ptr<aerotelic::Airfoil>> GatherProjectAirfoils() const;

	AAerotelicEntityActor* AddWing(const FString& PlanformMode);
	// An entity from a project-file spec (2026-12-08, the Agent window's
	// accepted wing): built, placed, its bodies' structure applied and the
	// skins' layers generated, selected -- the OpenProjectPath per-entity
	// path for one entity into the open document. The name is made unique.
	// Null with OutError when the model cannot be built; a build or
	// generation problem of a spawned entity is reported in OutError too.
	AAerotelicEntityActor* AddEntityFromSpec(const aerotelic::project_yaml::ProjectEntity& Entity, FString& OutError);
	AAerotelicEntityActor* AddFuselage();
	AAerotelicEntityActor* AddNacelle();
	AAerotelicEntityActor* AddLoftedNacelle();
	AAerotelicEntityActor* AddPropeller();
	AAerotelicEntityActor* AddPrimitive(const FString& Shape);

	// Geometry -> Boolean Operation: a new scene item, the operands'
	// placed shapes folded left to right with Operation ("fuse" | "cut" |
	// "common"). The operands stay in the scene (main_window.py
	// _create_boolean_operation). Null with OutError on failure, in which
	// case nothing was added.
	AAerotelicEntityActor* AddBoolean(const FString& Name, const TArray<struct FAerotelicBooleanOperand>& Operands,
		const FString& Operation, FString& OutError);
	// Every scene name (entities and boolean results); the project file
	// refers to things by name, so they are one namespace.
	bool IsNameTaken(const FString& Name, const AAerotelicEntityActor* Except = nullptr) const;
	// A default "BoolOp n" (_unique_label).
	FString NextBooleanName() const;

	// ---- Generated structure (per body, 2026-11-08) ----
	// Generates the structure of one body -- its skin and its ribs as
	// shells, as its BodyStructure describes them (FAerotelicBodyStructure)
	// -- over the body's own grid as it now stands, with the reserved
	// volumes its exclusions name as holes in the ribs, and hands the
	// layers to the entity (shown under the body in the Scene tree, weighed
	// by the mass report, the ribs exported as STL). Synchronous (under a
	// second). False with OutError when the body has no skin (a solid has
	// nothing to generate; what was generated is dropped), is not closed,
	// or the rib mesher refuses; the layers it had are kept then. An
	// exclusion that names nothing in the scene is skipped with a log line,
	// as any dependency that cannot be satisfied.
	bool GenerateBodyStructure(AAerotelicEntityActor* Entity, const FString& BodyRole, FString& OutError);
	// The structure plan the entity's last build made for one of its bodies
	// (structure_plan.hpp BodyStructurePlan: a wing's ribs and spars, a
	// fuselage's or a nacelle's frames and stringers), or null: a boolean
	// result, or nothing planned for that body.
	static const aerotelic::BodyStructurePlan* PlanFor(const AAerotelicEntityActor* Entity, const FString& Role);
	// Whether the body has an interior structure to generate: a skin on a
	// body with a plan, or on a boolean result whose operands have
	// generated layers to take over.
	static bool WantsStructure(const AAerotelicEntityActor* Entity, const FAerotelicBody& Body);
	// Whether any operand body of the boolean result carries generated
	// layers with meshes (false for anything but a boolean).
	static bool OperandsHaveLayers(const AAerotelicEntityActor* Boolean);
	// The Structure dialog's Apply (2026-11-08 night, replacing its Generate
	// button): gives the body the structure AND, when it is a skin, builds
	// its layers at once -- generation is under a second, so there is no
	// reason to make the user ask twice. The regeneration the change would
	// have queued is taken out of the queue, since it is done here. False
	// with OutError when the structure could not be set, or was set but
	// could not be generated (the body keeps the structure then).
	bool ApplyBodyStructure(AAerotelicEntityActor* Entity, const FString& BodyRole, const aerotelic::BodyStructure& Structure, FString& OutError);
	// Regenerates every body whose structure has been generated, over the
	// bodies as they now stand. Returns how many; OutErrors lists failures.
	int32 RegenerateStructures(TArray<FString>& OutErrors);

	// ---- What follows an Apply ----
	// Every boolean result over an entity that changed (a design panel's
	// Apply, the Transform dialog's Apply) and every GENERATED body
	// structure downstream of it -- the entity's own bodies', those of the
	// booleans over it, and any body whose exclusions name it -- is queued
	// here, in build order, and rebuilt one per tick: a boolean as soon as
	// its turn comes, a structure (seconds of work) once the scene has
	// settled for kStructureSettleSeconds, so one Apply that changes an
	// entity and then the booleans over it regenerates each structure once.
	// One per tick so the window repaints between them, which is what the
	// status bar's progress shows: GetRebuildProgress() is the share of the
	// items queued by the last Apply (the entity itself included) that have
	// been rebuilt -- 1 when nothing is waiting. A rough measure on purpose:
	// every item counts one whatever it costs, and nothing is timed.
	//
	// A changed body STRUCTURE whose geometry differs (a skin thickness, a
	// network's planes; AAerotelicEntityActor::OnBodyStructureChanged
	// with bGeometry) queues that body's regeneration the same way when it
	// has been generated; a body never generated waits for the dialog's
	// Generate. A boolean result reads no material and stands.
	//
	// FlushPendingRebuilds() drains the queue at once (a commandlet has no
	// tick), reporting failures as the tick would.
	bool HasPendingRebuilds() const;
	float GetRebuildProgress() const;
	void FlushPendingRebuilds();

	// ---- The design panels' and the Transform dialog's Apply ----
	// A design panel edits a DRAFT of the entity's parameterisation, not
	// the entity: nothing in the scene changes until Apply. The draft is an
	// independent copy made the way a copy/paste is (the model's spec
	// handed to a fresh model's constructor), so the panel's curve editors
	// can hold pointers into it for as long as the panel lives.
	//
	// Null for a boolean result, which has no spec of its own (its operands
	// have).
	std::unique_ptr<aerotelic::ISolidModel> CloneEntityModel(const AAerotelicEntityActor* Entity) const;
	// Apply: a fresh model built from Draft's spec replaces Entity's and the
	// entity rebuilds; boolean results over it rebuild at once and the
	// generated structures over it regenerate on the next tick. Draft
	// itself is left alone (the panel keeps editing it). False with
	// OutError, and the entity as it was, if the draft cannot be built.
	bool ApplyEntityModel(AAerotelicEntityActor* Entity, const aerotelic::ISolidModel& Draft, FString& OutError);
	// True if Entity is built on Other: a boolean result over it (directly or
	// through another result), or an entity whose surface anchor is on it
	// (directly or up a chain of anchors/booleans). Not static any more: the
	// anchor walk needs the scene list to look the source up by name.
	bool DependsOn(const AAerotelicEntityActor* Entity, const AAerotelicEntityActor* Other) const;

	// Removes Entity and every boolean result that depends on it (the
	// feature tree's cascading remove).
	void RemoveEntity(AAerotelicEntityActor* Entity);

	// THE SCENE ORDER (2026-11-20). GetEntities() is the order the Scene
	// tree shows, the file keeps and the rebuilds follow (a boolean after
	// its operands). Move Up / Move Down swap an entity with its neighbour
	// (Delta -1 towards the top, +1 towards the bottom) when the
	// dependencies allow: an entity never passes a boolean built on it, a
	// boolean never passes an operand, and a boolean never rises above a
	// parameterised entity -- the file keeps `booleans:` after `entities:`,
	// so that order would not survive a reopen. CanMoveEntity says why not;
	// MoveEntity does it and fires OnEntityListChanged. The order is
	// otherwise cosmetic: the panel method's references no longer depend
	// on it (AerotelicAeroTrim::DefaultReferences takes the largest wing).
	bool CanMoveEntity(const AAerotelicEntityActor* Entity, int32 Delta, FString* OutReason = nullptr) const;
	bool MoveEntity(AAerotelicEntityActor* Entity, int32 Delta);

	// ---- Edit -> Copy / Paste (Ctrl+C / Ctrl+V) ----
	// Copying a parameterisation gives two INDEPENDENT entities: the copy
	// is built by handing the source's own spec to a fresh model's
	// constructor, which is the same path a save and a reload take, so it
	// shares no state with its source and neither one's edits reach the
	// other.
	//
	// Only the authored types can be copied. A boolean result is a solid
	// built *from* other entities rather than a parameterisation of its
	// own, so there is nothing to feed a constructor: a "copy" could only
	// point at the same operands, which is the link this is meant not to
	// be.
	static bool CanCopyEntity(const AAerotelicEntityActor* Entity);
	// Takes a snapshot of Entity's parameterisation, placement and display
	// state. A snapshot by value, so editing or deleting the source
	// afterwards leaves what was copied alone -- and so the clipboard
	// outlives New/Open and can carry an entity between projects.
	bool CopyEntityToClipboard(const AAerotelicEntityActor* Entity);
	bool HasClipboardEntity() const { return Clipboard.IsSet(); }
	// The name the clipboard is holding (for the Paste menu item's label).
	FString GetClipboardEntityName() const;
	// Builds a new entity from the clipboard, named uniquely and placed
	// where the source was, and selects it. Null with OutError if there is
	// nothing to paste or the model refuses to build.
	AAerotelicEntityActor* PasteEntity(FString& OutError);

	// The application's own selection (the standalone app has no World
	// Outliner): at most one entity, highlighted in the 3D view, and the
	// target of Edit Selected / Delete Selected / the Placement fields /
	// Frame Selected. Null clears the selection.
	void SetSelectedEntity(AAerotelicEntityActor* Entity);
	AAerotelicEntityActor* GetSelectedEntity() const;

	// The scene-wide surface finish (View -> Surface). Not saved with the
	// project: it is how the scene is viewed, not what it is.
	const FAerotelicSurfaceStyle& GetSurfaceStyle() const { return SurfaceStyle; }
	void SetSurfaceStyle(const FAerotelicSurfaceStyle& Style);

	// The key light's shadow settings (View -> Shadows), applied to the
	// studio rig's shadow-casting directional light. Not saved either.
	// ApplyShadowStyle() re-applies the current settings to the lights of
	// the world as it now stands; the game mode calls it once the rig is
	// spawned, since the settings outlive any one world.
	const FAerotelicShadowStyle& GetShadowStyle() const { return ShadowStyle; }
	void SetShadowStyle(const FAerotelicShadowStyle& Style);
	void ApplyShadowStyle();

	// The Style dropdown (occ_viewer.py set_render_style). Not saved either;
	// every launch starts Shaded, as the Qt app does.
	EAerotelicRenderStyle GetRenderStyle() const { return RenderStyle; }
	void SetRenderStyle(EAerotelicRenderStyle Style);

	// The Section dropdown (view_gizmo.py SectionPlane). Choosing an axis
	// starts the plane at the middle of the scene along it; the gizmo's
	// drag moves it (SetSectionPosition, clamped by the caller to the scene
	// plus a margin); Flip Side keeps the other half.
	const FAerotelicSectionPlane& GetSectionPlane() const { return SectionPlane; }
	void SetSectionAxis(EAerotelicSectionAxis Axis);
	void SetSectionFlipped(bool bFlipped);
	void SetSectionPosition(double Position);

	// Union of every visible entity's world bounds (the mirrored halves
	// included); invalid when the scene is empty or everything is hidden.
	FBox GetSceneBounds() const;

	// Fired after the section plane changes in any way (axis, side,
	// position) -- the gizmo actor follows it.
	DECLARE_MULTICAST_DELEGATE(FOnSectionChanged);
	FOnSectionChanged OnSectionChanged;

	// Fired after the entity list changes shape (add/remove/New/Open) --
	// not on every in-place edit, which is each entity's own OnChanged.
	DECLARE_MULTICAST_DELEGATE(FOnEntityListChanged);
	FOnEntityListChanged OnEntityListChanged;

	DECLARE_MULTICAST_DELEGATE(FOnSelectionChanged);
	FOnSelectionChanged OnSelectionChanged;

private:
	UWorld* GetTargetWorld() const;
	bool ConfirmReplaceSceneIfNeeded() const;
	void ClearScene();
	FString UniqueLabel(const FString& BaseName) const;
	AAerotelicEntityActor* SpawnEntity(aerotelic::project_yaml::EntityType Type,
		std::unique_ptr<aerotelic::ISolidModel> Model, const FString& Name);

	UPROPERTY()
	TArray<TWeakObjectPtr<AAerotelicEntityActor>> Entities;

	TWeakObjectPtr<AAerotelicEntityActor> SelectedEntity;

	// The copy/paste clipboard: a whole ProjectEntity, which is already the
	// value form of everything a copy needs (type, spec, placement, mirror,
	// colour, hidden) and keeps copy/paste on the same footing as save and
	// load. Deliberately not cleared by New/Open.
	TOptional<aerotelic::project_yaml::ProjectEntity> Clipboard;

	FString CurrentPath;
	aerotelic::UnitSystem Units;
	double ModelScale = 1.0;
	TArray<aerotelic::MassItem> MassItems;
	TArray<TSharedPtr<FAerotelicAeroLoadCase>> AeroLoadCases;
	aerotelic::LoadCasesSpec LoadCases;
	FAerotelicSurfaceStyle SurfaceStyle;
	FAerotelicShadowStyle ShadowStyle;
	EAerotelicRenderStyle RenderStyle = EAerotelicRenderStyle::Shaded;
	FAerotelicSectionPlane SectionPlane;

	void ApplySectionPlaneToEntities();

	// The rebuild queue (see HasPendingRebuilds): a boolean result (Role
	// empty) to rebuild, or one body's structure to regenerate.
	struct FRebuildItem
	{
		TWeakObjectPtr<AAerotelicEntityActor> Entity;
		FString Role;
		bool operator==(const FRebuildItem& O) const { return Entity == O.Entity && Role == O.Role; }
	};
	FDelegateHandle GeometryChangedHandle;
	FDelegateHandle BodyStructureChangedHandle;
	TArray<FRebuildItem> RebuildQueue;
	TArray<FString> RebuildErrors;
	FTSTicker::FDelegateHandle RebuildTick;
	double LastQueueTime = 0.0;
	int32 RebuildTotal = 0;
	int32 RebuildDone = 0;
	static constexpr double kStructureSettleSeconds = 0.3;
	// Set while QueueDependentRebuilds is re-resolving surface anchors: each
	// ResolveSurfaceAnchor -> ApplyPlacement re-fires OnEntityGeometryChanged,
	// and the top-level pass has already queued the whole subtree, so the
	// re-entrant call is swallowed -- this is what stops the recursion.
	bool bPropagatingAnchors = false;
	// The running optimisation driver (range_opt.py) and its output folder.
	FProcHandle OptProc;
	FString OptOutDir;
	uint8 AeroBackendTag = 0;   // EAeroBackend as its underlying value (0 in-house, 1 MachLine, 2 Galerkin)
	// DependsOn's recursion over anchor + boolean edges, with a visited set so a
	// malformed file cannot loop it.
	bool DependsOnImpl(const AAerotelicEntityActor* Entity, const AAerotelicEntityActor* Other, TSet<const AAerotelicEntityActor*>& Seen) const;
	void OnEntityGeometryChanged(AAerotelicEntityActor* Entity);
	void OnEntityBodyStructureChanged(AAerotelicEntityActor* Entity, const FString& Role, bool bGeometry);
	// Queues what is built over Entity: the boolean results over it and the
	// generated structures downstream of it (bStructuresOnly: the latter
	// alone).
	void QueueDependentRebuilds(const AAerotelicEntityActor* Entity, bool bStructuresOnly = false);
	void QueueRebuild(const FRebuildItem& Item);
	void StartRebuildTicker();
	// The next queued item ready to rebuild (dropping dead entries), or
	// INDEX_NONE; with bRespectSettle a structure is not ready until the
	// scene has settled.
	int32 NextRebuild(bool bRespectSettle);
	void RebuildAt(int32 Index);
	void FinishRebuilds();
	// Generates the structure of every body that has an interior (a skin
	// with plane networks, BodyStructure::HasInterior), as on load;
	// failures into OutFailures.
	void GenerateStructuresWithInterior(TArray<FString>& OutFailures);
};
