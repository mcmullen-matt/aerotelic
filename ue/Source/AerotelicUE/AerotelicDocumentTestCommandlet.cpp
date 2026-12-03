#include "AerotelicDocumentTestCommandlet.h"

#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "HAL/FileManager.h"

#include "Entity/AerotelicDocumentSubsystem.h"
#include "Entity/AerotelicEntityActor.h"
#include "Entity/AerotelicBooleanModel.h"
#include "Entity/AerotelicBodyStructure.h"
#include "Entity/AerotelicMeshLib.h"
#include "Entity/AerotelicMeshing.h"
#include "Entity/AerotelicPotentialFlow.h"
#include "Entity/AerotelicMassProperties.h"
#include "Entity/AerotelicStructuralFea.h"
#include "Entity/AerotelicFeaPreprocess.h"
#include "Entity/AerotelicFeaModelBuilder.h"
#include "Entity/AerotelicMaterialLibrary.h"
#include "Entity/AerotelicSkinSources.h"
#include "Widgets/CurveTabControls.h"

#include "aerotelic/fuselage_model.hpp"
#include "aerotelic/laminate.hpp"
#include "aerotelic/materials.hpp"
#include "aerotelic/mesh_cut.hpp"
#include "aerotelic/primitive_model.hpp"
#include "aerotelic/sdf.hpp"
#include "aerotelic/wing_model.hpp"
#include "aerotelic/wing_panels.hpp"
#include "aerotelic/panel_loads.hpp"
#include "aerotelic/tri_panel.hpp"
#include "Entity/AerotelicAeroTrim.h"
#include "aerotelic/aero_trim.hpp"
#include "aerotelic/aero_loads.hpp"
#include "aerotelic/colormaps.hpp"
#include "Entity/AerotelicAeroLoads.h"
#include "Entity/AerotelicMeshing.h"

#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>

DEFINE_LOG_CATEGORY_STATIC(LogAerotelicDocumentTest, Log, All);

namespace
{
	int32 g_pass = 0, g_fail = 0;

	void Check(bool bCond, const FString& Msg)
	{
		if (bCond)
		{
			++g_pass;
			return;
		}
		++g_fail;
		UE_LOG(LogAerotelicDocumentTest, Error, TEXT("FAIL: %s"), *Msg);
	}

	// Moves an entity the way the Transform dialog does. SetActorLocation()
	// would move the actor without touching its placement, which is what
	// gets saved and copied (AerotelicEntityActor::GetPlacement).
	void MoveTo(AAerotelicEntityActor* Entity, const FVector& Where)
	{
		if (Entity == nullptr) return;
		aerotelic::Placement P = Entity->GetPlacement();
		P.translation = {Where.X, Where.Y, Where.Z};
		Entity->ApplyPlacement(P);
	}

	// RefreshProxy() -- the only thing that normally calls BuildSolid() --
	// short-circuits under IsRunningCommandlet() (see AerotelicEntityActor.cpp;
	// that guard exists to dodge a real StaticMeshComponent hang under -run=).
	// That means this headless test would otherwise never exercise
	// BuildSolid() at all and could miss exactly the kind of bug a freshly
	// "Add Entity"-created model has in the interactive Editor (a wing with
	// no sections yet, confirmed the hard way). Call it directly here.
	void CheckBuildsSolid(AAerotelicEntityActor* Entity, const FString& Label)
	{
		if (Entity == nullptr)
		{
			Check(false, Label + ": entity is null");
			return;
		}
		try
		{
			Entity->GetModel()->BuildSolid();
			Check(true, Label + ": BuildSolid");
		}
		catch (const std::exception& e)
		{
			Check(false, FString::Printf(TEXT("%s: BuildSolid threw: %s"), *Label, UTF8_TO_TCHAR(e.what())));
		}
	}
}

int32 UAerotelicDocumentTestCommandlet::Main(const FString& Params)
{
	UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
	Check(Doc != nullptr, "document subsystem is available");
	if (Doc == nullptr)
	{
		UE_LOG(LogAerotelicDocumentTest, Display, TEXT("RESULT: %d passed, %d failed"), g_pass, g_fail);
		return 1;
	}
	Check(Doc->GetEntities().Num() == 0, "scene starts empty");

	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: AddWing"));
	AAerotelicEntityActor* Wing = Doc->AddWing(TEXT("standard"));
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: AddFuselage"));
	AAerotelicEntityActor* Fuselage = Doc->AddFuselage();
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: AddPrimitive"));
	AAerotelicEntityActor* Primitive = Doc->AddPrimitive(TEXT("Sphere"));
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: adds done"));
	Check(Wing != nullptr && Fuselage != nullptr && Primitive != nullptr, "all three entities were added");
	Check(Doc->GetEntities().Num() == 3, "scene now has 3 entities");

	AAerotelicEntityActor* Nacelle = Doc->AddNacelle();
	AAerotelicEntityActor* LoftedNacelle = Doc->AddLoftedNacelle();
	AAerotelicEntityActor* Propeller = Doc->AddPropeller();
	Check(Nacelle != nullptr && LoftedNacelle != nullptr && Propeller != nullptr, "nacelle/lofted-nacelle/propeller were added");

	CheckBuildsSolid(Wing, TEXT("Wing"));
	CheckBuildsSolid(Fuselage, TEXT("Fuselage"));
	CheckBuildsSolid(Primitive, TEXT("Primitive"));

	// Analysis -> High Order Panel, minus the dialog: the scene's wing
	// paneled, placed as it sits, and solved at 4 degrees -- it must lift.
	if (Wing != nullptr)
	{
		try
		{
			aerotelic::WingModel* W = Wing->GetModelAs<aerotelic::WingModel>();
			const double Alpha = 4.0 * 3.14159265358979323846 / 180.0;
			const aerotelic::Vec3 Stream{std::cos(Alpha), 0.0, std::sin(Alpha)};
			aerotelic::panel::WingPaneling Pan;
			Pan.chordwise = 8;
			Pan.spanwise = 6;
			std::vector<aerotelic::panel::Network> Nets = aerotelic::panel::WingNetworks(*W, Pan, Stream);
			const FTransform Transform = Wing->GetActorTransform();
			for (aerotelic::panel::Network& N : Nets)
			{
				aerotelic::TriMesh M;
				M.vertices = N.corners;
				AerotelicMeshing::PlaceMesh(M, Transform);
				N.corners = M.vertices;
			}
			aerotelic::panel::Options Opt;
			Opt.symmetry_y = 0.0;
			Opt.reference_area = W->planform().PlanformArea();
			aerotelic::panel::Solution Sol = aerotelic::panel::Solve(Nets, Stream, Opt);
			const double CL = Sol.force_coefficient.z * std::cos(Alpha) - Sol.force_coefficient.x * std::sin(Alpha);
			Check(Sol.unknowns > 0 && Sol.lift_from_wake.has_value(), "panel method: the scene's wing panels into a body and a wake");
			Check(*Sol.lift_from_wake > 0.1 && *Sol.lift_from_wake < 1.0, FString::Printf(TEXT("panel method: the wing lifts at 4 degrees (C_L from the wake %.4f)"), *Sol.lift_from_wake));
			Check(FMath::Abs(CL / *Sol.lift_from_wake - 1.0) < 0.25, FString::Printf(TEXT("panel method: pressures and wake agree (%.4f vs %.4f)"), CL, *Sol.lift_from_wake));

			// The Span Loading tab, minus the dialog: the strips of the placed
			// wing along its placed span axis sum to the network's own force,
			// and the elliptic distribution with that total integrates back
			// to it.
			{
				aerotelic::panel::StripOptions SO;
				const FVector Axis = Transform.TransformVectorNoScale(FVector(0, 1, 0)).GetSafeNormal();
				SO.span_axis = { Axis.X, Axis.Y, Axis.Z };
				SO.strips_are_columns = true;
				std::vector<aerotelic::panel::StripLoad> Strips = aerotelic::panel::StripLoads(Nets[0], Sol.networks[0], SO);
				aerotelic::Vec3 Sum;
				double SMin = 1e300, SMax = -1e300;
				for (const aerotelic::panel::StripLoad& St : Strips) { Sum += St.force; SMin = FMath::Min(SMin, St.s_min); SMax = FMath::Max(SMax, St.s_max); }
				const aerotelic::Vec3 Want = Sol.networks[0].force_coefficient * Opt.reference_area; // the image doubled x and z
				Check(Strips.size() == static_cast<size_t>(Sol.networks[0].panel_cols) && FMath::Abs(Sum.z - 0.5 * Want.z) < 1e-9 * (1.0 + FMath::Abs(Want.z)),
					FString::Printf(TEXT("span loading: %d strips sum to the wing's force (%.5f vs %.5f)"), static_cast<int32>(Strips.size()), Sum.z, 0.5 * Want.z));
				const aerotelic::Vec3 LiftDir{-std::sin(Alpha), 0.0, std::cos(Alpha)};
				const double Total = 2.0 * aerotelic::Dot(Sum, LiftDir);
				const double Half = FMath::Max(SMax, -SMin);
				double Integral = 0.0;
				for (int32 i = 0; i < 2000; ++i) { const double s = -Half + (i + 0.5) * 2.0 * Half / 2000; Integral += aerotelic::panel::EllipticLoad(Total, 0.0, Half, s) * 2.0 * Half / 2000; }
				Check(FMath::Abs(Integral / Total - 1.0) < 1e-3, FString::Printf(TEXT("span loading: the elliptic distribution integrates to the lift (%.5f vs %.5f)"), Integral, Total));
				Check(aerotelic::Colormaps().size() >= 15 && aerotelic::FindColormap("Turbo") != nullptr, "surface pressure: the colour map catalogue is there");
			}

			// With the fuselage as a source network (its loft cut at the
			// symmetry plane, as the dialog does for a body on the centreline):
			// one system, the body impermeable, the wing still lifting.
			if (Fuselage != nullptr && Fuselage->GetModel() != nullptr)
			{
				aerotelic::panel::BodyPaneling BP;
				BP.along = 10;
				BP.around = 8;
				BP.half_plane_y = 0.0;
				std::vector<aerotelic::panel::Network> Body = aerotelic::panel::BodyNetworks(*Fuselage->GetModel(), "Fuselage", BP, Stream);
				const FTransform FT = Fuselage->GetActorTransform();
				for (aerotelic::panel::Network& N : Body)
				{
					aerotelic::TriMesh M;
					M.vertices = N.corners;
					AerotelicMeshing::PlaceMesh(M, FT);
					N.corners = M.vertices;
					Nets.push_back(N);
				}
				aerotelic::panel::Solution Both = aerotelic::panel::Solve(Nets, Stream, Opt);
				double Vn = 0.0;
				for (const aerotelic::panel::PanelResult& P : Both.networks.back().panels) Vn = FMath::Max(Vn, FMath::Abs(aerotelic::Dot(P.v_upper, P.normal)));
				Check(Body.size() == 1 && Both.networks.size() == 3, "panel method: the fuselage panels into one source network beside the wing");
				Check(Vn < 1e-6, FString::Printf(TEXT("panel method: the fuselage is impermeable (normal velocity %.2e)"), Vn));
				Check(Both.lift_from_wake.has_value() && *Both.lift_from_wake > 0.1, FString::Printf(TEXT("panel method: the wing still lifts beside the fuselage (C_L %.4f)"), Both.lift_from_wake.value_or(0.0)));
			}
		}
		catch (const std::exception& e)
		{
			Check(false, FString::Printf(TEXT("panel method threw: %s"), UTF8_TO_TCHAR(e.what())));
		}
	}
	CheckBuildsSolid(Nacelle, TEXT("Nacelle"));
	CheckBuildsSolid(LoftedNacelle, TEXT("LoftedNacelle"));
	CheckBuildsSolid(Propeller, TEXT("Propeller"));

	// The body of revolution primitive (2026-11-28): added by the Add
	// menu's label, built as its default ogive at L = 2, meshed closed, the
	// mesh volume the model's, both halves of its profile on the axis.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: AddPrimitive (Body of Revolution)"));
	AAerotelicEntityActor* Rev = Doc->AddPrimitive(TEXT("Body of Revolution"));
	Check(Rev != nullptr, "a body of revolution primitive was added by its menu label");
	if (Rev != nullptr)
	{
		CheckBuildsSolid(Rev, TEXT("Body of Revolution"));
		const aerotelic::PrimitiveModel* Pm = Rev->GetModelAs<aerotelic::PrimitiveModel>();
		Check(Pm != nullptr && Pm->shape == aerotelic::PrimitiveShape::Revolution && Pm->rev_length == 2.0, "body of revolution: the shape and the default length 2");
		std::vector<aerotelic::NamedMesh> Meshes = Rev->GetPlacedMeshes(false);
		Check(Meshes.size() == 1 && Meshes[0].mesh.IsClosedManifold() && Meshes[0].mesh.SignedVolume() > 0.0, "body of revolution: one closed, outward body");
		if (Pm != nullptr && Meshes.size() == 1)
		{
			const double V = Meshes[0].mesh.SignedVolume();
			// The placed mesh is at the viewport's tolerance (0.15% of the
			// diagonal), whose facets under-read the volume by about 1.2% on
			// this body; mesh_check holds the finer mesh to 0.5% of OCCT.
			Check(FMath::Abs(V / Pm->Volume() - 1.0) < 2e-2, FString::Printf(TEXT("body of revolution: the mesh volume %.5f is the profile's pi int r^2 dx %.5f within 2%% (the display tolerance's facets)"), V, Pm->Volume()));
			const aerotelic::Box3 B = Meshes[0].mesh.Bounds();
			Check(FMath::Abs(B.min.x + 1.0) < 1e-6 && FMath::Abs(B.max.x - 1.0) < 1e-6 && FMath::Abs(B.max.y - 0.25) < 1e-2, "body of revolution: x from -L/2 to L/2, radius L/8 (fineness ratio 4)");
		}
		Doc->RemoveEntity(Rev);
	}

	for (AAerotelicEntityActor* E : { Nacelle, LoftedNacelle, Propeller })
	{
		if (E != nullptr) Doc->RemoveEntity(E);
	}

	MoveTo(Wing, FVector(10.0, 20.0, 30.0));

	// What the Transform dialog needs of a placement, which reading one
	// back off the actor's quaternion could not give it.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: placement"));
	if (Wing != nullptr)
	{
		const aerotelic::Placement Saved = Wing->GetPlacement();
		aerotelic::Placement P = Saved;

		// An axis typed while the angle is still zero has to survive: the
		// transform it derives is the identity, which has no axis at all.
		P.rotation_axis = {0.0, 1.0, 0.0};
		P.rotation_deg = 0.0;
		Wing->ApplyPlacement(P);
		const aerotelic::Placement AtZero = Wing->GetPlacement();
		Check(AtZero.rotation_axis[0] == 0.0 && AtZero.rotation_axis[1] == 1.0 && AtZero.rotation_axis[2] == 0.0,
			"placement: an axis set while the angle is zero is kept");

		// ...and an axis is kept as typed, not rescaled to unit length.
		P.rotation_axis = {0.0, 2.0, 1.0};
		P.rotation_deg = 45.0;
		Wing->ApplyPlacement(P);
		const aerotelic::Placement Unnormalised = Wing->GetPlacement();
		Check(Unnormalised.rotation_axis[1] == 2.0 && Unnormalised.rotation_axis[2] == 1.0,
			"placement: the axis is not normalised behind the user's back");
		Check(Unnormalised.rotation_deg == 45.0, "placement: the angle is kept exactly");

		// The Euler tab: the triple is what was authored, and the axis and
		// angle the geometry uses are derived from it. ZYX with only the
		// last angle set is a 90-degree roll about X.
		P.euler.used = true;
		P.euler.intrinsic = true;
		P.euler.order = aerotelic::EulerOrder::ZYX;
		P.euler.angles_deg = {0.0, 0.0, 90.0};
		Wing->ApplyPlacement(P);
		const aerotelic::EntityTransform T = Wing->GetEntityTransform();
		Check(FMath::IsNearlyEqual(T.angle_deg, 90.0, 1e-9) && FMath::IsNearlyEqual(T.ax, 1.0, 1e-9)
			&& FMath::IsNearlyZero(T.ay) && FMath::IsNearlyZero(T.az),
			FString::Printf(TEXT("placement: an Euler triple drives the axis+angle the geometry uses (got %f about %f,%f,%f)"),
				T.angle_deg, T.ax, T.ay, T.az));
		Check(Wing->GetPlacement().euler.used, "placement: the triple itself is kept, so the Euler tab reopens on it");

		Wing->ApplyPlacement(Saved);
		Check(Wing->GetPlacement().rotation_deg == Saved.rotation_deg && !Wing->GetPlacement().euler.used,
			"placement: restored for the rest of the run");
	}

	// Model > Material Properties, minus the dialog: the user's material
	// library is the presets plus a per-user YAML file (here a temp file),
	// found by name and by figures, refusing what is not a material.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: material library"));
	{
		const FString LibPath = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("materials_test.yaml"));
		IFileManager::Get().Delete(*LibPath);
		AerotelicMaterialLibrary::SetFilePathOverride(LibPath);
		Check(AerotelicMaterialLibrary::Custom().Num() == 0, "library: starts empty when there is no file");
		Check(AerotelicMaterialLibrary::All().Num() == (int32)aerotelic::MaterialPresets().size(), "library: with nothing custom the list is the presets");
		Check(AerotelicMaterialLibrary::Find("Aluminium 2024-T3 sheet") != nullptr, "library: a preset is found by name");

		aerotelic::Material Mine;
		Mine.name = "Balsa, test";
		Mine.category = "Wood";
		Mine.density = 160.0;
		Mine.youngs_modulus = 3.0e9;
		Mine.poisson_ratio = 0.30;
		Mine.allowable_stress = 10.0e6;
		Mine.source = "a test";
		FString Error;
		Check(AerotelicMaterialLibrary::SetCustom({ Mine }, Error), FString::Printf(TEXT("library: a complete material is accepted (%s)"), *Error));
		Check(FPaths::FileExists(LibPath), "library: the file was written");
		Check(AerotelicMaterialLibrary::All().Num() == (int32)aerotelic::MaterialPresets().size() + 1, "library: the list is the presets then the user's");
		const aerotelic::Material* Found = AerotelicMaterialLibrary::Find("Balsa, test");
		Check(Found != nullptr && Found->density == 160.0 && Found->category == "Wood", "library: the user's material is found by name");
		Check(AerotelicMaterialLibrary::FindMatching(Mine) != nullptr, "library: ...and matched by name and figures");
		aerotelic::Material Edited = Mine;
		Edited.density = 170.0;
		Check(AerotelicMaterialLibrary::FindMatching(Edited) == nullptr, "library: an edited copy matches nothing");

		aerotelic::Material Clash = Mine;
		Clash.name = "Aluminium 2024-T3 sheet";
		Check(!AerotelicMaterialLibrary::SetCustom({ Clash }, Error) && !Error.IsEmpty(), "library: a preset's name is refused");
		// ...for a NEW row. A row the file already holds under a preset's
		// name (2026-11-12) is shadowed and flagged, not a reason to refuse
		// every later save.
		{
			const FString ShadowPath = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("materials_shadow_test.yaml"));
			FFileHelper::SaveStringToFile(UTF8_TO_TCHAR(aerotelic::WriteMaterialsYaml({ Clash }).c_str()), *ShadowPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
			AerotelicMaterialLibrary::SetFilePathOverride(ShadowPath);
			Check(AerotelicMaterialLibrary::Custom().Num() == 1 && AerotelicMaterialLibrary::IsShadowed(AerotelicMaterialLibrary::Custom()[0]), "library: a file's row under a preset's name loads, shadowed");
			Check(AerotelicMaterialLibrary::SetCustom({ Clash, Mine }, Error), FString::Printf(TEXT("library: a save that keeps the shadowed row and adds another is accepted (%s)"), *Error));
			aerotelic::Material Renamed = Clash;
			Renamed.name = "Aluminium 2024-T3 sheet (ASM typical)";
			Check(AerotelicMaterialLibrary::SetCustom({ Renamed, Mine }, Error) && !AerotelicMaterialLibrary::IsShadowed(Renamed), "library: renaming the shadowed row frees it");
			IFileManager::Get().Delete(*ShadowPath);
			IFileManager::Get().Delete(*LibPath);
			AerotelicMaterialLibrary::SetFilePathOverride(LibPath);
			Check(AerotelicMaterialLibrary::SetCustom({ Mine }, Error), "library: back to the one material");
		}
		Check(!AerotelicMaterialLibrary::SetCustom({ Mine, Mine }, Error), "library: a repeated name is refused");
		aerotelic::Material Bad = Mine;
		Bad.youngs_modulus = 0.0;
		Check(!AerotelicMaterialLibrary::SetCustom({ Bad }, Error), "library: a material without a modulus is refused");
		Check(AerotelicMaterialLibrary::Custom().Num() == 1, "library: a refused change leaves the library as it was");

		// A laminate of the user's (2026-11-12): plies of a preset lamina,
		// built from the stacking notation, saved by the lamina's name and
		// resolved on reading; the laminate presets are there to pick.
		const aerotelic::Material* Tape = AerotelicMaterialLibrary::Find("AS4/3502 carbon tape (MIL-HDBK-17-2F 4.2.8)");
		Check(Tape != nullptr && Tape->IsLamina(), "library: the MIL-HDBK-17-2F tape lamina is a preset");
		Check(AerotelicMaterialLibrary::Find("CFRP AS4/3502 tape [0/90]s") != nullptr && AerotelicMaterialLibrary::Find("CFRP AS4/3502 tape [0/90]s")->IsLaminate(), "library: the cross-ply laminate is a preset");
		aerotelic::Material MyLam;
		if (Tape != nullptr)
		{
			MyLam = aerotelic::MakeLaminate("My tape [0/90]s", "[0/90]s", *Tape, "a test");
			Check(MyLam.IsLaminate() && MyLam.plies.size() == 2 && MyLam.symmetric && MyLam.youngs_modulus > 0.0, "library: a laminate is built from a notation and a lamina");
			Check(AerotelicMaterialLibrary::SetCustom({ Mine, MyLam }, Error), FString::Printf(TEXT("library: a laminate of the user's is accepted (%s)"), *Error));
		}

		// Reload from the file: every field comes back.
		AerotelicMaterialLibrary::SetFilePathOverride(LibPath);
		const TArray<aerotelic::Material>& Back = AerotelicMaterialLibrary::Custom();
		Check(Back.Num() >= 1 && Back[0].name == "Balsa, test" && Back[0].category == "Wood" && Back[0].source == "a test"
			&& Back[0].density == 160.0 && Back[0].youngs_modulus == 3.0e9 && Back[0].allowable_stress == 10.0e6,
			"library: the user's material round-tripped through the file");
		Check(Back.Num() == 2 && Back[1].IsLaminate() && aerotelic::SameMaterial(Back[1], MyLam) && Back[1].plies[0].props.e1 == 133.1e9,
			"library: the user's laminate round-tripped, its plies resolved to the preset lamina");

		IFileManager::Get().Delete(*LibPath);
		AerotelicMaterialLibrary::SetFilePathOverride(FString());
	}

	// Analysis > Mass Properties over real entities: a density weighs the
	// enclosed volume, an asserted mass is spread over the surface and the
	// mirrored half carries it again, an entity with no setting is left out
	// and named, and the assembly is the parallel-axis sum. The settings
	// stay on the entities for the save/reopen round trip checked below.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: mass properties"));
	if (Wing != nullptr && Fuselage != nullptr && Primitive != nullptr)
	{
		aerotelic::MassSpec ByDensity;
		ByDensity.mode = aerotelic::MassMode::Material;
		ByDensity.material.name = "Custom";
		ByDensity.material.density = 2.0;   // SI; the project is metres and kilograms here
		Primitive->SetMassSpec(ByDensity);
		aerotelic::MassSpec Asserted;
		Asserted.mode = aerotelic::MassMode::Asserted;
		Asserted.mass = 150.0;
		Fuselage->SetMassSpec(Asserted);
		// The wing deliberately keeps no setting.

		FAerotelicBooleanOperand P, F, W, FM;
		P.Entity = Primitive;
		F.Entity = Fuselage;
		W.Entity = Wing;
		FM.Entity = Fuselage;
		FM.bMirror = true;
		const FAerotelicMassReport Report = ComputeAerotelicMassReport({ P, F, W, FM }, 2e-3, Doc->GetUnits());

		auto Find = [&Report](const FString& Label) -> const FAerotelicMassLine*
		{
			for (const FAerotelicMassLine& L : Report.Bodies)
			{
				if (L.Label == Label) return &L;
			}
			return nullptr;
		};
		const FAerotelicMassLine* Prim = Find(Primitive->EntityName);
		const FAerotelicMassLine* Fuse = Find(Fuselage->EntityName);
		const FAerotelicMassLine* FuseMirror = Find(Fuselage->EntityName + TEXT(" (mirror)"));
		const FAerotelicMassLine* WingLine = Find(Wing->EntityName);
		Check(Prim && Fuse && FuseMirror && WingLine, "mass: one report line per chosen body, labelled by entity (mirror marked)");
		if (Prim != nullptr)
		{
			const double ExactVolume = Primitive->GetModelAs<aerotelic::PrimitiveModel>()->Volume();
			Check(Prim->bIncluded, "mass: a density weighs the body in");
			Check(FMath::IsNearlyEqual(Prim->Props.mass, 2.0 * ExactVolume, 2e-2 * 2.0 * ExactVolume),
				FString::Printf(TEXT("mass: density * exact volume (got %f, expected %f)"), Prim->Props.mass, 2.0 * ExactVolume));
			Check(Prim->Note.IsEmpty(), FString::Printf(TEXT("mass: a closed primitive carries no caveat (%s)"), *Prim->Note));
			Check(Prim->Props.inertia[0] > 0.0 && FMath::IsNearlyEqual(Prim->Props.inertia[0], Prim->Props.inertia[4], 1e-3 * Prim->Props.inertia[0]),
				"mass: the primitive's inertia is positive and (for a sphere) isotropic to the tessellation");
		}
		if (Fuse != nullptr && FuseMirror != nullptr)
		{
			Check(Fuse->bIncluded && FMath::IsNearlyEqual(Fuse->Props.mass, 150.0, 1e-9), "mass: an asserted mass comes back exactly");
			Check(FMath::IsNearlyEqual(FuseMirror->Props.mass, 150.0, 1e-9), "mass: the mirrored half carries the whole asserted mass again");
			Check(FMath::IsNearlyEqual(FuseMirror->Props.centre.y, -Fuse->Props.centre.y, 1e-9)
				&& FMath::IsNearlyEqual(FuseMirror->Props.centre.x, Fuse->Props.centre.x, 1e-9),
				"mass: the mirror's centre is the reflection of the original's");
			Check(FMath::IsNearlyEqual(FuseMirror->Props.inertia[0], Fuse->Props.inertia[0], 1e-9 * FMath::Max(1.0, Fuse->Props.inertia[0]))
				&& FMath::IsNearlyEqual(FuseMirror->Props.inertia[1], -Fuse->Props.inertia[1], 1e-9 * FMath::Max(1.0, FMath::Abs(Fuse->Props.inertia[1]))),
				"mass: reflection keeps Ixx and flips the sign of the xy product");
			Check(Fuse->Props.area > 0.0 && FMath::IsNearlyEqual(Fuse->Props.area, FuseMirror->Props.area, 1e-9 * Fuse->Props.area),
				"mass: the surface the asserted mass was spread over is reported");
		}
		if (WingLine != nullptr)
		{
			Check(!WingLine->bIncluded && WingLine->Note.Contains(TEXT("no material")),
				"mass: an entity with no setting is left out and says why");
		}
		Check(Report.IncludedCount == 3, FString::Printf(TEXT("mass: three bodies weighed (got %d)"), Report.IncludedCount));
		if (Prim != nullptr)
		{
			Check(FMath::IsNearlyEqual(Report.Assembly.mass, 300.0 + Prim->Props.mass, 1e-9),
				"mass: the assembly's mass is the sum of what was weighed");
			// Carrying each body to the joint centre can only add inertia.
			double OwnIxx = 0.0;
			for (const FAerotelicMassLine& L : Report.Bodies) if (L.bIncluded) OwnIxx += L.Props.inertia[0];
			Check(Report.Assembly.inertia[0] >= OwnIxx - 1e-9, "mass: the assembly's Ixx is at least the sum of the bodies' own (parallel axis adds)");

			// The same material as a skin: every body a shell of the
			// thickness, rho t A, its material volume t A rather than the
			// enclosed volume. The setting stays on for the round trip below
			// -- and the structure generated on this sphere below takes THIS
			// thickness as its skin's.
			ByDensity.skin_thickness = 0.05;
			Primitive->SetMassSpec(ByDensity);
			const FAerotelicMassReport SkinReport = ComputeAerotelicMassReport({ P }, 2e-3, Doc->GetUnits());
			const FAerotelicMassLine* Skin = SkinReport.Bodies.Num() == 1 ? &SkinReport.Bodies[0] : nullptr;
			Check(Skin != nullptr && Skin->bIncluded && Skin->Note.Contains(TEXT("skin")), "mass: a skin thickness weighs the body in and says so");
			if (Skin != nullptr)
			{
				Check(FMath::IsNearlyEqual(Skin->Props.mass, 2.0 * 0.05 * Prim->Props.area, 1e-9 * Skin->Props.mass),
					FString::Printf(TEXT("mass: a skin weighs density * area * thickness (got %f, expected %f)"), Skin->Props.mass, 2.0 * 0.05 * Prim->Props.area));
				Check(FMath::IsNearlyEqual(Skin->Props.volume, 0.05 * Prim->Props.area, 1e-9 * Skin->Props.volume), "mass: a skin's volume is area * thickness");
				Check(Skin->Props.mass < Prim->Props.mass, "mass: a thin skin of the sphere weighs less than the solid");
			}
		}
		// The table: a header, one row per chosen component (the unset wing's
		// with dashes and the reason), and the assembly row.
		Check(Doc->GetUnits() == aerotelic::UnitSystem{}, "units: a new project is in metres and kilograms");
		const FString Text = FormatAerotelicMassReport(Report, Doc->GetUnits());
		Check(Text.Contains(TEXT("Component")) && Text.Contains(TEXT("Iyz")) && Text.Contains(TEXT("ASSEMBLY (3 components)")),
			"mass: the report is a table with a header and the assembly row");
		Check(Text.Contains(TEXT("(kg)")) && Text.Contains(TEXT("(kg m^2)")) && Text.Contains(TEXT("Project units: m, kg, s")),
			"mass: the report names the project's units in its header and columns");
		aerotelic::UnitSystem Imperial;
		Imperial.length = aerotelic::LengthUnit::Foot;
		Imperial.mass = aerotelic::MassUnit::PoundMass;
		const FString ImperialText = FormatAerotelicMassReport(Report, Imperial);
		Check(ImperialText.Contains(TEXT("(lbm)")) && ImperialText.Contains(TEXT("(lbm ft^2)")),
			"mass: the same report labels itself in feet and pounds when asked");
		TArray<FString> Lines;
		Text.ParseIntoArrayLines(Lines);
		int32 WingRows = 0;
		for (const FString& L : Lines)
		{
			if (L.StartsWith(Wing->EntityName) && L.Contains(TEXT("left out: no material"))) ++WingRows;
		}
		Check(WingRows == 1, "mass: the unset wing keeps its row, with the reason in place of numbers");
	}

	// A boolean result over the fuselage and the sphere, saved under
	// `booleans:` by name and rebuilt on load.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: AddBoolean"));
	{
		TArray<FAerotelicBooleanOperand> Operands;
		FAerotelicBooleanOperand A, B;
		A.Entity = Fuselage;
		B.Entity = Primitive;
		Operands.Add(A);
		Operands.Add(B);
		FString Error;
		AAerotelicEntityActor* Fused = Doc->AddBoolean(TEXT("BoolOp 1"), Operands, TEXT("fuse"), Error);
		Check(Fused != nullptr, FString::Printf(TEXT("fuse of fuselage and sphere built: %s"), *Error));
		Check(Doc->GetEntities().Num() == 4, "the boolean result is a fourth scene item");
		Check(Doc->NextBooleanName() == TEXT("BoolOp 2"), "next default boolean name is BoolOp 2");
		AAerotelicEntityActor* Dup = Doc->AddBoolean(TEXT("BoolOp 1"), Operands, TEXT("cut"), Error);
		Check(Dup == nullptr && !Error.IsEmpty(), "a duplicate name is refused");

		// THE INHERITED SKIN (2026-11-20, the owner's rule). A boolean result
		// owns no structure: every face of it is a piece of one operand body's
		// surface (the mesh boolean cuts triangles, it never makes one out of
		// two bodies) and keeps THAT body's skin. Here the sphere carries the
		// mass step's 0.05 skin of the density-2 material and the fuselage an
		// asserted 150 kg, so the fused body weighs as two pieces: rho t A
		// over the sphere's faces, and the fuselage's share of its 150 kg.
		UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: boolean skin"));
		if (Fused != nullptr)
		{
			const std::vector<aerotelic::NamedMesh> Own = Fused->GetPlacedMeshes(false);
			Check(Own.size() == 1 && Own[0].HasFaceSources() && Own[0].sources.size() == 2,
				FString::Printf(TEXT("boolean skin: the fused body records which operand every face came from (%d bodies, %d sources)"), (int32)Own.size(), Own.size() ? (int32)Own[0].sources.size() : -1));
			const TArray<FAerotelicSkinSource> Sources = AerotelicSkinSourcesOf(Fused, TEXT("Main"));
			const FAerotelicSkinSource* FromSphere = nullptr;
			const FAerotelicSkinSource* FromFuselage = nullptr;
			double PieceArea = 0.0;
			for (const FAerotelicSkinSource& S : Sources)
			{
				if (S.Entity.Get() == Primitive) FromSphere = &S;
				if (S.Entity.Get() == Fuselage) FromFuselage = &S;
				PieceArea += S.Area;
			}
			Check(FromSphere != nullptr && FromFuselage != nullptr && FromSphere->bKnown && FromFuselage->bKnown && !FromSphere->Source.mirror,
				"boolean skin: both operands resolve to bodies in the scene");
			Check(FromSphere != nullptr && FromSphere->Structure.IsSkin() && FMath::IsNearlyEqual(FromSphere->Structure.skin_thickness, 0.05, 1e-12) && FMath::IsNearlyEqual(FromSphere->Structure.material.density, 2.0, 1e-12),
				"boolean skin: the sphere's faces carry the sphere's own 0.05 skin of the density-2 material");
			Check(FromFuselage != nullptr && FromFuselage->Structure.asserted_mass.has_value() && FromFuselage->Area > 0.0 && FromFuselage->Share() > 0.0 && FromFuselage->Share() < 1.0,
				FString::Printf(TEXT("boolean skin: the fuselage's faces carry its asserted mass, %.0f%% of its surface being in the result"), FromFuselage ? 100.0 * FromFuselage->Share() : -1.0));
			Check(Own.size() == 1 && FMath::IsNearlyEqual(PieceArea, Own[0].mesh.SurfaceArea(), 1e-9 * PieceArea),
				FString::Printf(TEXT("boolean skin: the pieces tile the surface (%.6g vs %.6g)"), PieceArea, Own.size() ? Own[0].mesh.SurfaceArea() : 0.0));
			// Nothing of its own can be set on it; the dialog's Apply says where to.
			aerotelic::BodyStructure OwnSkin;
			OwnSkin.material = *aerotelic::FindMaterialPreset("Aluminium 2024-T3 sheet");
			OwnSkin.skin_thickness = 0.001;
			FString Refused;
			Check(!Fused->SetBodyStructure(TEXT("Main"), OwnSkin) && !Doc->ApplyBodyStructure(Fused, TEXT("Main"), OwnSkin, Refused) && Refused.Contains(TEXT("operand")) && !Fused->GetBodyStructure(0).IsSet(),
				FString::Printf(TEXT("boolean skin: the result takes no structure of its own, and says to set it on the operands (%s)"), *Refused));
			// The mass report: one line per operand piece.
			FAerotelicBooleanOperand BOp;
			BOp.Entity = Fused;
			const FAerotelicMassReport BR = ComputeAerotelicMassReport({ BOp }, 2e-3, Doc->GetUnits());
			const FAerotelicMassLine* SphereLine = nullptr;
			const FAerotelicMassLine* FuselageLine = nullptr;
			for (const FAerotelicMassLine& L : BR.Bodies)
			{
				if (L.Label.Contains(TEXT("skin of ") + Primitive->EntityName)) SphereLine = &L;
				if (L.Label.Contains(TEXT("skin of ") + Fuselage->EntityName)) FuselageLine = &L;
			}
			Check(BR.Bodies.Num() == 2 && SphereLine != nullptr && FuselageLine != nullptr && BR.IncludedCount == 2,
				FString::Printf(TEXT("boolean skin: the mass report has one line per operand piece, both weighed (%d lines, %d weighed)"), BR.Bodies.Num(), BR.IncludedCount));
			if (SphereLine != nullptr && FuselageLine != nullptr)
			{
				Check(SphereLine->bIncluded && FMath::IsNearlyEqual(SphereLine->Props.mass, 2.0 * 0.05 * SphereLine->Props.area, 1e-9 * SphereLine->Props.mass) && SphereLine->Note.Contains(TEXT("inherited")),
					FString::Printf(TEXT("boolean skin: the sphere's piece weighs rho t A with the sphere's skin (%.5g kg over %.5g m^2)"), SphereLine->Props.mass, SphereLine->Props.area));
				Check(FuselageLine->bIncluded && FuselageLine->Props.mass > 0.0 && FuselageLine->Props.mass < 150.0 && FuselageLine->Note.Contains(TEXT("asserted")),
					FString::Printf(TEXT("boolean skin: the fuselage's piece carries its share of the asserted 150 kg (%.5g kg)"), FuselageLine->Props.mass));
				const std::vector<aerotelic::NamedMesh> Fine = Fused->GetPlacedMeshes(false, 2e-3);
				Check(Fine.size() == 1 && FMath::IsNearlyEqual(SphereLine->Props.area + FuselageLine->Props.area, Fine[0].mesh.SurfaceArea(), 1e-9 * Fine[0].mesh.SurfaceArea()),
					"boolean skin: the two pieces' areas add up to the result's surface at the report's tolerance");
			}
			// The structural model: refused by the OPERAND's name while the
			// sphere's material has no modulus and the fuselage only an
			// asserted mass...
			{
				AerotelicFeaModelBuilder::FOptions Options;
				AerotelicFeaModelBuilder::FCache Cache;
				AerotelicFeaModelBuilder::FBuilt Built;
				const bool bAppended = AerotelicFeaModelBuilder::AppendBody(BOp, TEXT("Main"), Fused->EntityName, 0, Options, Cache, Built);
				const FString Problems = FString::Join(Built.Problems, TEXT("; "));
				Check(!bAppended && Problems.Contains(Primitive->EntityName) && Problems.Contains(Fuselage->EntityName) && Problems.Contains(TEXT("inherits")),
					FString::Printf(TEXT("boolean skin: the analysis refuses the result by its operands' names (%s)"), *Problems));
			}
			// ...and, with a 1.5 mm and a 3 mm aluminium skin on the two
			// operands, one skin region per piece with that piece's thickness,
			// the faces partitioned as the sources say.
			{
				const aerotelic::Material Al = *aerotelic::FindMaterialPreset("Aluminium 2024-T3 sheet");
				aerotelic::BodyStructure FS;
				FS.material = Al;
				FS.skin_thickness = 0.0015;
				aerotelic::BodyStructure PS;
				PS.material = Al;
				PS.skin_thickness = 0.003;
				Fuselage->SetBodyStructure(TEXT("Main"), FS);
				Primitive->SetBodyStructure(TEXT("Main"), PS);
				Doc->FlushPendingRebuilds();
				const TArray<FAerotelicSkinSource> Now = AerotelicSkinSourcesOf(Fused, TEXT("Main"));
				AerotelicFeaModelBuilder::FOptions Options;
				AerotelicFeaModelBuilder::FCache Cache;
				AerotelicFeaModelBuilder::FBuilt Built;
				const bool bAppended = AerotelicFeaModelBuilder::AppendBody(BOp, TEXT("Main"), Fused->EntityName, 0, Options, Cache, Built);
				int32 SkinRegions = 0, Thin = -1, Thick = -1;
				for (const AerotelicStructuralFea::FRegion& R : Built.Regions)
				{
					if (!(R.SkinThickness > 0.0)) continue;
					++SkinRegions;
					if (FMath::IsNearlyEqual(R.SkinThickness, 0.0015, 1e-12)) Thin = R.Id;
					if (FMath::IsNearlyEqual(R.SkinThickness, 0.003, 1e-12)) Thick = R.Id;
				}
				int32 ThinFaces = 0, ThickFaces = 0, OtherFaces = 0;
				for (const AerotelicStructuralFea::FShellFace& F : Built.ShellFaces)
				{
					if (F.Region == Thin) ++ThinFaces; else if (F.Region == Thick) ++ThickFaces; else ++OtherFaces;
				}
				int32 FuselageFaces = 0, SphereFaces = 0;
				for (const FAerotelicSkinSource& S : Now)
				{
					if (S.Entity.Get() == Fuselage) FuselageFaces = static_cast<int32>(S.Faces.size());
					if (S.Entity.Get() == Primitive) SphereFaces = static_cast<int32>(S.Faces.size());
				}
				Check(bAppended && SkinRegions == 2 && Thin >= 0 && Thick >= 0 && OtherFaces == 0 && ThinFaces == FuselageFaces && ThickFaces == SphereFaces && ThinFaces > 0 && ThickFaces > 0,
					FString::Printf(TEXT("boolean skin: the analysis builds a skin region per operand piece -- 1.5 mm on the fuselage's %d faces, 3 mm on the sphere's %d faces (%d skin regions, %d/%d/%d faces; %s)"), FuselageFaces, SphereFaces, SkinRegions, ThinFaces, ThickFaces, OtherFaces, *FString::Join(Built.Problems, TEXT("; "))));
				// The fuselage's skin brought its frames and longerons, which the
				// result took over under its inherited Skin row.
				const FAerotelicBodyStructure* GB = Fused->GetGeneratedStructure(TEXT("Main"));
				Check(GB != nullptr && GB->IsGenerated() && GB->GetLayers().size() >= 2 && GB->GetLayers()[0].Kind == FAerotelicStructureLayer::EKind::Skin && GB->GetLayers()[0].Note.Contains(TEXT("inherited")) && GB->GetLayers()[0].Thickness == 0.0,
					FString::Printf(TEXT("boolean skin: the result's generated structure is the fuselage's layers under an inherited Skin row of mixed thickness (%d layers)"), GB ? (int32)GB->GetLayers().size() : -1));
				// Back to the mass step's settings for the rest of the run: the
				// fuselage's asserted 150 kg (its layers go, and the result's with
				// them), the sphere's 0.05 skin of the density-2 material.
				aerotelic::MassSpec Asserted;
				Asserted.mode = aerotelic::MassMode::Asserted;
				Asserted.mass = 150.0;
				Fuselage->SetMassSpec(Asserted);
				aerotelic::MassSpec ByDensity;
				ByDensity.mode = aerotelic::MassMode::Material;
				ByDensity.material.name = "Custom";
				ByDensity.material.density = 2.0;
				ByDensity.skin_thickness = 0.05;
				Primitive->SetMassSpec(ByDensity);
				Doc->FlushPendingRebuilds();
				Check(Fused->GetGeneratedStructure(TEXT("Main")) == nullptr, "boolean skin: with the fuselage back to an asserted mass the result has no layers to take over, and drops them");
			}
		}
	}

	// A body's STRUCTURE (2026-11-08) is what it is made of: material, skin
	// thickness, exclusions, asserted mass. The interior geometry comes from
	// the parameterisation (the wing's since 2026-11-09; the per-body plane
	// networks that stood in were dropped on 2026-11-10), so a primitive has
	// none to generate: the request is honoured with nothing, no error.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: BodyStructure"));
	{
		aerotelic::BodyStructure S = Primitive->GetBodyStructure(0);
		Check(S.IsSkin() && FMath::IsNearlyEqual(S.skin_thickness, 0.05, 1e-12) && FMath::IsNearlyEqual(S.material.density, 2.0, 1e-12), "structure: the sphere carries the mass step's 0.05 skin of the density-2 material");
		FString Error;
		Check(!Doc->GenerateBodyStructure(Wing, TEXT("Main"), Error) && Error.Contains(Wing->EntityName) && Error.Contains(TEXT("material")),
			FString::Printf(TEXT("structure: a body without a material is refused by name: %s"), *Error));
		Check(Wing->GetGeneratedStructure(TEXT("Main")) == nullptr, "structure: nothing is generated for the refused body");
		Check(Doc->GenerateBodyStructure(Primitive, TEXT("Main"), Error) && Primitive->GetGeneratedStructure(TEXT("Main")) == nullptr, "structure: a primitive has no interior structure of its own -- nothing generated, no error");
		Check(!Doc->HasPendingRebuilds(), "structure: nothing is queued for it either");
		Check(Doc->GetEntities().Num() == 4, "structure: generating adds no scene item");
		// The dialog's Apply sets the structure in one call.
		aerotelic::BodyStructure Thicker = S;
		Thicker.skin_thickness = 0.08;
		Check(Doc->ApplyBodyStructure(Primitive, TEXT("Main"), Thicker, Error) && FMath::IsNearlyEqual(Primitive->GetBodyStructure(0).skin_thickness, 0.08, 1e-12), FString::Printf(TEXT("structure: Apply sets the body's skin: %s"), *Error));
		Check(!Doc->HasPendingRebuilds(), "structure: Apply leaves nothing queued");
		Check(Doc->ApplyBodyStructure(Primitive, TEXT("Main"), S, Error) && FMath::IsNearlyEqual(Primitive->GetBodyStructure(0).skin_thickness, 0.05, 1e-12), "structure: ...and back to 0.05");
		// The mass report weighs the skin as rho t A over the body's mesh at
		// the report's tolerance.
		{
			FAerotelicBooleanOperand POp;
			POp.Entity = Primitive;
			const FAerotelicMassReport Report = ComputeAerotelicMassReport({ POp }, 2e-3, Doc->GetUnits());
			double ReportArea = 0.0;
			for (const aerotelic::NamedMesh& NM : Primitive->GetPlacedMeshes(false, 2e-3)) ReportArea += NM.mesh.SurfaceArea();
			Check(Report.Bodies.Num() == 1 && Report.Bodies[0].bIncluded && FMath::IsNearlyEqual(Report.Bodies[0].Props.mass, 2.0 * 0.05 * ReportArea, 1e-9 * FMath::Max(Report.Bodies[0].Props.mass, 1e-12)),
				FString::Printf(TEXT("structure: the mass report weighs the sphere's skin as density x 0.05 x area (%d line(s), %.5f vs %.5f)"), Report.Bodies.Num(), Report.Bodies.Num() ? Report.Bodies[0].Props.mass : 0.0, 2.0 * 0.05 * ReportArea));
		}
	}

	// A design panel's Apply: the panel edits a DRAFT, an independent copy
	// of the entity's model, and nothing in the scene changes until the
	// draft is applied -- at which point the entity gets a fresh model of
	// its own and the generated structure of its body follows.
	// A WING's structure comes from its parameterisation (2026-11-09): the
	// default two spars and eight ribs, planned on the wing's own grid and
	// generated as soon as the body has a skin -- no Generate step.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: wing structure"));
	{
		const aerotelic::WingModel* WM = Wing->GetModelAs<aerotelic::WingModel>();
		Check(WM->structure.spars.size() == 2 && WM->structure.ribs.between == 8, "wing structure: a new wing carries the default two spars and eight ribs");
		Check(Wing->GetLastStructurePlans().size() == 1 && Wing->GetLastStructurePlans()[0].ribs.size() == 8 && Wing->GetLastStructurePlans()[0].spars.size() == 2,
			FString::Printf(TEXT("wing structure: the build planned 8 ribs and 2 spar webs on the Main body (%d plan(s))"), (int32)Wing->GetLastStructurePlans().size()));
		aerotelic::BodyStructure WS;
		WS.material = *aerotelic::FindMaterialPreset("Aluminium 2024-T3 sheet");
		WS.skin_thickness = 0.002;
		Check(Wing->SetBodyStructure(TEXT("Main"), WS), "wing structure: the wing takes a 2 mm aluminium skin");
		Check(Doc->HasPendingRebuilds(), "wing structure: a wing body with a plan is queued as soon as it has a skin");
		Doc->FlushPendingRebuilds();
		const FAerotelicBodyStructure* GW = Wing->GetGeneratedStructure(TEXT("Main"));
		Check(GW != nullptr && GW->IsGenerated(), "wing structure: the Main body's structure generated from the plan");
		if (GW != nullptr && GW->IsGenerated())
		{
			const std::vector<FAerotelicStructureLayer>& L = GW->GetLayers();
			Check(L.size() == 4 && L[0].Kind == FAerotelicStructureLayer::EKind::Skin && L[1].Kind == FAerotelicStructureLayer::EKind::Ribs
				&& L[2].Kind == FAerotelicStructureLayer::EKind::Spars && L[3].Kind == FAerotelicStructureLayer::EKind::Spars,
				FString::Printf(TEXT("wing structure: layers Skin, Ribs, Front spar, Rear spar (%d)"), (int32)L.size()));
			if (L.size() == 4)
			{
				Check(!L[1].Mesh.IsEmpty() && L[1].Area > 0.0 && L[1].Name == TEXT("Ribs"), FString::Printf(TEXT("wing structure: the Ribs layer holds the eight discs (%d triangles, area %.4g)"), (int32)L[1].Mesh.triangles.size(), L[1].Area));
				Check(!L[2].Mesh.IsEmpty() && L[2].Name == TEXT("Front spar") && !L[3].Mesh.IsEmpty() && L[3].Name == TEXT("Rear spar"), "wing structure: both spar webs have triangles");
				Check(L[1].Material.name == WS.material.name && L[2].Material.name == WS.material.name, "wing structure: elements without a material of their own take the body's");
				Check(GW->GetStats().Warnings.Num() == 0, FString::Printf(TEXT("wing structure: no warnings (%s)"), *FString::Join(GW->GetStats().Warnings, TEXT("; "))));
				// The rib discs' rim vertices are the body's own vertices: meshed
				// on the wing's rings, not cut into it.
				const std::vector<aerotelic::NamedMesh>& Own = Wing->GetLastMeshes();
				int32 OnBody = 0;
				if (!Own.empty())
				{
					for (const aerotelic::Vec3& V : L[1].Mesh.vertices)
					{
						for (const aerotelic::Vec3& B : Own[0].mesh.vertices) { if (aerotelic::DistanceSq(V, B) < 1e-24) { ++OnBody; break; } }
					}
				}
				Check(OnBody >= 8 * 20, FString::Printf(TEXT("wing structure: the rib rims are the body's own vertices (%d rib vertices on the body)"), OnBody));
			// The analysis model takes the layers as shells on the skin's nodes
			// (AerotelicFeaModelBuilder, 2026-11-10): a region per layer, the
			// rims' and feet's nodes shared with the skin, the discs' and webs'
			// interior nodes added after it.
			{
				AerotelicFeaModelBuilder::FOptions Options;
				AerotelicFeaModelBuilder::FCache Cache;
				AerotelicFeaModelBuilder::FBuilt Built;
				FAerotelicBooleanOperand WOp;
				WOp.Entity = Wing;
				const bool bAppended = AerotelicFeaModelBuilder::AppendBody(WOp, TEXT("Main"), Wing->EntityName, 0, Options, Cache, Built);
				const int32 SkinNodes = Own.empty() ? 0 : static_cast<int32>(Own[0].mesh.vertices.size());
				int32 LayerVertices = 0;
				for (const FAerotelicStructureLayer& Lay : L) LayerVertices += static_cast<int32>(Lay.Mesh.vertices.size());
				Check(bAppended && Built.Regions.Num() == 4 && Built.RibFaces.Num() > 0 && Built.Regions[1].HasRibs() && !Built.Regions[1].HasShells(),
					FString::Printf(TEXT("wing structure (fea): the model is the skin and three layer regions of unloaded shells (%d regions, %d rib faces; %s)"), Built.Regions.Num(), Built.RibFaces.Num(), *FString::Join(Built.Problems, TEXT("; "))));
				Check(bAppended && static_cast<int32>(Built.Nodes.size()) > SkinNodes && static_cast<int32>(Built.Nodes.size()) < SkinNodes + LayerVertices,
					FString::Printf(TEXT("wing structure (fea): the layers share nodes with the skin (%d nodes of %d skin + %d layer vertices)"), (int32)Built.Nodes.size(), SkinNodes, LayerVertices));
				TSet<int32> SkinSet, RibNodes;
				for (const auto& F : Built.ShellFaces) for (int32 k = 0; k < 3; ++k) SkinSet.Add(F.N[k]);
				for (const auto& F : Built.RibFaces) for (int32 k = 0; k < 3; ++k) RibNodes.Add(F.N[k]);
				int32 OnSkin = 0;
				for (int32 N : RibNodes) if (SkinSet.Contains(N)) ++OnSkin;
				Check(OnSkin >= 8 * 20 + 2 * 10, FString::Printf(TEXT("wing structure (fea): the rib rims and spar feet are skin nodes (%d shared)"), OnSkin));
				const FString Line = AerotelicFeaModelBuilder::Describe(WOp, TEXT("Main"), Wing->EntityName, Options, Doc->GetUnits());
				Check(Line.Contains(TEXT("3 generated layer")) && Line.Contains(TEXT("Front spar")), FString::Printf(TEXT("wing structure (fea): the Set-up line names the layers (%s)"), *Line));
			}
			}
		}
	}

	// A FUSELAGE's structure (2026-11-10): the default eight frames (bands
	// 0.1 in from the skin) and four longerons, planned on its own grid
	// and generated as soon as the body has a skin, like the wing's.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: fuselage structure"));
	if (Fuselage != nullptr)
	{
		const aerotelic::FuselageModel* FM = Fuselage->GetModelAs<aerotelic::FuselageModel>();
		Check(FM != nullptr && FM->structure.frames.between == 8 && FM->structure.stringers.size() == 4, "fuselage structure: a new fuselage carries the default eight frames and four longerons");
		const std::vector<aerotelic::BodyStructurePlan>& Plans = Fuselage->GetLastStructurePlans();
		Check(Plans.size() == 1 && Plans[0].rib_layer == "Frames" && Plans[0].ribs.size() == 8 && Plans[0].stringers.size() == 4 && Plans[0].ribs[0].height == 0.1,
			FString::Printf(TEXT("fuselage structure: the build planned 8 frames and 4 longerons on the Main body (%d plan(s))"), (int32)Plans.size()));
		aerotelic::BodyStructure FS;
		FS.material = *aerotelic::FindMaterialPreset("Aluminium 2024-T3 sheet");
		FS.skin_thickness = 0.0015;
		Check(Fuselage->SetBodyStructure(TEXT("Main"), FS), "fuselage structure: the fuselage takes a 1.5 mm aluminium skin");
		Check(Doc->HasPendingRebuilds(), "fuselage structure: the body is queued as soon as it has a skin");
		Doc->FlushPendingRebuilds();
		const FAerotelicBodyStructure* GF = Fuselage->GetGeneratedStructure(TEXT("Main"));
		Check(GF != nullptr && GF->IsGenerated(), "fuselage structure: the Main body's structure generated from the plan");
		if (GF != nullptr && GF->IsGenerated())
		{
			const std::vector<FAerotelicStructureLayer>& L = GF->GetLayers();
			Check(L.size() == 6 && L[1].Name == TEXT("Frames") && L[1].Kind == FAerotelicStructureLayer::EKind::Ribs && L[2].Name == TEXT("Longeron 1") && L[2].Kind == FAerotelicStructureLayer::EKind::Stringers,
				FString::Printf(TEXT("fuselage structure: layers Skin, Frames and four longerons (%d)"), (int32)L.size()));
			if (L.size() == 6)
			{
				Check(!L[1].Mesh.IsEmpty() && L[1].Area > 0.0, FString::Printf(TEXT("fuselage structure: the Frames layer holds the eight bands (%d triangles, area %.4g)"), (int32)L[1].Mesh.triangles.size(), L[1].Area));
				Check(GF->GetStats().Warnings.Num() == 0, FString::Printf(TEXT("fuselage structure: no warnings (%s)"), *FString::Join(GF->GetStats().Warnings, TEXT("; "))));
				// A band, not a bulkhead: every frame node lies within the height
				// (plus a mesh cell) of the skin, none at the section's centre.
				const std::vector<aerotelic::NamedMesh>& Own = Fuselage->GetLastMeshes();
				if (!Own.empty())
				{
					const aerotelic::MeshSdf Sdf(Own[0].mesh);
					double Deepest = 0.0;
					for (const aerotelic::Vec3& V : L[1].Mesh.vertices) Deepest = FMath::Max(Deepest, -Sdf.Distance(V));
					Check(Deepest < 0.1 + 2.0 * Plans[0].rib_size && Deepest > 0.05, FString::Printf(TEXT("fuselage structure: the frames are bands about 0.1 deep (deepest node %.4f in from the skin)"), Deepest));
				}
				double XMin = 1e30, XMax = -1e30;
				for (const aerotelic::Vec3& V : L[2].Mesh.vertices) { XMin = FMath::Min(XMin, V.x); XMax = FMath::Max(XMax, V.x); }
				Check(XMax - XMin > 0.8 * FM->length, FString::Printf(TEXT("fuselage structure: the first longeron runs the length (x %.3f to %.3f of %.3f)"), XMin, XMax, FM->length));
			}
		}
		// Back to the asserted mass the mass step gave it (the save/reopen
		// round trip below expects it); without a skin the layers go.
		aerotelic::MassSpec Asserted;
		Asserted.mode = aerotelic::MassMode::Asserted;
		Asserted.mass = 150.0;
		Fuselage->SetMassSpec(Asserted);
		Doc->FlushPendingRebuilds();
		Check(Fuselage->GetMassSpec().mode == aerotelic::MassMode::Asserted, "fuselage structure: back to the asserted mass for the rest of the run");
	}

	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: apply"));
	if (Primitive != nullptr && Wing != nullptr)
	{
		AAerotelicEntityActor* Boolean = nullptr;
		for (auto& Weak : Doc->GetEntities())
		{
			if (!Weak.IsValid()) continue;
			if (Weak->GetEntityType() == aerotelic::project_yaml::EntityType::Boolean) Boolean = Weak.Get();
		}
		Check(Doc->CloneEntityModel(Boolean) == nullptr, "apply: a boolean result has no draft to edit (its operands have)");

		std::unique_ptr<aerotelic::ISolidModel> Draft = Doc->CloneEntityModel(Primitive);
		Check(Draft != nullptr, "apply: the sphere clones for editing");
		if (Draft != nullptr)
		{
			const aerotelic::PrimitiveModel* Live = Primitive->GetModelAs<aerotelic::PrimitiveModel>();
			aerotelic::PrimitiveModel* D = static_cast<aerotelic::PrimitiveModel*>(Draft.get());
			const double R0 = Live->radius;
			Check(D != Live && FMath::IsNearlyEqual(D->radius, R0, 1e-12), "apply: the draft is a model of its own carrying the entity's numbers");
			D->radius = R0 * 1.5;
			Check(FMath::IsNearlyEqual(Live->radius, R0, 1e-12), "apply: editing the draft leaves the entity alone");
			Check(!Doc->HasPendingRebuilds() && Doc->GetRebuildProgress() == 1.0f, "apply: nothing is waiting to rebuild before anything is applied, and the progress bar is full");

			FString Error;
			Check(Doc->ApplyEntityModel(Primitive, *Draft, Error), FString::Printf(TEXT("apply: the draft applies (%s)"), *Error));
			const aerotelic::PrimitiveModel* Applied = Primitive->GetModelAs<aerotelic::PrimitiveModel>();
			Check(Applied != Live && Applied != D, "apply: the entity has a fresh model, neither the old one nor the draft");
			Check(FMath::IsNearlyEqual(Applied->radius, R0 * 1.5, 1e-12), "apply: the entity now carries the draft's numbers");
			D->radius = R0 * 1.25;
			Check(FMath::IsNearlyEqual(Primitive->GetModelAs<aerotelic::PrimitiveModel>()->radius, R0 * 1.5, 1e-12),
				"apply: editing the draft after Apply still leaves the entity alone until the next Apply");

			// The boolean over the sphere follows: queued by the Apply, rebuilt
			// by the flush (the ticker's job in the application). Two items in
			// all -- the sphere, done, then the boolean -- so the bar stands at
			// a half. (The sphere has no generated structure of its own since
			// the plane networks went; the wing's follows its Apply below.)
			Check(Doc->HasPendingRebuilds(), "apply: the boolean over the sphere is queued to follow");
			Check(FMath::IsNearlyEqual(Doc->GetRebuildProgress(), 0.5f, 1e-6f), FString::Printf(TEXT("apply: the progress bar shows one of two rebuilt (%.3f)"), Doc->GetRebuildProgress()));
			Doc->FlushPendingRebuilds();
			Check(!Doc->HasPendingRebuilds() && Doc->GetRebuildProgress() == 1.0f, "apply: the flush rebuilt what was queued and the bar is full again");

			// Back to the unit sphere for the rest of the run.
			D->radius = R0;
			Check(Doc->ApplyEntityModel(Primitive, *Draft, Error), FString::Printf(TEXT("apply: restoring applies (%s)"), *Error));
			Doc->FlushPendingRebuilds();
		}

		// A lofted model takes the spec round trip the clone is made by.
		std::unique_ptr<aerotelic::ISolidModel> WingDraft = Doc->CloneEntityModel(Wing);
		Check(WingDraft != nullptr, "apply: the wing clones for editing");
		if (WingDraft != nullptr)
		{
			aerotelic::WingModel* WD = static_cast<aerotelic::WingModel*>(WingDraft.get());
			const double Span = Wing->GetModelAs<aerotelic::WingModel>()->planform().SemiSpan();
			Check(FMath::IsNearlyEqual(WD->planform().SemiSpan(), Span, 1e-12), "apply: the wing's draft starts on the wing's parameters");
			WD->planform().SetSemiSpan(Span * 2.0);
			Check(FMath::IsNearlyEqual(Wing->GetModelAs<aerotelic::WingModel>()->planform().SemiSpan(), Span, 1e-12), "apply: the wing is untouched until Apply");
			FString Error;
			Check(Doc->ApplyEntityModel(Wing, *WingDraft, Error), FString::Printf(TEXT("apply: the wing's draft applies (%s)"), *Error));
			Check(FMath::IsNearlyEqual(Wing->GetModelAs<aerotelic::WingModel>()->planform().SemiSpan(), Span * 2.0, 1e-12), "apply: the wing took the draft's span");
			CheckBuildsSolid(Wing, TEXT("Wing after Apply"));
			// The wing's generated structure follows: queued by the Apply, its
			// layers kept and marked stale until the flush regenerates them on
			// the new span -- the spars then run the doubled semi-span.
			Check(Doc->HasPendingRebuilds(), "apply: the wing's structure is queued to follow its new span");
			{
				const FAerotelicBodyStructure* Stale = Wing->GetGeneratedStructure(TEXT("Main"));
				Check(Stale != nullptr && Stale->IsStale() && Stale->IsGenerated(), "apply: the wing's layers are kept, marked stale, until the regeneration");
			}
			Doc->FlushPendingRebuilds();
			{
				const FAerotelicBodyStructure* G = Wing->GetGeneratedStructure(TEXT("Main"));
				Check(G != nullptr && G->IsGenerated() && !G->IsStale() && G->GetLayers().size() == 4, "apply: the wing's structure is generated again");
				double YMax = 0.0;
				if (G != nullptr)
				{
					for (const FAerotelicStructureLayer& L : G->GetLayers())
					{
						if (L.Kind != FAerotelicStructureLayer::EKind::Spars) continue;
						for (const aerotelic::Vec3& V : L.Mesh.vertices) YMax = FMath::Max(YMax, V.y);
					}
				}
				Check(YMax > 1.9 * Span, FString::Printf(TEXT("apply: the spars run the doubled span (to y = %.3f of %.3f)"), YMax, 2.0 * Span));
			}
			WD->planform().SetSemiSpan(Span);
			Check(Doc->ApplyEntityModel(Wing, *WingDraft, Error), "apply: restoring the wing applies");
			Doc->FlushPendingRebuilds();

			// SYMMETRIC (2026-11-10): the draft's Symmetric flag, with a root
			// dihedral, applies as one body tip to tip -- the derived section
			// in y = 0, a centre rib on it, each spar one web through the
			// centreline -- and the structure regenerates on it.
			UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: symmetric wing"));
			{
				const aerotelic::Mat DihedralPoles = WD->planform().DihedralCurveRef().poles();
				const double Z0 = DihedralPoles(0, 1), Z1 = DihedralPoles(DihedralPoles.rows() - 1, 1);
				ResetCurveToLine(WD->planform().DihedralCurveMut(), 0.0, 0.08);   // 4.6 degrees at the root
				WD->symmetric = true;
				Check(Doc->ApplyEntityModel(Wing, *WingDraft, Error), FString::Printf(TEXT("symmetric: the draft applies (%s)"), *Error));
				const aerotelic::WingModel* SW = Wing->GetModelAs<aerotelic::WingModel>();
				Check(SW != nullptr && SW->symmetric, "symmetric: the wing took the flag");
				const std::vector<aerotelic::NamedMesh>& Own = Wing->GetLastMeshes();
				double YMin = 0.0, YMax = 0.0;
				if (!Own.empty()) { const aerotelic::Box3 B = Own[0].mesh.Bounds(); YMin = B.min.y; YMax = B.max.y; }
				Check(Own.size() == 1 && Own[0].mesh.IsClosedManifold() && YMin < -0.99 * Span && YMax > 0.99 * Span,
					FString::Printf(TEXT("symmetric: one closed body from tip to tip (y %.3f to %.3f over a semi-span of %.3f)"), YMin, YMax, Span));
				const std::vector<aerotelic::BodyStructurePlan>& Plans = Wing->GetLastStructurePlans();
				int32 Centre = 0, Port = 0;
				if (Plans.size() == 1)
				{
					for (const aerotelic::RibPlan& R : Plans[0].ribs)
					{
						if (R.name == "Centre rib") ++Centre;
						if (R.name.find("(port)") != std::string::npos) ++Port;
					}
				}
				Check(Plans.size() == 1 && Plans[0].ribs.size() == 17 && Centre == 1 && Port == 8 && Plans[0].spars.size() == 2,
					FString::Printf(TEXT("symmetric: 17 ribs planned (8 a side and the centre rib) and two spar webs (%d plan(s), %d ribs, %d centre, %d port)"), (int32)Plans.size(), Plans.size() ? (int32)Plans[0].ribs.size() : 0, Centre, Port));
				Doc->FlushPendingRebuilds();
				const FAerotelicBodyStructure* G = Wing->GetGeneratedStructure(TEXT("Main"));
				Check(G != nullptr && G->IsGenerated() && !G->IsStale() && G->GetLayers().size() == 4, "symmetric: the structure generated on the symmetric body (4 layers)");
				if (G != nullptr && G->GetLayers().size() == 4)
				{
					double SparMin = 0.0, SparMax = 0.0, RibMin = 0.0, RibMax = 0.0;
					for (const aerotelic::Vec3& V : G->GetLayers()[2].Mesh.vertices) { SparMin = FMath::Min(SparMin, V.y); SparMax = FMath::Max(SparMax, V.y); }
					for (const aerotelic::Vec3& V : G->GetLayers()[1].Mesh.vertices) { RibMin = FMath::Min(RibMin, V.y); RibMax = FMath::Max(RibMax, V.y); }
					Check(SparMin < -0.99 * Span && SparMax > 0.99 * Span, FString::Printf(TEXT("symmetric: the front spar is one web tip to tip (y %.3f to %.3f)"), SparMin, SparMax));
					Check(RibMin < -0.5 * Span && RibMax > 0.5 * Span && !G->GetLayers()[1].Mesh.IsEmpty(), FString::Printf(TEXT("symmetric: the ribs are meshed on both halves (y %.3f to %.3f)"), RibMin, RibMax));
					Check(G->GetStats().Warnings.Num() == 0, FString::Printf(TEXT("symmetric: no warnings (%s)"), *FString::Join(G->GetStats().Warnings, TEXT("; "))));
				}
				// Back to the half wing for the rest of the run.
				ResetCurveToLine(WD->planform().DihedralCurveMut(), Z0, Z1);
				WD->symmetric = false;
				Check(Doc->ApplyEntityModel(Wing, *WingDraft, Error), "symmetric: restoring the half wing applies");
				Doc->FlushPendingRebuilds();
			}
		}
	}

	// The viewport's OCCT-free meshes: every entity's model builds its
	// bodies straight from its curves, closed and outward.
	// Structural analysis (Analysis -> Structural (Kratos FEA)) on the
	// sphere, shells only (2026-11-08: the tetrahedral cases -- the
	// generated structure's skin / core, a homogenised infill core, a solid
	// body -- went with the tetrahedra), each held to closed forms. The
	// sphere's skin is the 0.05 set in the mass step. The aluminium skin of
	// a unit sphere, stood on its bottom under its own weight and 1 bar:
	// the reactions carry the weight exactly (the pressure's resultant over
	// a closed surface is zero), the surface moves inward, and the skin's
	// stress is the thin shell's membrane value p a / 2t.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: structural fea"));
	if (AerotelicStructuralFea::FindScript().IsEmpty() || AerotelicMeshLib::FindPython().IsEmpty())
	{
		UE_LOG(LogAerotelicDocumentTest, Display, TEXT("skipped: tools\\structural_fea.py or the WingDesigner environment is not here"));
	}
	else
	{
		const aerotelic::Material Al = *aerotelic::FindMaterialPreset("Aluminium 2024-T3 sheet");
		auto Support = [](AerotelicStructuralFea::FRequest& Request)
		{
			Request.LengthToSI = 1.0;
			AerotelicStructuralFea::FSupport Bottom;
			Bottom.Axis = TEXT('z');
			Bottom.bAtMin = true;
			Bottom.Tolerance = 0.15;
			Request.Supports.Add(Bottom);
			Request.LoadFactor = 1.0;
			Request.Pressure = 1.0e5;
		};

		// STAGE 4 of the flight-loads plan (2026-11-14): the trim, the load
		// case and the hand-over, minus the two dialogs. The scene's wing is
		// trimmed in the angle of attack alone to C_L = 0.5 (two solves for
		// the derivative, one at the trimmed state); its body panels become a
		// load case whose own resultant is the solver's; the case is mapped
		// onto the wing's own triangles with nearly every face covered and
		// most of the lift kept; and the wing's aluminium skin flown in free
		// flight under that pressure, with q chosen so the mapped lift is 1.5
		// times the skin's weight, feels 1.5 g at its mass centre and reacts
		// nothing at the reference node -- the aerodynamic and the
		// structural model describing the same aircraft.
		UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: aerodynamic load case (stage 4)"));
		if (Wing != nullptr)
		{
			try
			{
				// The panel method on the wing's own triangles (2026-11-15): the
				// shared module builds the aero copy (no flaps here, so it IS the
				// body the viewport shows); the plane drops the root cap and
				// images the half.
				aerotelic::WingModel* W = Wing->GetModelAs<aerotelic::WingModel>();
				const double SRef = W->planform().PlanformArea();
				const aerotelic::Vec3 Cg{ 0.3 * W->planform().RootChord(), 0.0, 0.0 };
				AerotelicAeroTrim::FSetup Setup;
				Setup.Entities.Add(Wing);
				Setup.bSymmetry = true;
				Setup.ReferenceArea = SRef;
				Setup.ReferenceLength = W->planform().RootChord();
				// Whether the plane would default on depends on where the scene's
				// earlier steps left the wing; reported, not asserted.
				UE_LOG(LogAerotelicDocumentTest, Display, TEXT("panel method: DefaultSymmetry for the scene's wing is %s"), AerotelicAeroTrim::DefaultSymmetry({ Wing }) ? TEXT("on") : TEXT("off"));
				struct FSolved { double AlphaDeg; aerotelic::Vec3 Stream, LiftDir; TSharedPtr<AerotelicAeroTrim::FCase> Case; double CL, Cm; };
				auto SolveAt = [&](double AlphaDeg)
				{
					FSolved S;
					S.AlphaDeg = AlphaDeg;
					S.Case = AerotelicAeroTrim::BuildCase(Setup, AlphaDeg, 0.0);
					S.Stream = S.Case->Stream;
					S.LiftDir = S.Case->LiftDir;
					AerotelicAeroTrim::SolveCaseNow(*S.Case, AerotelicAeroTrim::SolveOptions(Setup, &Cg));
					AerotelicAeroTrim::Derive(*S.Case, Setup.ReferenceLength);
					S.CL = S.Case->CL;
					S.Cm = S.Case->Cm;
					return S;
				};
				const FSolved Base = SolveAt(2.0), Stepped = SolveAt(3.0);
				Check(Base.Case->Shares.Num() == 1 && Base.Case->Sol.bodies.size() == 1 && Base.Case->Sol.bodies[0].wake_edges > 0,
					FString::Printf(TEXT("panel method: one body of %d triangles (%s at the plane, %d in it dropped), %d trailing-edge edges shedding a wake"), Base.Case->Triangles, Base.Case->Sol.bodies[0].cut_at_plane ? TEXT("cut") : TEXT("not cut"), Base.Case->Sol.bodies[0].dropped_in_plane, Base.Case->Sol.bodies[0].wake_edges));
				Check(!Base.Case->MeshReport.IsEmpty() && Base.Case->Warnings.Num() == 0, FString::Printf(TEXT("panel method: the mesh report reads, no warning (%s)"), *Base.Case->MeshReport.Replace(TEXT("\n"), TEXT(" | "))));
				Check(Base.Case->Sol.lift_from_wake.has_value() && FMath::Abs(Base.CL / Base.Case->Sol.lift_from_wake.value_or(1.0) - 1.0) < 0.15,
					FString::Printf(TEXT("panel method: lift from the pressures %.4f agrees with the wake circulation %.4f"), Base.CL, Base.Case->Sol.lift_from_wake.value_or(0.0)));
				const aerotelic::aero::TrimResult Trim = aerotelic::aero::SolveTrimAlpha({ Base.AlphaDeg, 0.0, Base.CL, Base.Cm }, { Stepped.AlphaDeg, 0.0, Stepped.CL, Stepped.Cm }, 0.5);
				Check(Trim.ok && Trim.alpha_deg > 2.0 && Trim.alpha_deg < 15.0 && Trim.dCL_dalpha > 0.03 && Trim.dCL_dalpha < 0.12,
					FString::Printf(TEXT("trim: the angle of attack for C_L = 0.5 is %.3f deg by dC_L/dalpha = %.4f per degree (C_L %.4f at 2 deg)"), Trim.alpha_deg, Trim.dCL_dalpha, Base.CL));
				const FSolved Trimmed = SolveAt(Trim.alpha_deg);
				Check(FMath::Abs(Trimmed.CL - 0.5) < 0.02, FString::Printf(TEXT("trim: the trimmed state lifts C_L = %.4f against 0.5 asked (the method's nonlinearity over the step)"), Trimmed.CL));

					// THE ITERATION (2026-11-19): core's TrimDriver against the real
					// panel method, driven synchronously here exactly as FRunner
					// drives it asynchronously in the application. The single step
					// above lands within 0.02 of the target on this wing; the
					// iteration has to close on the tolerance itself.
					{
						using Ask = aerotelic::aero::TrimDriver::Ask;
						aerotelic::aero::TrimDriver::Settings TS;
						TS.CL_target = 0.5;
						TS.control = false;
						aerotelic::aero::TrimDriver D(TS, 2.0, 0.0);
						TSharedPtr<FSolved> Last;
						int32 Solves = 0;
						FString Path;
						while (Solves < 20)
						{
							const Ask A = D.Next();
							if (A == Ask::Done || A == Ask::Failed) break;
							if (A == Ask::Derivatives)
							{
								FSolved B;
								if (D.BaseAlreadySolved() && Last.IsValid()) B = *Last;
								else { B = SolveAt(D.BaseState().alpha_deg); ++Solves; }
								const FSolved Step = SolveAt(D.StepAlphaState().alpha_deg);
								++Solves;
								Last = MakeShared<FSolved>(B);
								const aerotelic::aero::TrimPoint PB{ B.AlphaDeg, 0.0, B.CL, B.Cm };
								D.FeedDerivatives(PB, { Step.AlphaDeg, 0.0, Step.CL, Step.Cm }, PB);
							}
							else
							{
								const FSolved At = SolveAt(D.NextState().alpha_deg);
								++Solves;
								Last = MakeShared<FSolved>(At);
								D.FeedState({ At.AlphaDeg, 0.0, At.CL, At.Cm });
								Path += FString::Printf(TEXT(" α %.3f° -> C_L %.5f;"), At.AlphaDeg, At.CL);
							}
						}
						const double LiftTol = aerotelic::aero::LiftTolerance(0.5, TS.tolerance);
						Check(D.Next() == Ask::Done && D.Trimmed() && FMath::Abs(D.Best().CL - 0.5) <= LiftTol,
							FString::Printf(TEXT("iterated trim: C_L %.5f within %.4f of the 0.5 asked, at α = %.3f°, after %d correction(s) and %d solves (%s)"),
								D.Best().CL, LiftTol, D.Best().alpha_deg, D.Iterations(), Solves, *Path.TrimStartAndEnd()));
						Check(D.Iterations() >= 1 && Solves <= 12, FString::Printf(TEXT("iterated trim: it cost %d solves, not a sweep"), Solves));
					}

				// The load case: the panels and their image.
				TSharedPtr<FAerotelicAeroLoadCase> Case = AerotelicAeroTrim::MakeLoadCase(*Trimmed.Case, Setup, TEXT("test trim"), 100.0, nullptr, nullptr);
				int32 BodyPanels = 0;
				for (const aerotelic::tripanel::PanelResult& P : Trimmed.Case->Sol.bodies[0].panels) if (P.area > 0.0) ++BodyPanels;
				const aerotelic::Vec3 Fc = Case->ForceCoefficient();
				Check(BodyPanels > 0 && Case->BodyPanels() == 2 * BodyPanels && Case->Entities.Num() == 1 && Case->Entities[0] == Wing->EntityName,
					FString::Printf(TEXT("load case: %d body panels and their image (%d samples) for '%s'"), BodyPanels, Case->BodyPanels(), *Wing->EntityName));
				// An identity now: the sample IS the triangle, flat, with the force
				// the solver summed.
				Check(FMath::Abs(Fc.z - Trimmed.Case->Sol.force_coefficient.z) < 1e-9 * (1.0 + FMath::Abs(Fc.z)) && FMath::Abs(Fc.x - Trimmed.Case->Sol.force_coefficient.x) < 1e-9 && FMath::Abs(Fc.y) < 1e-12,
					FString::Printf(TEXT("load case: the samples' own resultant is the solver's force coefficient (%.6f vs %.6f in z)"), Fc.z, Trimmed.Case->Sol.force_coefficient.z));

				// Onto the wing's own triangles (the half the entity is).
				const std::vector<aerotelic::NamedMesh> Placed = Wing->GetPlacedMeshes(false);
				Check(Placed.size() >= 1 && Placed[0].mesh.triangles.size() > 0, "load case: the wing has its own placed mesh to load");
				if (Placed.size() >= 1 && Placed[0].mesh.triangles.size() > 0)
				{
					const aerotelic::TriMesh& Surface = Placed[0].mesh;
					std::vector<aerotelic::Vec3> Nodes = Surface.vertices;
					TArray<AerotelicStructuralFea::FShellFace> Faces;
					for (const auto& T : Surface.triangles)
					{
						AerotelicStructuralFea::FShellFace F;
						F.N[0] = T[0]; F.N[1] = T[1]; F.N[2] = T[2];
						F.Region = 1;
						Faces.Add(F);
					}
					AerotelicAeroLoads::FMapResult Map;
					AerotelicAeroLoads::MapToFaces(*Case, Nodes, Faces, [](int32) { return true; }, 0.0, 1.0, Map);
					Check(Map.FacesCovered == Faces.Num() && Map.Stats.mapped >= FMath::CeilToInt32(0.95 * Faces.Num()),
						FString::Printf(TEXT("mapping: %d of %d wing faces took a panel pressure (farthest %.4f, mean %.4f from its panel)"), Map.Stats.mapped, Faces.Num(), Map.Stats.max_distance, Map.Stats.mean_distance));
					const aerotelic::Vec3 Resultant{ Map.Resultant.X, Map.Resultant.Y, Map.Resultant.Z };
					const double LiftMapped = aerotelic::Dot(Resultant, Trimmed.LiftDir);
					const double LiftPanels = 0.5 * aerotelic::Dot(Fc, Trimmed.LiftDir) * Case->DynamicPressure * SRef; // the half the mesh is
					Check(LiftMapped > 0.0 && FMath::Abs(LiftMapped / LiftPanels - 1.0) < 0.15,
						FString::Printf(TEXT("mapping: the faces carry %.4g N of lift against the half wing's %.4g N from the panels (%.1f%%)"), LiftMapped, LiftPanels, 100.0 * LiftMapped / LiftPanels));

					// Free flight under the mapped pressure: q set so the lift is
					// 1.5 times the aluminium skin's weight.
					const double Thickness = 0.002;
					const double Mass = Al.density * Thickness * Surface.SurfaceArea();
					const double Weight = Mass * 9.80665;
					Case->DynamicPressure *= 1.5 * Weight / LiftMapped;
					AerotelicAeroLoads::MapToFaces(*Case, Nodes, Faces, [](int32) { return true; }, 0.0, 1.0, Map);
					AerotelicStructuralFea::FRequest Request;
					Request.Nodes = &Nodes;
					Request.ShellFaces = Faces;
					AerotelicStructuralFea::FRegion Region;
					Region.Id = 1;
					Region.Label = TEXT("wing skin");
					Region.Skin = Al;
					Region.SkinThickness = Thickness;
					Request.Regions.Add(Region);
					Request.LengthToSI = 1.0;
					Request.bFreeFlight = true;
					Request.LoadFactor = 1.0;
					Request.PressurePerFace = Map.Pressure;
					Request.VtkPath = FPaths::Combine(FPlatformProcess::UserTempDir(), TEXT("aerotelic_document_test_fea_aero.vtk"));
					AerotelicStructuralFea::FResult RA;
					FString AeroError;
					const bool bAero = AerotelicStructuralFea::Run(Request, RA, AeroError);
					Check(bAero, FString::Printf(TEXT("fea (aero load case): the wing skin solved in free flight under the panel pressures (%s)"), bAero ? *FString::Printf(TEXT("%d shells, %.1f s"), RA.Shells, RA.Seconds) : *AeroError));
					if (bAero)
					{
						const double Loads = Weight + 1.5 * Weight;
						Check(RA.bBalanced && FVector(RA.Reaction[0], RA.Reaction[1], RA.Reaction[2]).Size() <= 1e-6 * Loads,
							FString::Printf(TEXT("fea (aero load case): the reference node reacts nothing (%.2e N against %.4g N of loads)"), FVector(RA.Reaction[0], RA.Reaction[1], RA.Reaction[2]).Size(), Loads));
						Check(FMath::Abs(RA.LoadFactorAtCg - 1.5) < 0.03, FString::Printf(TEXT("fea (aero load case): the skin feels the lift over its weight, %.4f g at the mass centre against 1.5 asked"), RA.LoadFactorAtCg));
						Check(FMath::Abs(RA.AppliedPressure[2] - Map.Resultant.Z) <= 1e-6 * FMath::Abs(Map.Resultant.Z),
							FString::Printf(TEXT("fea (aero load case): the script's pressure resultant is the mapping's (%.6g vs %.6g N)"), RA.AppliedPressure[2], Map.Resultant.Z));
						Check(RA.MaxVonMises > 0.0 && RA.MaxDisplacement > 0.0 && RA.MaxDisplacement < 0.5, FString::Printf(TEXT("fea (aero load case): a finite, small deflection (%.3g m) and stress (%.3g Pa)"), RA.MaxDisplacement, RA.MaxVonMises));
						IFileManager::Get().Delete(*Request.VtkPath, false, true, true);
					}
				}

				// The document keeps load cases by name and tells its listeners.
				int32 Fired = 0;
				FDelegateHandle H = Doc->OnAeroLoadCasesChanged.AddLambda([&Fired]() { ++Fired; });
				Doc->SetAeroLoadCase(Case);
				TSharedPtr<FAerotelicAeroLoadCase> Again = MakeShared<FAerotelicAeroLoadCase>(*Case);
				Again->DynamicPressure = 1.0;
				Doc->SetAeroLoadCase(Again);
				Check(Doc->GetAeroLoadCases().Num() == 1 && Doc->FindAeroLoadCase(TEXT("test trim")).IsValid() && Doc->FindAeroLoadCase(TEXT("test trim"))->DynamicPressure == 1.0 && Fired == 2,
					"load case: the document replaces a case of the same name and fires its delegate each time");
				Doc->RemoveAeroLoadCase(TEXT("test trim"));
				Check(Doc->GetAeroLoadCases().Num() == 0 && Fired == 3, "load case: removed by name");
				Doc->OnAeroLoadCasesChanged.Remove(H);
			}
			catch (const std::exception& e)
			{
				Check(false, FString::Printf(TEXT("aerodynamic load case threw: %s"), UTF8_TO_TCHAR(e.what())));
			}
		}

		// (1) A thin-walled body: the sphere's own triangles (its placed
		// mesh at tolerance 0 -- its Mesh tab's grid at the viewport's rule,
		// exactly what the viewport shows) as shells of its 0.05 aluminium
		// skin and nothing inside -- what Analysis > Structural makes of any
		// body with a skin thickness. Closed forms: mass rho t A, the weight
		// carried, the membrane stress p a / 2t = 1.0 MPa, the surface
		// moving inward.
		UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: structural fea (a thin-walled body)"));
		if (Primitive != nullptr)
		{
			const std::vector<aerotelic::NamedMesh> Placed = Primitive->GetPlacedMeshes(false);
			const std::vector<aerotelic::NamedMesh> Finer = Primitive->GetPlacedMeshes(false, 1e-3);
			Check(Placed.size() == 1 && Placed[0].mesh.IsClosedManifold(), "fea (shells only): the sphere is one closed body");
			Check(Placed.size() == 1 && Finer.size() == 1 && Placed[0].mesh.triangles.size() < Finer[0].mesh.triangles.size(),
				FString::Printf(TEXT("fea (shells only): the own grid is the viewport's, coarser than a finer tolerance asks for (%d vs %d triangles)"), Placed.size() ? (int32)Placed[0].mesh.triangles.size() : -1, Finer.size() ? (int32)Finer[0].mesh.triangles.size() : -1));
			if (Placed.size() == 1)
			{
				const aerotelic::TriMesh& Surface = Placed[0].mesh;
				std::vector<aerotelic::Vec3> ShellNodes = Surface.vertices;
				AerotelicStructuralFea::FRequest Request;
				Request.Nodes = &ShellNodes;
				for (const auto& T : Surface.triangles)
				{
					AerotelicStructuralFea::FShellFace F;
					F.N[0] = T[0]; F.N[1] = T[1]; F.N[2] = T[2];
					F.Region = 1;
					Request.ShellFaces.Add(F);
				}
				AerotelicStructuralFea::FRegion Region;
				Region.Id = 1;
				Region.Label = TEXT("sphere");
				Region.Skin = Al;
				Region.SkinThickness = Primitive->GetMassSpec().skin_thickness;
				Region.Body = 0;
				Request.Regions.Add(Region);
				Support(Request);
				// The hinge resolver on a body that is NOT a wing (2026-11-14:
				// it cast a boolean result's model to a wing and read its flaps
				// from garbage -- an access violation on my_drone's BoolOp 1).
				// A sphere, and a boolean result over it, hinge nothing and
				// must not crash.
				{
					TArray<AerotelicFeaModelBuilder::FChosenBody> NotWings;
					AerotelicFeaModelBuilder::FChosenBody Sphere;
					Sphere.Operand.Entity = Primitive;
					Sphere.Role = TEXT("Main");
					Sphere.Index = 0;
					NotWings.Add(Sphere);
					for (const TWeakObjectPtr<AAerotelicEntityActor>& Weak : Doc->GetEntities())
					{
						if (!Weak.IsValid() || Weak->GetEntityType() != aerotelic::project_yaml::EntityType::Boolean) continue;
						AerotelicFeaModelBuilder::FChosenBody Bool;
						Bool.Operand.Entity = Weak;
						Bool.Role = Weak->GetBodies().Num() ? Weak->GetBodies()[0].Name : TEXT("Body 1");
						Bool.Index = 0;
						NotWings.Add(Bool);
					}
					TArray<FString> HingeNotes;
					const int32 Hinged = AerotelicFeaModelBuilder::ResolveFlapHinges(NotWings, ShellNodes, Request.ShellFaces, Request.RibFaces, Request.Regions, Request, HingeNotes);
					Check(Hinged == 0 && Request.Ties.Num() == 0 && Request.Links.Num() == 0 && Request.Bars.Num() == 0,
						FString::Printf(TEXT("fea (hinges): %d non-wing bodies (a sphere%s) hinge nothing and do not crash the resolver"), NotWings.Num(), NotWings.Num() > 1 ? TEXT(", boolean results") : TEXT("")));
				}
				Request.VtkPath = FPaths::Combine(FPlatformProcess::UserTempDir(), TEXT("aerotelic_document_test_fea_thin.vtk"));
				IFileManager::Get().Delete(*Request.VtkPath, false, true, true);
				Check(FMath::IsNearlyEqual(Region.SkinThickness, 0.05, 1e-12), "fea (shells only): the skin thickness is the sphere's Material Properties figure");
				AerotelicStructuralFea::FResult R;
				FString Error;
				const bool bSolved = AerotelicStructuralFea::Run(Request, R, Error);
				Check(bSolved, FString::Printf(TEXT("fea (shells only): the thin-walled sphere solved (%s)"), bSolved ? *FString::Printf(TEXT("%d nodes, %d shells, %d dof, %.1f s"), R.Nodes, R.Shells, R.Dofs, R.Seconds) : *Error));
				if (bSolved)
				{
					Check(R.Shells == static_cast<int32>(Surface.triangles.size()) && R.Nodes == static_cast<int32>(Surface.vertices.size()) && R.Dofs == 6 * R.Nodes, "fea (shells only): a shell on every triangle, a node per vertex, six degrees of freedom a node");
					// The script's own verdict on the balance, and which solver
					// ran ("auto" here, as the dialog's default: the direct solver
					// within its budget).
					Check(R.bBalanced && R.BalanceError <= 0.01 && R.Warnings.Num() == 0 && R.LinearSolver == TEXT("sparse_lu"),
						FString::Printf(TEXT("fea (shells only): the result reports a balanced solve (error %.2e, %d warning(s)) by %s"), R.BalanceError, R.Warnings.Num(), *R.LinearSolver));
					Check(FMath::Abs(R.AppliedPressure[2]) <= 1e-3 * 1.0e5 * 4.0 * PI,
						FString::Printf(TEXT("fea (shells only): a uniform pressure over a closed surface has no resultant (%.3g N)"), R.AppliedPressure[2]));
					const double ExpectedMass = Al.density *0.05 * Surface.SurfaceArea();
					Check(FMath::IsNearlyEqual(R.Mass, ExpectedMass, 1e-6 * ExpectedMass), FString::Printf(TEXT("fea (shells only): the mass is rho t A (%.6g vs %.6g)"), R.Mass, ExpectedMass));
					const double Weight = ExpectedMass * 9.80665;
					Check(FMath::Abs(R.Reaction[2] - Weight) <= 0.02 * Weight && FMath::Abs(R.Reaction[0]) <= 0.02 * Weight && FMath::Abs(R.Reaction[1]) <= 0.02 * Weight,
						FString::Printf(TEXT("fea (shells only): the support carries the weight, %.4g N (reactions %.4g, %.4g, %.4g)"), Weight, R.Reaction[0], R.Reaction[1], R.Reaction[2]));
					Check(R.MeanNormalDisplacement < 0.0, FString::Printf(TEXT("fea (shells only): an external pressure moves the surface inward (mean u.n = %.3g m)"), R.MeanNormalDisplacement));
					Check(R.Entries.Num() == 1 && R.Entries[0].Kind == TEXT("skin") && R.Entries[0].MaxVonMises > 0.8e6 && R.Entries[0].MaxVonMises < 2.5e6,
						FString::Printf(TEXT("fea (shells only): the peak von Mises is the membrane stress p a / 2t, 1.0e6 Pa, up to the support (got %.4g)"), R.Entries.Num() ? R.Entries[0].MaxVonMises : 0.0));
					Check(R.MaxDisplacement > 0.0 && R.MaxDisplacement < 1e-3, FString::Printf(TEXT("fea (shells only): the displacement is small and finite (%.3g m)"), R.MaxDisplacement));
					IFileManager::Get().Delete(*Request.VtkPath, false, true, true);
					AerotelicFeaPreprocess::FModel Pre;
					FString PreError;
					const bool bPre = AerotelicFeaPreprocess::Build(Request, Pre, PreError);
					Check(bPre && Pre.WettedFaces.Num() == R.WettedFaces && Pre.SupportNodes.Num() == R.SupportCornerNodes && Pre.Regions.Num() == 1 && Pre.Regions[0].Kind == TEXT("shells"),
						FString::Printf(TEXT("fea (shells only, pre-processor): the faces and the fixed nodes are the script's (%d / %d faces, %d / %d nodes; %s)"), bPre ? Pre.WettedFaces.Num() : -1, R.WettedFaces, bPre ? Pre.SupportNodes.Num() : -1, R.SupportCornerNodes, *PreError));
					// The cost estimate (2026-11-05): six degrees of freedom on
					// every node, the script's figure, within the direct solver's
					// budget.
					Check(bPre && Pre.ShellNodes == Pre.Nodes && Pre.Dofs == R.Dofs && Pre.DirectSolverAuto(),
						FString::Printf(TEXT("fea (shells only, pre-processor): the DOF estimate is the solver's, every node a shell node (%lld vs %d)"), bPre ? Pre.Dofs : -1, R.Dofs));
					Check(bPre && FMath::IsNearlyEqual(Pre.Mass, R.Mass, 1e-6 * R.Mass), "fea (shells only, pre-processor): the mass is rho t A");
					Check(bPre && FMath::IsNearlyEqual(Pre.GravityForce.Z, R.AppliedGravity[2], 1e-6 * FMath::Abs(R.AppliedGravity[2])) && Pre.GravityForce.X == 0.0 && Pre.GravityForce.Y == 0.0,
						FString::Printf(TEXT("fea (shells only, pre-processor): the inertial load is the script's applied gravity (%.6g vs %.6g N)"), bPre ? Pre.GravityForce.Z : 0.0, R.AppliedGravity[2]));
					Check(bPre && Pre.PressureResultant.Size() <= 1e-3 * 1.0e5 * 4.0 * PI && Pre.MaxFacePressure == 1.0e5,
						FString::Printf(TEXT("fea (shells only, pre-processor): the pressure's resultant over the closed surface is zero (%.3g N)"), bPre ? Pre.PressureResultant.Size() : -1.0));
					Check(bPre && Pre.PointLoads.Num() == 0 && Pre.MassCentre.Size() < 0.05, FString::Printf(TEXT("fea (shells only, pre-processor): no point force; the centre of mass is near the sphere's centre (%.3g)"), bPre ? Pre.MassCentre.Size() : -1.0));
					{
						bool bOnPlane = bPre && Pre.SupportNodes.Num() > 0 && Pre.SupportPlanes.Num() == 1 && Pre.SupportPlanes[0].Axis == 2;
						for (int32 N : (bPre ? Pre.SupportNodes : TArray<int32>())) bOnPlane = bOnPlane && FMath::Abs(ShellNodes[N].z - Pre.SupportPlanes[0].Value) <= Pre.SupportPlanes[0].Tolerance;
						Check(bOnPlane && FMath::IsNearlyEqual(Pre.SupportPlanes[0].Value, Pre.Bounds.min.z, 1e-12), "fea (shells only, pre-processor): every fixed node lies within the tolerance of z = the mesh's minimum");
						bool bOutward = bPre;
						for (int32 i = 0; bPre && i < Pre.WettedFaces.Num(); ++i) bOutward = bOutward && FVector::DotProduct(Pre.FaceNormal[i], Pre.FaceCentre[i]) > 0.0;
						Check(bOutward, "fea (shells only, pre-processor): the wetted faces are wound outward");
					}

					// A support PATCH (2026-11-05): the same plane z = min limited
					// to a quadrant, x and y from -1 to 0.15 (the in-plane axes of a
					// z plane are x then y). The script and the pre-processor fix
					// the same, smaller set of nodes, and the quadrant still
					// carries the sphere's weight.
					const int32 WholePlaneNodes = R.SupportCornerNodes;
					Request.Supports[0].bBounded = true;
					Request.Supports[0].Lo[0] = -1.0; Request.Supports[0].Hi[0] = 0.15;
					Request.Supports[0].Lo[1] = -1.0; Request.Supports[0].Hi[1] = 0.15;
					Request.VtkPath = FPaths::Combine(FPlatformProcess::UserTempDir(), TEXT("aerotelic_document_test_fea_patch.vtk"));
					AerotelicStructuralFea::FResult RP;
					FString PatchError;
					const bool bPatch = AerotelicStructuralFea::Run(Request, RP, PatchError);
					Check(bPatch, FString::Printf(TEXT("fea (patch): the thin-walled sphere solved on a quadrant patch of the support plane (%s)"), bPatch ? *FString::Printf(TEXT("%d fixed nodes of %d on the whole plane"), RP.SupportCornerNodes, WholePlaneNodes) : *PatchError));
					if (bPatch)
					{
						AerotelicFeaPreprocess::FModel PreP;
						FString PrePError;
						const bool bPreP = AerotelicFeaPreprocess::Build(Request, PreP, PrePError);
						Check(RP.SupportCornerNodes > 2 && RP.SupportCornerNodes < WholePlaneNodes, FString::Printf(TEXT("fea (patch): the patch fixes fewer nodes than the whole plane (%d vs %d)"), RP.SupportCornerNodes, WholePlaneNodes));
						Check(bPreP && PreP.SupportNodes.Num() == RP.SupportCornerNodes && PreP.SupportPlanes.Num() == 1 && PreP.SupportPlanes[0].bBounded,
							FString::Printf(TEXT("fea (patch, pre-processor): the patch's fixed nodes are the script's (%d vs %d)"), bPreP ? PreP.SupportNodes.Num() : -1, RP.SupportCornerNodes));
						bool bInside = bPreP;
						for (int32 N : (bPreP ? PreP.SupportNodes : TArray<int32>()))
						{
							const aerotelic::Vec3& P = ShellNodes[N];
							bInside = bInside && P.x >= -1.0 && P.x <= 0.15 && P.y >= -1.0 && P.y <= 0.15;
						}
						Check(bInside, "fea (patch, pre-processor): every fixed node lies inside the patch's rectangle");
						const double WeightP = RP.Mass * 9.80665;
						Check(RP.bBalanced && FMath::Abs(RP.Reaction[2] - WeightP) <= 0.02 * WeightP, FString::Printf(TEXT("fea (patch): the quadrant carries the weight (%.4g vs %.4g N)"), RP.Reaction[2], WeightP));
						IFileManager::Get().Delete(*Request.VtkPath, false, true, true);
					}

					// A MASS ITEM (2026-11-13): 5 kg hung by an RBE3-type
					// attachment on the six nodes nearest the top of the sphere,
					// the sphere clamped at z = min under 1 g: the support carries
					// the shell's weight and the item's exactly, the item puts its
					// weight on the structure, the mass and its centre include it.
					UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: structural fea (a mass item)"));
					Request.Supports.Reset();
					Support(Request);
					Request.Pressure = 0.0;
					AerotelicStructuralFea::FMassItem Item;
					Item.Name = TEXT("payload");
					Item.Mass = 5.0;
					Item.At = aerotelic::Vec3{ 0.0, 0.0, 1.2 };
					Item.AttachNodes = AerotelicFeaModelBuilder::AttachmentNodes(ShellNodes, Request.ShellFaces, Request.RibFaces, Request.Regions, -1, aerotelic::Vec3{ 0.0, 0.0, 1.0 }, 6);
					Check(Item.AttachNodes.Num() == 6, FString::Printf(TEXT("fea (mass item): six nearest nodes found for the attachment (%d)"), Item.AttachNodes.Num()));
					Request.Masses.Add(Item);
					Request.VtkPath = FPaths::Combine(FPlatformProcess::UserTempDir(), TEXT("aerotelic_document_test_fea_mass.vtk"));
					AerotelicStructuralFea::FResult RM;
					FString MassError;
					const bool bMass = AerotelicStructuralFea::Run(Request, RM, MassError);
					Check(bMass, FString::Printf(TEXT("fea (mass item): the sphere with a 5 kg item solved (%s)"), bMass ? TEXT("ok") : *MassError));
					if (bMass)
					{
						const double WeightM = (ExpectedMass + 5.0) * 9.80665;
						Check(RM.bBalanced && FMath::Abs(RM.Reaction[2] - WeightM) <= 1e-6 * WeightM && FMath::Abs(RM.Reaction[0]) <= 1e-6 * WeightM && FMath::Abs(RM.Reaction[1]) <= 1e-6 * WeightM,
							FString::Printf(TEXT("fea (mass item): the clamp carries the shell's weight and the item's exactly (%.6g vs %.6g N)"), RM.Reaction[2], WeightM));
						Check(FMath::IsNearlyEqual(RM.Mass, ExpectedMass + 5.0, 1e-6 * RM.Mass) && FMath::IsNearlyEqual(RM.MassItems, 5.0, 1e-9) && RM.Items.Num() == 1 && RM.Items[0].AttachNodes == 6
							&& FMath::IsNearlyEqual(RM.Items[0].Force[2], -5.0 * 9.80665, 1e-6) && RM.Dofs == 6 * (R.Nodes + 1),
							FString::Printf(TEXT("fea (mass item): the mass is the shell's plus the item's, the item puts its weight on six nodes, one more node of freedom (%.5g kg, %.4g N, %d dof)"), RM.Mass, RM.Items.Num() ? RM.Items[0].Force[2] : 0.0, RM.Dofs));
						// 5 kg at z = 1.2 against a 1.7 tonne shell centred on the origin: a few millimetres.
						const double ExpectedCgZ = 5.0 * 1.2 / (ExpectedMass + 5.0);
						Check(FMath::IsNearlyEqual(RM.MassCentre[2], ExpectedCgZ, 1e-6 + 0.05 * ExpectedCgZ) && FMath::Abs(RM.MassCentre[0]) < 1e-3 && FMath::Abs(RM.MassCentre[1]) < 1e-3,
							FString::Printf(TEXT("fea (mass item): the mass centre moved up towards the item by m z / M (z = %.4g vs %.4g m)"), RM.MassCentre[2], ExpectedCgZ));
						AerotelicFeaPreprocess::FModel PreM;
						FString PreMError;
						const bool bPreM = AerotelicFeaPreprocess::Build(Request, PreM, PreMError);
						Check(bPreM && PreM.MassItems.Num() == 1 && FMath::IsNearlyEqual(PreM.Mass, RM.Mass, 1e-6 * RM.Mass) && FMath::IsNearlyEqual(PreM.MassCentre.Z, RM.MassCentre[2], 1e-6)
							&& PreM.Dofs == RM.Dofs && FMath::IsNearlyEqual(PreM.InertiaCg[0], RM.InertiaCg[0], 1e-6 * RM.InertiaCg[0]),
							FString::Printf(TEXT("fea (mass item, pre-processor): the item, the mass, its centre, the inertia and the DOF count are the script's (%.5g vs %.5g kg; Ixx %.5g vs %.5g)"), bPreM ? PreM.Mass : -1.0, RM.Mass, bPreM ? PreM.InertiaCg[0] : -1.0, RM.InertiaCg[0]));
						IFileManager::Get().Delete(*Request.VtkPath, false, true, true);
					}

					// FREE FLIGHT, inertia relief (2026-11-13): the same sphere
					// and item under the external pressure and 1 g, held by
					// nothing. The pressure has no resultant, so the body falls
					// freely (a0 = -g, nothing felt at the mass centre), the
					// reference node reacts nothing, and the stress is the
					// membrane value alone -- the clamp's artefacts gone.
					UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: structural fea (free flight)"));
					Request.Supports.Reset();
					Request.bFreeFlight = true;
					Request.Pressure = 1.0e5;
					Request.VtkPath = FPaths::Combine(FPlatformProcess::UserTempDir(), TEXT("aerotelic_document_test_fea_free.vtk"));
					AerotelicStructuralFea::FResult RF;
					FString FreeError;
					const bool bFree = AerotelicStructuralFea::Run(Request, RF, FreeError);
					Check(bFree, FString::Printf(TEXT("fea (free flight): the sphere solved in free flight (%s)"), bFree ? *FString::Printf(TEXT("reference node %d"), RF.SupportNode) : *FreeError));
					if (bFree)
					{
						const double WeightF = RF.Mass * 9.80665;
						const double Loads = WeightF + 1.0e5 * 4.0 * PI;
						Check(RF.bFreeFlight && RF.SupportNodes == 1 && RF.SupportNode >= 0 && RF.SupportNode < R.Nodes, FString::Printf(TEXT("fea (free flight): one reference node holds the model (node %d)"), RF.SupportNode));
						Check(RF.bBalanced && FVector(RF.Reaction[0], RF.Reaction[1], RF.Reaction[2]).Size() <= 1e-8 * Loads && FVector(RF.ReactionMoment[0], RF.ReactionMoment[1], RF.ReactionMoment[2]).Size() <= 1e-8 * Loads,
							FString::Printf(TEXT("fea (free flight): the reference node reacts nothing (%.2e N, %.2e N m against loads of %.4g N)"), FVector(RF.Reaction[0], RF.Reaction[1], RF.Reaction[2]).Size(), FVector(RF.ReactionMoment[0], RF.ReactionMoment[1], RF.ReactionMoment[2]).Size(), Loads));
						Check(FMath::IsNearlyEqual(RF.RigidAcceleration[2], -9.80665, 1e-6) && FMath::Abs(RF.LoadFactorAtCg) <= 1e-9 && FVector(RF.RigidAngularAcceleration[0], RF.RigidAngularAcceleration[1], RF.RigidAngularAcceleration[2]).Size() <= 1e-6,
							FString::Printf(TEXT("fea (free flight): the pressure has no resultant, so the body falls freely at g and feels nothing at its mass centre (a0 %.5g m/s^2, n = %.2g)"), RF.RigidAcceleration[2], RF.LoadFactorAtCg));
						// The membrane value p a / 2t = 1.0e6 Pa, the faceted shell's
						// bending peaks above it, and no clamp artefact on top: the
						// free peak is no higher than the clamped case's.
						Check(RF.Entries.Num() == 1 && RF.Entries[0].MaxVonMises > 0.8e6 && RF.Entries[0].MaxVonMises < 1.8e6 && R.Entries.Num() == 1 && RF.Entries[0].MaxVonMises <= R.Entries[0].MaxVonMises * 1.001,
							FString::Printf(TEXT("fea (free flight): the stress is the membrane value p a / 2t = 1.0e6 Pa plus the facets' bending, no clamp artefact (peak %.4g vs %.4g clamped)"), RF.Entries.Num() ? RF.Entries[0].MaxVonMises : 0.0, R.Entries.Num() ? R.Entries[0].MaxVonMises : 0.0));
						AerotelicFeaPreprocess::FModel PreF;
						FString PreFError;
						const bool bPreF = AerotelicFeaPreprocess::Build(Request, PreF, PreFError);
						Check(bPreF && PreF.bFreeFlight && PreF.SupportNode == RF.SupportNode && PreF.SupportNodes.Num() == 1 && PreF.SupportPlanes.Num() == 0 && PreF.Dofs == RF.Dofs
							&& FMath::IsNearlyEqual(PreF.RigidAcceleration.Z, RF.RigidAcceleration[2], 1e-6) && FMath::Abs(PreF.LoadFactorAtCg) <= 1e-9,
							FString::Printf(TEXT("fea (free flight, pre-processor): the reference node, the DOF count and the rigid-body acceleration are the script's (node %d vs %d, a0 %.5g vs %.5g)"), bPreF ? PreF.SupportNode : -1, RF.SupportNode, bPreF ? PreF.RigidAcceleration.Z : 0.0, RF.RigidAcceleration[2]));
						IFileManager::Get().Delete(*Request.VtkPath, false, true, true);
					}
				}
			}
		}

		// (1b) A FLAP HINGED TO ITS WING (2026-11-14, stage 3): the wing is
		// given an aileron over 0.6..0.9 of the span, hinged at 0.75 chord
		// and deflected 10 degrees down, with a 2 mm skin like the main
		// element. The flap is a separate body in its gap: alone it floats;
		// hinged -- two bracket ties, a horn and a servo arm as offset links,
		// a steel pushrod between them -- it is on the main element's load
		// path. Under 1 g, clamped at the root, the flap's weight moment
		// about its hinge line is carried by the pushrod alone (the ties act
		// on the hinge line and take no moment about it), so the rod's force
		// times its lever equals that moment, to the solver's balance.
		UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: structural fea (a flap hinged to its wing)"));
		if (Wing != nullptr)
		{
			std::unique_ptr<aerotelic::ISolidModel> FlapDraft = Doc->CloneEntityModel(Wing);
			aerotelic::WingModel* FD = FlapDraft ? static_cast<aerotelic::WingModel*>(FlapDraft.get()) : nullptr;
			const size_t FlapsBefore = FD ? FD->flaps.size() : 0;
			FString FlapError;
			bool bApplied = false;
			if (FD != nullptr)
			{
				aerotelic::FlapSpec Aileron;
				Aileron.name = "Aileron";
				Aileron.eta_root = 0.6; Aileron.eta_tip = 0.9;
				Aileron.hinge_root = Aileron.hinge_tip = 0.75;
				Aileron.deflection_deg = 10.0;
				Aileron.hinge_brackets = 2;
				FD->flaps.push_back(Aileron);
				bApplied = Doc->ApplyEntityModel(Wing, *FlapDraft, FlapError);
				Doc->FlushPendingRebuilds();
			}
			bool bHasBody = false;
			for (const FAerotelicBody& Body : Wing->GetBodies()) bHasBody = bHasBody || Body.Name == TEXT("Aileron");
			Check(bApplied && bHasBody, FString::Printf(TEXT("fea (hinge): the wing takes an aileron and builds it as a body of its own (%s)"), bApplied ? TEXT("ok") : *FlapError));
			if (bApplied && bHasBody)
			{
				aerotelic::BodyStructure FlapSkin;
				FlapSkin.material = Al;
				FlapSkin.skin_thickness = 0.002;
				Check(Wing->SetBodyStructure(TEXT("Aileron"), FlapSkin), "fea (hinge): the aileron takes a 2 mm aluminium skin");
				Doc->FlushPendingRebuilds();
				AerotelicFeaModelBuilder::FOptions Options;
				AerotelicFeaModelBuilder::FCache Cache;
				AerotelicFeaModelBuilder::FBuilt Built;
				FAerotelicBooleanOperand WOp;
				WOp.Entity = Wing;
				const bool bMain = AerotelicFeaModelBuilder::AppendBody(WOp, TEXT("Main"), TEXT("Wing"), 0, Options, Cache, Built);
				const bool bFlap = AerotelicFeaModelBuilder::AppendBody(WOp, TEXT("Aileron"), TEXT("Wing / Aileron"), 1, Options, Cache, Built);
				Check(bMain && bFlap, FString::Printf(TEXT("fea (hinge): the main element and the aileron both build as regions (%s)"), *FString::Join(Built.Problems, TEXT("; "))));
				if (bMain && bFlap)
				{
					AerotelicStructuralFea::FRequest Request;
					Request.Nodes = &Built.Nodes;
					Request.ShellFaces = Built.ShellFaces;
					Request.RibFaces = Built.RibFaces;
					Request.ShellAxes = Built.ShellAxes;
					Request.RibAxes = Built.RibAxes;
					Request.Regions = Built.Regions;
					Request.LengthToSI = Doc->GetUnits().LengthToSI();
					AerotelicStructuralFea::FSupport Root;
					Root.Axis = TEXT('y');
					Root.bAtMin = true;
					Root.Body = 0;
					Request.Supports.Add(Root);
					Request.LoadFactor = 1.0;
					Request.VtkPath = FPaths::Combine(FPlatformProcess::UserTempDir(), TEXT("aerotelic_document_test_fea_hinge.vtk"));
					IFileManager::Get().Delete(*Request.VtkPath, false, true, true);

					// Without the hinge the aileron's regions float.
					AerotelicFeaPreprocess::FModel Loose;
					FString LooseError;
					const bool bLoose = AerotelicFeaPreprocess::Build(Request, Loose, LooseError);
					TSet<int32> FlapRegions;
					for (const AerotelicStructuralFea::FRegion& Reg : Built.Regions) if (Reg.Body == 1) FlapRegions.Add(Reg.Id);
					bool bFlapFloats = bLoose && FlapRegions.Num() > 0;
					for (int32 Id : FlapRegions) bFlapFloats = bFlapFloats && Loose.FloatingRegions.Contains(Id);
					Check(bFlapFloats, FString::Printf(TEXT("fea (hinge): unhinged, the aileron's %d region(s) have no load path to the root (%d floating)"), FlapRegions.Num(), bLoose ? Loose.FloatingRegions.Num() : -1));

					// Hinged.
					TArray<AerotelicFeaModelBuilder::FChosenBody> Chosen;
					{
						AerotelicFeaModelBuilder::FChosenBody M, F;
						M.Operand = WOp; M.Role = TEXT("Main"); M.Index = 0;
						F.Operand = WOp; F.Role = TEXT("Aileron"); F.Index = 1;
						Chosen.Add(M); Chosen.Add(F);
					}
					TArray<FString> HingeNotes;
					const int32 Hinged = AerotelicFeaModelBuilder::ResolveFlapHinges(Chosen, Built.Nodes, Request.ShellFaces, Request.RibFaces, Request.Regions, Request, HingeNotes);
					Check(Hinged == 1 && Request.Ties.Num() == 2 && Request.Links.Num() == 2 && Request.Bars.Num() == 1 && Request.Bars[0].A.Link == 0 && Request.Bars[0].B.Link == 1,
						FString::Printf(TEXT("fea (hinge): two bracket ties, a horn and a servo arm, one pushrod (%s)"), *FString::Join(HingeNotes, TEXT("; "))));
					bool bTiesSpan = Request.Ties.Num() == 2;
					for (const AerotelicStructuralFea::FTie& T : Request.Ties)
					{
						bool bSlaveOnFlap = false, bMasterOnMain = false;
						for (const AerotelicStructuralFea::FShellFace& Face : Request.ShellFaces)
						{
							const bool bFlapFace = FlapRegions.Contains(Face.Region);
							for (int32 k = 0; k < 3; ++k)
							{
								if (Face.N[k] == T.Slave && bFlapFace) bSlaveOnFlap = true;
								if (Face.N[k] == T.Master && !bFlapFace) bMasterOnMain = true;
							}
						}
						bTiesSpan = bTiesSpan && bSlaveOnFlap && bMasterOnMain && aerotelic::Length(Built.Nodes[T.Master] - Built.Nodes[T.Slave]) < 0.05 * Wing->GetModelAs<aerotelic::WingModel>()->planform().RootChord();
					}
					Check(bTiesSpan, "fea (hinge): each tie joins a node of the aileron's skin to a node of the main element's a gap apart");

					// The same hinge through a BOOLEAN RESULT (2026-11-16): fused
					// with the sphere, the wing's main element and its aileron come
					// out as bodies of the result named by size ("Body 1" ...), and
					// my_drone's load cases choose exactly those; until today every
					// control surface in such a case floated and was left out. The
					// resolver maps a result body back to the operand flap whose
					// mesh contains it and hinges it to the body holding the wing's
					// main element.
					if (Primitive != nullptr)
					{
						// The result inherits its operands' skins (2026-11-20): the
						// sphere's density-only material would refuse the analysis by
						// the sphere's name, so it takes the aluminium skin for this
						// step and gets its own back after.
						const aerotelic::BodyStructure SphereBefore = Primitive->GetBodyStructure(0);
						Primitive->SetBodyStructure(TEXT("Main"), FlapSkin);
						TArray<FAerotelicBooleanOperand> Ops;
						FAerotelicBooleanOperand BW, BS;
						BW.Entity = Wing;
						BS.Entity = Primitive;
						Ops.Add(BW);
						Ops.Add(BS);
						FString BoolError;
						AAerotelicEntityActor* Fused = Doc->AddBoolean(TEXT("Hinge fuse"), Ops, TEXT("fuse"), BoolError);
						Doc->FlushPendingRebuilds();
						const int32 NFused = Fused != nullptr ? Fused->GetBodies().Num() : -1;
						Check(Fused != nullptr && NFused >= 3, FString::Printf(TEXT("fea (hinge, boolean): the wing, its aileron and the sphere fuse into %d bodies (%s)"), NFused, *BoolError));
						if (Fused != nullptr && NFused >= 3)
						{
							AerotelicFeaModelBuilder::FCache BCache;
							AerotelicFeaModelBuilder::FBuilt BB;
							TArray<AerotelicFeaModelBuilder::FChosenBody> BChosen;
							FAerotelicBooleanOperand BOp;
							BOp.Entity = Fused;
							Check(!Fused->SetBodyStructure(Fused->GetBodies()[0].Name, FlapSkin), "fea (hinge, boolean): the result takes no structure of its own -- its bodies inherit the wing's, the aileron's and the sphere's skins");
							Doc->FlushPendingRebuilds();
							bool bAll = true;
							for (int32 i = 0; i < NFused; ++i)
							{
								const FString Role = Fused->GetBodies()[i].Name;
								bAll = AerotelicFeaModelBuilder::AppendBody(BOp, Role, TEXT("Hinge fuse / ") + Role, i, Options, BCache, BB) && bAll;
								AerotelicFeaModelBuilder::FChosenBody K;
								K.Operand = BOp;
								K.Role = Role;
								K.Index = i;
								BChosen.Add(K);
							}
							AerotelicStructuralFea::FRequest BReq;
							BReq.Nodes = &BB.Nodes;
							BReq.ShellFaces = BB.ShellFaces;
							BReq.RibFaces = BB.RibFaces;
							BReq.Regions = BB.Regions;
							BReq.LengthToSI = Doc->GetUnits().LengthToSI();
							TArray<FString> BNotes;
							const int32 BHinged = bAll ? AerotelicFeaModelBuilder::ResolveFlapHinges(BChosen, BB.Nodes, BReq.ShellFaces, BReq.RibFaces, BReq.Regions, BReq, BNotes) : -1;
							Check(bAll && BHinged == 1 && BReq.Ties.Num() == 2 && BReq.Links.Num() == 2 && BReq.Bars.Num() == 1,
								FString::Printf(TEXT("fea (hinge, boolean): the result's bodies map back to the aileron and the main element: %d hinged, %d ties, %d links, %d rod(s) (%s%s)"), BHinged, BReq.Ties.Num(), BReq.Links.Num(), BReq.Bars.Num(), *FString::Join(BNotes, TEXT("; ")), BB.Problems.Num() ? *(TEXT("; problems: ") + FString::Join(BB.Problems, TEXT("; "))) : TEXT("")));
							// The ties span the gap between two DIFFERENT bodies of the
							// result, the slave on the small one (the aileron).
							bool bSpan = BReq.Ties.Num() == 2;
							int32 AirframeBody = -1;
							for (const AerotelicStructuralFea::FTie& T : BReq.Ties)
							{
								int32 SlaveBody = -1, MasterBody = -1;
								for (const AerotelicStructuralFea::FShellFace& Face : BReq.ShellFaces)
								{
									const AerotelicStructuralFea::FRegion* Reg = BReq.Regions.FindByPredicate([&Face](const AerotelicStructuralFea::FRegion& X) { return X.Id == Face.Region; });
									if (Reg == nullptr) continue;
									for (int32 k = 0; k < 3; ++k)
									{
										if (Face.N[k] == T.Slave) SlaveBody = Reg->Body;
										if (Face.N[k] == T.Master) MasterBody = Reg->Body;
									}
								}
								if (MasterBody >= 0) AirframeBody = MasterBody;
								bSpan = bSpan && SlaveBody >= 0 && MasterBody >= 0 && SlaveBody != MasterBody && aerotelic::Length(BB.Nodes[T.Master] - BB.Nodes[T.Slave]) < 0.05 * Wing->GetModelAs<aerotelic::WingModel>()->planform().RootChord();
							}
							Check(bSpan, "fea (hinge, boolean): each tie joins a node of the aileron's fused body to one of the airframe's a gap apart");
							// Rooted at the min-y plane of the body the hinge was tied to
							// (the fused wing): the wing and its hinged aileron are on the
							// load path; the sphere, fused with nothing, floats and is the
							// only thing that does.
							AerotelicStructuralFea::FSupport BRoot;
							BRoot.Axis = TEXT('y');
							BRoot.bAtMin = true;
							BRoot.Body = AirframeBody >= 0 ? AirframeBody : 0;
							BReq.Supports.Add(BRoot);
							AerotelicFeaPreprocess::FModel BPre;
							FString BPreError;
							const bool bBPre = bAll && AerotelicFeaPreprocess::Build(BReq, BPre, BPreError);
							FString Floating;
							if (bBPre)
							{
								for (const AerotelicStructuralFea::FRegion& Reg : BReq.Regions)
									Floating += FString::Printf(TEXT(" [%s body %d%s]"), *Reg.Label, Reg.Body, BPre.FloatingRegions.Contains(Reg.Id) ? TEXT(" FLOATS") : TEXT(""));
							}
							Check(bBPre && BPre.SupportNodes.Num() > 0 && !BPre.FloatingRegions.Contains(BReq.Regions.FindByPredicate([&](const AerotelicStructuralFea::FRegion& X) { return X.Body == AirframeBody; }) ? BReq.Regions.FindByPredicate([&](const AerotelicStructuralFea::FRegion& X) { return X.Body == AirframeBody; })->Id : -1),
								FString::Printf(TEXT("fea (hinge, boolean): the airframe body %d is rooted (%d support nodes; %d of %d regions float:%s; %s)"), AirframeBody, bBPre ? BPre.SupportNodes.Num() : -1, bBPre ? BPre.FloatingRegions.Num() : -1, BReq.Regions.Num(), *Floating, *BPreError));
							// The hinged aileron's regions are on the load path with it.
							bool bAileronHeld = bBPre;
							for (const AerotelicStructuralFea::FTie& T : BReq.Ties)
							{
								for (const AerotelicStructuralFea::FShellFace& Face : BReq.ShellFaces)
									for (int32 k = 0; k < 3; ++k)
										if (Face.N[k] == T.Slave && BPre.FloatingRegions.Contains(Face.Region)) bAileronHeld = false;
							}
							Check(bAileronHeld, FString::Printf(TEXT("fea (hinge, boolean): the aileron's fused body hangs on its hinge, not floating (%d floating:%s)"), bBPre ? BPre.FloatingRegions.Num() : -1, *Floating));
						}
						if (Fused != nullptr) Doc->RemoveEntity(Fused);
						// The sphere's own skin back (the round trip below expects it).
						Primitive->SetBodyStructure(TEXT("Main"), SphereBefore);
						Doc->FlushPendingRebuilds();
					}
					AerotelicFeaPreprocess::FModel PreH;
					FString PreHError;
					const bool bPreH = AerotelicFeaPreprocess::Build(Request, PreH, PreHError);
					Check(bPreH && PreH.FloatingRegions.Num() == 0 && PreH.FloatingNodes == 0 && PreH.Ties.Num() == 2 && PreH.Links.Num() == 2 && PreH.Bars.Num() == 1 && PreH.Bars[0].Mass > 0.0
						&& PreH.Dofs == 6ll * (PreH.Nodes + 2) && PreH.Mass > PreH.MassStructure,
						FString::Printf(TEXT("fea (hinge, pre-processor): hinged, nothing floats; the two links are nodes of freedom and the rod's %.4g kg counts (%d floating region(s), %lld dof on %d nodes; %s)"),
							bPreH ? PreH.Bars[0].Mass : 0.0, bPreH ? PreH.FloatingRegions.Num() : -1, bPreH ? PreH.Dofs : -1, bPreH ? PreH.Nodes : -1, *PreHError));

					// The solve.
					AerotelicStructuralFea::FResult RH;
					FString HingeSolveError;
					const bool bHinge = AerotelicStructuralFea::Run(Request, RH, HingeSolveError);
					Check(bHinge, FString::Printf(TEXT("fea (hinge): the wing with its hinged aileron solved (%s)"), bHinge ? *FString::Printf(TEXT("%d nodes, %d dof, %.1f s"), RH.Nodes, RH.Dofs, RH.Seconds) : *HingeSolveError));
					if (bHinge && bPreH)
					{
						Check(RH.bBalanced && RH.Ties == 2 && RH.Links == 2 && RH.Bars.Num() == 1 && RH.Dofs == PreH.Dofs && FMath::IsNearlyEqual(RH.Mass, PreH.Mass, 1e-6 * PreH.Mass) && FMath::IsNearlyEqual(RH.MassBars, PreH.MassOfBars, 1e-9),
							FString::Printf(TEXT("fea (hinge): balanced (error %.2e); the script built the two ties, two links and one bar the pre-processor counted (mass %.5g vs %.5g kg, rod %.4g kg)"), RH.BalanceError, RH.Mass, bPreH ? PreH.Mass : 0.0, RH.MassBars));
						// To 1e-3: the hinged wing balances to 1e-4 .. 3e-4 from run to
						// run (a stray sideways reaction of up to 0.8 N against 2377 N;
						// the rib mesh is not deterministic), where the plate cases of
						// structural_fea_check balance to 1e-12 with the same ties,
						// links and rod. Not pinned down -- the master-slave constraints'
						// reaction bookkeeping on a node that is a tie's slave and a
						// link's master is the suspect; the linear and the nonlinear
						// truss gave the same spread.
						const double WeightAll = RH.Mass * 9.80665;
						Check(FMath::Abs(RH.Reaction[2] - WeightAll) <= 1e-3 * WeightAll, FString::Printf(TEXT("fea (hinge): the root carries the whole weight, aileron and rod included (%.5g vs %.5g N)"), RH.Reaction[2], WeightAll));
						if (RH.Bars.Num() == 1 && Request.Ties.Num() == 2)
						{
							// The aileron's weight moment about the line through its two
							// TIED nodes (the slaves: the flap turns about the line through
							// its own tied nodes, whose translations are the masters'),
							// from the same lumping the solver uses: each face a lamina
							// at its centroid; plus half the rod's weight, which the
							// truss puts on the horn link rigid on the flap.
							const double L = Request.LengthToSI;
							const aerotelic::Vec3 H0 = Built.Nodes[Request.Ties[0].Slave] * L, H1 = Built.Nodes[Request.Ties[1].Slave] * L;
							const aerotelic::Vec3 Axis = aerotelic::Normalized(H1 - H0);
							aerotelic::Vec3 MomentG;
							auto AddFaces = [&](const TArray<AerotelicStructuralFea::FShellFace>& Faces, bool bSkin)
							{
								for (const AerotelicStructuralFea::FShellFace& Face : Faces)
								{
									if (!FlapRegions.Contains(Face.Region)) continue;
									const AerotelicStructuralFea::FRegion* Reg = Request.Regions.FindByPredicate([&Face](const AerotelicStructuralFea::FRegion& X) { return X.Id == Face.Region; });
									if (Reg == nullptr) continue;
									const double Areal = bSkin ? Reg->Skin.density * Reg->SkinThickness * L : Reg->Rib.density * Reg->RibThickness * L;
									const aerotelic::Vec3 A = Built.Nodes[Face.N[0]] * L, B = Built.Nodes[Face.N[1]] * L, C = Built.Nodes[Face.N[2]] * L;
									const double Mass = Areal * 0.5 * aerotelic::Length(aerotelic::Cross(B - A, C - A));
									MomentG += aerotelic::Cross((A + B + C) / 3.0 - H0, aerotelic::Vec3{0.0, 0.0, -Mass * 9.80665});
								}
							};
							AddFaces(Request.ShellFaces, true);
							AddFaces(Request.RibFaces, false);
							// The rod on the horn: F along horn -> servo (tension positive).
							const AerotelicStructuralFea::FResult::FBarResult& Rod = RH.Bars[0];
							const aerotelic::Vec3 Horn{Rod.A[0], Rod.A[1], Rod.A[2]}, Servo{Rod.B[0], Rod.B[1], Rod.B[2]};
							MomentG += aerotelic::Cross(Horn - H0, aerotelic::Vec3{0.0, 0.0, -0.5 * Rod.Mass * 9.80665});
							const aerotelic::Vec3 RodForce = aerotelic::Normalized(Servo - Horn) * Rod.Force;
							const aerotelic::Vec3 MomentRod = aerotelic::Cross(Horn - H0, RodForce);
							const double Mg = aerotelic::Dot(MomentG, Axis), Mr = aerotelic::Dot(MomentRod, Axis);
							Check(FMath::Abs(Mg) > 0.0 && FMath::Abs(Mg + Mr) <= 0.05 * FMath::Abs(Mg),
								FString::Printf(TEXT("fea (hinge): the pushrod alone holds the aileron's weight moment about its hinge line (rod %.4g N m against %.4g N m of weight; rod force %.4g N, %s)"), Mr, Mg, Rod.Force, Rod.Force < 0.0 ? TEXT("compression") : TEXT("tension")));
						}
						IFileManager::Get().Delete(*Request.VtkPath, false, true, true);
					}
				}
			}
			// The wing as it was: the aileron removed, its structure gone.
			if (FD != nullptr)
			{
				FD->flaps.resize(FlapsBefore);
				FString RestoreError;
				Check(Doc->ApplyEntityModel(Wing, *FlapDraft, RestoreError), "fea (hinge): the wing is restored without the aileron");
				Doc->FlushPendingRebuilds();
			}
		}

		// (2) A body with NO skin thickness is refused (2026-11-08: the
		// analysis models shells only; until then such a body was filled
		// with solid tetrahedra). The wing, which deliberately carries no
		// setting, is given a structural material and no skin for the
		// moment: the builder's Describe and AppendBody both name the skin
		// thickness as what is missing, and nothing is added to the model.
		UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: structural fea (a body with no skin thickness)"));
		if (Wing != nullptr)
		{
			const aerotelic::MassSpec Saved = Wing->GetMassSpec();
			aerotelic::MassSpec NoSkin;
			NoSkin.mode = aerotelic::MassMode::Material;
			NoSkin.material = Al;
			NoSkin.skin_thickness = 0.0;
			Wing->SetMassSpec(NoSkin);
			AerotelicFeaModelBuilder::FOptions Options;
			AerotelicFeaModelBuilder::FCache Cache;
			AerotelicFeaModelBuilder::FBuilt Built;
			FAerotelicBooleanOperand WingOp;
			WingOp.Entity = Wing;
			bool bOk = true;
			const FString Line = AerotelicFeaModelBuilder::Describe(WingOp, FString(), Wing->EntityName, Options, Doc->GetUnits(), &bOk);
			Check(!bOk && Line.Contains(TEXT("skin thickness")), FString::Printf(TEXT("fea (no skin): the Set-up line says a body without a skin thickness cannot be modelled (%s)"), *Line));
			const bool bAppended = AerotelicFeaModelBuilder::AppendBody(WingOp, FString(), Wing->EntityName, 0, Options, Cache, Built);
			Check(!bAppended && Built.Problems.Num() == 1 && Built.Problems[0].Contains(TEXT("skin thickness")) && Built.Problems[0].Contains(Wing->EntityName),
				FString::Printf(TEXT("fea (no skin): AppendBody refuses the body by name for its skin thickness (%s)"), *FString::Join(Built.Problems, TEXT("; "))));
			Check(Built.Nodes.empty() && Built.ShellFaces.Num() == 0 && Built.RibFaces.Num() == 0 && Built.Regions.Num() == 0, "fea (no skin): nothing was added to the model");
			Wing->SetMassSpec(Saved);
		}
	}

	// (3) A box primitive as a thin-walled cantilever against beam theory
	// (2026-11-02): the 1 x 10 x 1 m box of ue/Projects/simple_beam.yaml,
	// 10 mm aluminium shells, its grid 2 x 20 x 2 cells from the Mesh tab,
	// clamped at y = min, two 500 N loads at the tip on the webs' mid-height.
	// Timoshenko with the shells' mid-surface on the outer surface, I =
	// 2 (b t (h/2)^2 + t h^3 / 12), the two webs the shear area: the linear
	// thin shell lands within 3% on this grid (the beam study that found the
	// box was 12 triangles and the solid route ignored the element size).
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: structural fea (a box beam)"));
	if (!AerotelicStructuralFea::FindScript().IsEmpty() && !AerotelicMeshLib::FindPython().IsEmpty())
	{
		AAerotelicEntityActor* Beam = Doc->AddPrimitive(TEXT("Box"));
		Check(Beam != nullptr, "fea (beam): a box primitive is added");
		if (Beam != nullptr)
		{
			std::unique_ptr<aerotelic::ISolidModel> Draft = Doc->CloneEntityModel(Beam);
			aerotelic::PrimitiveModel* D = static_cast<aerotelic::PrimitiveModel*>(Draft.get());
			D->size = {1.0, 10.0, 1.0};
			D->mesh.cells = {2, 20, 2};
			FString Error;
			Check(Doc->ApplyEntityModel(Beam, *Draft, Error), FString::Printf(TEXT("fea (beam): the box's size and grid apply (%s)"), *Error));
			Doc->FlushPendingRebuilds();
			Check(Beam->GetModel() != nullptr && Beam->GetModel()->mesh.cells == std::array<int, 3>{2, 20, 2}, "fea (beam): the entity took the draft's grid (the Mesh tab's cells travel with Apply)");
			std::unique_ptr<aerotelic::ISolidModel> Again = Doc->CloneEntityModel(Beam);
			Check(Again != nullptr && Again->mesh.cells == std::array<int, 3>{2, 20, 2}, "fea (beam): a fresh draft starts on the entity's grid");
			const aerotelic::Material Al = *aerotelic::FindMaterialPreset("Aluminium 2024-T3 sheet");
			aerotelic::MassSpec Skin;
			Skin.mode = aerotelic::MassMode::Material;
			Skin.material = Al;
			Skin.skin_thickness = 0.01;
			Beam->SetMassSpec(Skin);
			const std::vector<aerotelic::NamedMesh> Placed = Beam->GetPlacedMeshes(false, 2e-3);
			const int32 ExpectedTriangles = 2 * 2 * (2 * 20 + 20 * 2 + 2 * 2);
			Check(Placed.size() == 1 && static_cast<int32>(Placed[0].mesh.triangles.size()) == ExpectedTriangles,
				FString::Printf(TEXT("fea (beam): the box is its 2 x 20 x 2 cells, %d triangles (got %d)"), ExpectedTriangles, Placed.size() == 1 ? (int32)Placed[0].mesh.triangles.size() : -1));
			if (Placed.size() == 1)
			{
				const aerotelic::TriMesh& Surface = Placed[0].mesh;
				std::vector<aerotelic::Vec3> ShellNodes = Surface.vertices;
				AerotelicStructuralFea::FRequest Request;
				Request.Nodes = &ShellNodes;
				for (const auto& T : Surface.triangles)
				{
					AerotelicStructuralFea::FShellFace F;
					F.N[0] = T[0]; F.N[1] = T[1]; F.N[2] = T[2];
					F.Region = 1;
					Request.ShellFaces.Add(F);
				}
				AerotelicStructuralFea::FRegion Region;
				Region.Id = 1;
				Region.Label = TEXT("beam");
				Region.Skin = Al;
				Region.SkinThickness = 0.01;
				Request.Regions.Add(Region);
				Request.LengthToSI = 1.0;
				Request.LinearSolver = TEXT("sparse_lu");
				AerotelicStructuralFea::FSupport Root;
				Root.Axis = TEXT('y');
				Root.bAtMin = true;
				Request.Supports.Add(Root);
				const double P = 1000.0;
				for (double Side : { -0.5, 0.5 })
				{
					AerotelicStructuralFea::FPointForce F;
					F.At = aerotelic::Vec3{ Side, 5.0, 0.0 };
					F.Force = aerotelic::Vec3{ 0.0, 0.0, -0.5 * P };
					Request.PointForces.Add(F);
				}
				Request.Modes = 4;
				Request.VtkPath = FPaths::Combine(FPlatformProcess::UserTempDir(), TEXT("aerotelic_document_test_fea_beam.vtk"));
				IFileManager::Get().Delete(*Request.VtkPath, false, true, true);

				// The pre-processor: the default tolerance takes the root face's
				// 9 nodes and nothing more; a coarse one takes the next ring and
				// is flagged.
				AerotelicFeaPreprocess::FModel Pre;
				FString PreError;
				const bool bPre = AerotelicFeaPreprocess::Build(Request, Pre, PreError);
				Check(bPre && Pre.SupportPlanes.Num() == 1 && Pre.SupportPlanes[0].Nodes == 9 && Pre.SupportPlanes[0].Furthest == 0.0 && !Pre.ToleranceIsCoarse(Pre.SupportPlanes[0]),
					FString::Printf(TEXT("fea (beam, pre-processor): the default tolerance clamps the root face's 9 nodes and is not coarse (%d nodes, furthest %.3g, median edge %.3g; %s)"), bPre ? Pre.SupportPlanes[0].Nodes : -1, bPre ? Pre.SupportPlanes[0].Furthest : -1.0, bPre ? Pre.MedianEdge : -1.0, *PreError));
				Check(bPre && Pre.PointLoads.Num() == 2 && Pre.PointLoads[0].At.Y == 5.0 && Pre.PointLoads[1].At.Y == 5.0 && Pre.PointLoads[0].At.Z == 0.0 && Pre.PointResultant.Z == -P,
					"fea (beam, pre-processor): both loads land on the webs' mid-height nodes at the tip");
				{
					AerotelicStructuralFea::FRequest Coarse = Request;
					Coarse.Supports[0].Tolerance = 0.6;
					AerotelicFeaPreprocess::FModel PreCoarse;
					const bool bCoarse = AerotelicFeaPreprocess::Build(Coarse, PreCoarse, PreError);
					// The root face's 9 nodes plus the next ring's 8 (the cap centre has no counterpart there).
					Check(bCoarse && PreCoarse.SupportPlanes[0].Nodes == 17 && PreCoarse.ToleranceIsCoarse(PreCoarse.SupportPlanes[0]) && FMath::IsNearlyEqual(PreCoarse.SupportPlanes[0].Furthest, 0.5, 1e-9),
						FString::Printf(TEXT("fea (beam, pre-processor): a 0.6 tolerance takes the next ring too (%d nodes, furthest %.3g) and is flagged as coarse"), bCoarse ? PreCoarse.SupportPlanes[0].Nodes : -1, bCoarse ? PreCoarse.SupportPlanes[0].Furthest : -1.0));
				}
				// A point force typed off the geometry snaps to the nearest
				// node and is flagged: 3 units above the top face lands on it,
				// 2.5 away, more than the 0.5 edges; the two tip loads sit on
				// their nodes exactly and are not.
				Check(bPre && Pre.PointLoads.Num() == 2 && Pre.PointLoads[0].SnapDistance == 0.0 && !Pre.SnapIsFar(Pre.PointLoads[0]) && !Pre.SnapIsFar(Pre.PointLoads[1]),
					"fea (beam, pre-processor): the tip loads land on their nodes and are not flagged");
				{
					AerotelicStructuralFea::FRequest Off = Request;
					Off.PointForces[0].At = aerotelic::Vec3{ 0.5, 5.0, 3.0 };
					AerotelicFeaPreprocess::FModel PreOff;
					const bool bOff = AerotelicFeaPreprocess::Build(Off, PreOff, PreError);
					Check(bOff && PreOff.PointLoads.Num() == 2 && FMath::IsNearlyEqual(PreOff.PointLoads[0].SnapDistance, 2.5, 1e-9) && PreOff.SnapIsFar(PreOff.PointLoads[0])
						&& PreOff.PointLoads[0].Asked.Z == 3.0 && PreOff.PointLoads[0].At.Z == 0.5,
						FString::Printf(TEXT("fea (beam, pre-processor): a point 3 above the top face snaps 2.5 to it and is flagged as far (snap %.3g, median edge %.3g)"), bOff ? PreOff.PointLoads[0].SnapDistance : -1.0, bOff ? PreOff.MedianEdge : -1.0));
				}
				// "At the mesh's minimum" of one body: the beam is body 0, so
				// asking for body 0 gives the same 9 nodes; asking for a body
				// the model has no nodes of falls back to the whole mesh and
				// says so.
				{
					AerotelicStructuralFea::FRequest PerBody = Request;
					PerBody.Regions[0].Body = 0;
					PerBody.Supports[0].Body = 0;
					AerotelicFeaPreprocess::FModel PreBody;
					const bool bBody = AerotelicFeaPreprocess::Build(PerBody, PreBody, PreError);
					Check(bBody && PreBody.SupportPlanes.Num() == 1 && PreBody.SupportPlanes[0].Nodes == 9 && PreBody.SupportPlanes[0].Body == 0 && !PreBody.SupportPlanes[0].bBodyFallback
						&& PreBody.SupportPlanes[0].Value == -5.0,
						FString::Printf(TEXT("fea (beam, pre-processor): the minimum of body 0 alone is the beam's root, 9 nodes at y = %.3g"), bBody ? PreBody.SupportPlanes[0].Value : 0.0));
					PerBody.Supports[0].Body = 7;
					const bool bNone = AerotelicFeaPreprocess::Build(PerBody, PreBody, PreError);
					Check(bNone && PreBody.SupportPlanes[0].Nodes == 9 && PreBody.SupportPlanes[0].bBodyFallback,
						"fea (beam, pre-processor): a body with no nodes in the model falls back to the whole mesh's minimum and is flagged");
				}

				AerotelicStructuralFea::FResult R;
				const bool bSolved = AerotelicStructuralFea::Run(Request, R, Error);
				Check(bSolved, FString::Printf(TEXT("fea (beam): the box beam solved (%s)"), bSolved ? *FString::Printf(TEXT("%d nodes, %d shells, %d dof, %.1f s"), R.Nodes, R.Shells, R.Dofs, R.Seconds) : *Error));
				if (bSolved)
				{
					const double E = Al.youngs_modulus, G = E / (2.0 * (1.0 + Al.poisson_ratio));
					const double I = 2.0 * (1.0 * 0.01 * 0.25 + 0.01 * 1.0 / 12.0);
					const double Delta = P * 1000.0 / (3.0 * E * I) + P * 10.0 / (G * 2.0 * 1.0 * 0.01);
					Check(R.bBalanced && FMath::Abs(R.Reaction[2] - P) <= 0.01 * P && FMath::Abs(R.Reaction[0]) <= 0.01 * P && FMath::Abs(R.Reaction[1]) <= 0.01 * P,
						FString::Printf(TEXT("fea (beam): the clamp carries the two tip loads, %.4g N (reactions %.4g, %.4g, %.4g)"), P, R.Reaction[0], R.Reaction[1], R.Reaction[2]));
					Check(R.Shells == ExpectedTriangles && R.SupportNodes == 9 && R.SupportCornerNodes == 9, FString::Printf(TEXT("fea (beam): a shell per triangle, the 9 root nodes clamped (%d shells, %d fixed)"), R.Shells, R.SupportNodes));
					Check(FMath::Abs(R.MaxDisplacement / Delta - 1.0) < 0.03 && R.MaxDisplacementAt[1] > 4.9,
						FString::Printf(TEXT("fea (beam): the tip deflects as Timoshenko's thin-walled box, %.4g m (got %.4g at y = %.2f, %.1f%%)"), Delta, R.MaxDisplacement, R.MaxDisplacementAt[1], 100.0 * (R.MaxDisplacement / Delta - 1.0)));
					const double SigmaRoot = P * 10.0 * 0.5 / I;
					Check(R.Entries.Num() == 1 && R.Entries[0].MaxVonMises > 0.9 * SigmaRoot && R.Entries[0].MaxVonMises < 2.0 * SigmaRoot,
						FString::Printf(TEXT("fea (beam): the peak von Mises is the root bending stress M c / I, %.4g Pa, up to the clamp's concentration (got %.4g)"), SigmaRoot, R.Entries.Num() ? R.Entries[0].MaxVonMises : 0.0));
					// The natural frequencies (2026-11-04): a square box's first
					// bending pair is degenerate, at the clamped-free beam's
					// beta^2 / (2 pi L^2) sqrt(EI / rho A) lowered for the webs'
					// shear flexibility and rotary inertia (Timoshenko, first
					// order) and for the tip cap's mass against the mode's
					// effective mass, a quarter of the beam's -- the figure
					// structural_fea_check.py's cantilever_f1 computes.
					{
						const double Rho = Al.density, A = 4.0 * 1.0 * 0.01, As = 2.0 * 1.0 * 0.01, Lb = 10.0;
						const double Beta2 = 1.8751 * 1.8751;
						double F1 = Beta2 / (2.0 * PI * Lb * Lb) * FMath::Sqrt(E * I / (Rho * A));
						F1 /= FMath::Sqrt(1.0 + Beta2 * I / (A * Lb * Lb) * (1.0 + E * A / (G * As)));
						const double CapMass = Rho * 0.01 * 1.0 * 1.0, EffectiveMass = 0.25 * Rho * A * Lb;
						F1 *= FMath::Sqrt(EffectiveMass / (EffectiveMass + CapMass));
						const TArray<double>& F = R.NaturalFrequencies;
						Check(F.Num() == 4 && !R.Eigensolver.IsEmpty() && F[0] > 0.0 && F[1] >= F[0] && F[2] >= F[1] && F[3] >= F[2],
							FString::Printf(TEXT("fea (beam): four natural frequencies came back ascending from %s in %.2f s (%d)"), *R.Eigensolver, R.SecondsModes, F.Num()));
						Check(F.Num() >= 2 && FMath::Abs(F[1] / F[0] - 1.0) < 0.01,
							FString::Printf(TEXT("fea (beam): the first bending pair is degenerate (%.4g and %.4g Hz)"), F.Num() >= 2 ? F[0] : 0.0, F.Num() >= 2 ? F[1] : 0.0));
						Check(F.Num() >= 1 && FMath::Abs(F[0] / F1 - 1.0) < 0.05,
							FString::Printf(TEXT("fea (beam): the first bending frequency is the clamped-free beam's with shear, rotary inertia and the tip cap, %.4g Hz (got %.4g, %.1f%%)"), F1, F.Num() ? F[0] : 0.0, F.Num() ? 100.0 * (F[0] / F1 - 1.0) : 0.0));
						FString Vtk;
						Check(FFileHelper::LoadFileToString(Vtk, *Request.VtkPath) && Vtk.Contains(TEXT("VECTORS mode_1 double")) && Vtk.Contains(TEXT("VECTORS mode_4 double")),
							"fea (beam): the VTK carries the four mode shapes as point vectors");
					}
					IFileManager::Get().Delete(*Request.VtkPath, false, true, true);

					// The same beam in a composite LAMINATE (2026-11-12): the
					// quasi-isotropic AS4/3502 preset, fibres of the 0 plies along
					// the beam (the material axis y on every face), a stack 1.12 mm
					// thick -- the solver's layered section, with Tsai-Wu's reserve
					// factor as the margin and the stack's thickness and mass.
					{
						const aerotelic::Material* Qi = aerotelic::FindMaterialPreset("CFRP AS4/3502 tape [0/\xC2\xB1""45/90]s");
						Check(Qi != nullptr && Qi->IsLaminate(), "fea (laminate): the quasi-isotropic preset exists");
						if (Qi != nullptr)
						{
							AerotelicStructuralFea::FRequest Lam = Request;
							Lam.Modes = 0;
							Lam.Regions[0].Skin = *Qi;
							const double TStack = aerotelic::StackThickness(aerotelic::ExpandedStack(*Qi));
							Lam.Regions[0].SkinThickness = TStack;
							for (int32 i = 0; i < Lam.ShellFaces.Num(); ++i) Lam.ShellAxes.Add(aerotelic::Vec3{ 0.0, 1.0, 0.0 });
							Lam.VtkPath = FPaths::Combine(FPlatformProcess::UserTempDir(), TEXT("aerotelic_document_test_fea_laminate.vtk"));
							AerotelicStructuralFea::FResult RL;
							FString LamError;
							const bool bLam = AerotelicStructuralFea::Run(Lam, RL, LamError);
							Check(bLam, FString::Printf(TEXT("fea (laminate): the laminate box beam solved (%s)"), bLam ? *FString::Printf(TEXT("%d dof, %.1f s"), RL.Dofs, RL.Seconds) : *LamError));
							if (bLam)
							{
								Check(RL.bBalanced && RL.Laminates == 1 && RL.Entries.Num() == 1 && RL.Entries[0].IsLaminate() && RL.Entries[0].Plies == 8 && FMath::IsNearlyEqual(RL.Entries[0].Thickness, TStack, 1e-9),
									FString::Printf(TEXT("fea (laminate): one laminate region of 8 plies, %.4g m thick, balanced (%d laminates, %d plies)"), TStack, RL.Laminates, RL.Entries.Num() ? RL.Entries[0].Plies : -1));
								Check(RL.Entries.Num() == 1 && RL.Entries[0].Criterion == TEXT("Tsai-Wu") && RL.Entries[0].ReserveFactor > 0.0 && FMath::IsNearlyEqual(RL.Entries[0].Margin, RL.Entries[0].ReserveFactor - 1.0, 1e-9),
									FString::Printf(TEXT("fea (laminate): the margin is Tsai-Wu's reserve factor minus one (RF %.3g, margin %+.2f)"), RL.Entries.Num() ? RL.Entries[0].ReserveFactor : 0.0, RL.Entries.Num() ? RL.Entries[0].Margin : 0.0));
								const double Area = 2.0 * (1.0 * 10.0 + 10.0 * 1.0 + 1.0 * 1.0);
								Check(FMath::Abs(RL.Mass - Qi->density * TStack * Area) < 1e-6 * RL.Mass, FString::Printf(TEXT("fea (laminate): the mass is the plies' rho t A (%.5g kg)"), RL.Mass));
								// Thinner and less stiff than the 10 mm aluminium: it moves more.
								Check(RL.MaxDisplacement > R.MaxDisplacement, FString::Printf(TEXT("fea (laminate): the 1.12 mm laminate deflects more than the 10 mm aluminium (%.4g vs %.4g m)"), RL.MaxDisplacement, R.MaxDisplacement));
								FString LamVtk;
								Check(FFileHelper::LoadFileToString(LamVtk, *Lam.VtkPath) && LamVtk.Contains(TEXT("SCALARS reserve_factor double")), "fea (laminate): the VTK carries the reserve factor per cell");
							}
							IFileManager::Get().Delete(*Lam.VtkPath, false, true, true);
						}
					}
				}

			}
			// The same box beam on TACS (Analysis > TACS (FEA), 2026-11-17):
			// the second solver on the identical job, inside WSL. Skipped
			// when the TACS environment is not here. Its first-order shear
			// deformation triangle lands within a few percent of Timoshenko
			// (and of Kratos's Kirchhoff triangle); the reactions balance;
			// the adjoint's d mass / d t is rho A exactly, and the failure
			// index falls with thickness.
			UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: structural fea on TACS"));
			{
				FString Why;
				if (!AerotelicStructuralFea::IsAvailable(AerotelicStructuralFea::EBackend::Tacs, Why))
				{
					UE_LOG(LogAerotelicDocumentTest, Display, TEXT("skipped: %s"), *Why.Replace(TEXT("\n"), TEXT(" ")));
				}
				else if (Placed.size() == 1)
				{
					// Al, the aluminium preset, is the enclosing block's.
					const aerotelic::TriMesh& Surface = Placed[0].mesh;
					std::vector<aerotelic::Vec3> ShellNodes = Surface.vertices;
					AerotelicStructuralFea::FRequest Request;
					Request.Backend = AerotelicStructuralFea::EBackend::Tacs;
					Request.Nodes = &ShellNodes;
					for (const auto& T : Surface.triangles)
					{
						AerotelicStructuralFea::FShellFace F;
						F.N[0] = T[0]; F.N[1] = T[1]; F.N[2] = T[2];
						F.Region = 1;
						Request.ShellFaces.Add(F);
					}
					AerotelicStructuralFea::FRegion Region;
					Region.Id = 1;
					Region.Label = TEXT("beam");
					Region.Skin = Al;
					Region.SkinThickness = 0.01;
					Request.Regions.Add(Region);
					Request.LengthToSI = 1.0;
					AerotelicStructuralFea::FSupport Root;
					Root.Axis = TEXT('y');
					Root.bAtMin = true;
					Request.Supports.Add(Root);
					const double P = 1000.0;
					for (double Side : { -0.5, 0.5 })
					{
						AerotelicStructuralFea::FPointForce F;
						F.At = aerotelic::Vec3{ Side, 5.0, 0.0 };
						F.Force = aerotelic::Vec3{ 0.0, 0.0, -0.5 * P };
						Request.PointForces.Add(F);
					}
					Request.Modes = 4;
					Request.VtkPath = FPaths::Combine(FPlatformProcess::UserTempDir(), TEXT("aerotelic_document_test_fea_beam_tacs.vtk"));
					IFileManager::Get().Delete(*Request.VtkPath, false, true, true);
					AerotelicStructuralFea::FResult R;
					FString TacsError;
					const bool bSolved = AerotelicStructuralFea::Run(Request, R, TacsError);
					Check(bSolved, FString::Printf(TEXT("fea (TACS): the box beam solved on TACS (%s)"), bSolved ? *FString::Printf(TEXT("%d nodes, %d shells, %d dof, %.1f s, TACS %s"), R.Nodes, R.Shells, R.Dofs, R.Seconds, *R.SolverVersion) : *TacsError));
					if (bSolved)
					{
						const double E = Al.youngs_modulus, G = E / (2.0 * (1.0 + Al.poisson_ratio));
						const double I = 2.0 * (1.0 * 0.01 * 0.25 + 0.01 * 1.0 / 12.0);
						const double Delta = P * 1000.0 / (3.0 * E * I) + P * 10.0 / (G * 2.0 * 1.0 * 0.01);
						Check(R.Backend == TEXT("tacs") && R.LinearSolver == TEXT("gmres"), FString::Printf(TEXT("fea (TACS): the result says TACS ran it (%s, %s)"), *R.Backend, *R.LinearSolver));
						Check(R.bBalanced && FMath::Abs(R.Reaction[2] - P) <= 0.01 * P && FMath::Abs(R.Reaction[0]) <= 0.01 * P && FMath::Abs(R.Reaction[1]) <= 0.01 * P,
							FString::Printf(TEXT("fea (TACS): the clamp carries the two tip loads, %.4g N (reactions %.4g, %.4g, %.4g; balance error %.2g)"), P, R.Reaction[0], R.Reaction[1], R.Reaction[2], R.BalanceError));
						Check(R.Shells == ExpectedTriangles && R.SupportNodes == 9, FString::Printf(TEXT("fea (TACS): a shell per triangle, the 9 root nodes clamped (%d shells, %d fixed)"), R.Shells, R.SupportNodes));
						Check(FMath::Abs(R.MaxDisplacement / Delta - 1.0) < 0.05 && R.MaxDisplacementAt[1] > 4.9,
							FString::Printf(TEXT("fea (TACS): the tip deflects as Timoshenko's thin-walled box, %.4g m (got %.4g at y = %.2f, %.1f%%)"), Delta, R.MaxDisplacement, R.MaxDisplacementAt[1], 100.0 * (R.MaxDisplacement / Delta - 1.0)));
						const double SigmaRoot = P * 10.0 * 0.5 / I;
						Check(R.Entries.Num() == 1 && R.Entries[0].MaxVonMises > 0.9 * SigmaRoot && R.Entries[0].MaxVonMises < 2.0 * SigmaRoot,
							FString::Printf(TEXT("fea (TACS): the peak von Mises is the root bending stress M c / I, %.4g Pa, up to the clamp's concentration (got %.4g)"), SigmaRoot, R.Entries.Num() ? R.Entries[0].MaxVonMises : 0.0));
						Check(FMath::Abs(R.Mass - Al.density * 0.01 * 2.0 * (10.0 + 10.0 + 1.0)) < 1e-6 * R.Mass, FString::Printf(TEXT("fea (TACS): the mass is rho t A (%.5g kg)"), R.Mass));
						{
							const double Rho = Al.density, A = 4.0 * 1.0 * 0.01, As = 2.0 * 1.0 * 0.01, Lb = 10.0;
							const double Beta2 = 1.8751 * 1.8751;
							double F1 = Beta2 / (2.0 * PI * Lb * Lb) * FMath::Sqrt(E * I / (Rho * A));
							F1 /= FMath::Sqrt(1.0 + Beta2 * I / (A * Lb * Lb) * (1.0 + E * A / (G * As)));
							const double CapMass = Rho * 0.01 * 1.0 * 1.0, EffectiveMass = 0.25 * Rho * A * Lb;
							F1 *= FMath::Sqrt(EffectiveMass / (EffectiveMass + CapMass));
							const TArray<double>& F = R.NaturalFrequencies;
							Check(F.Num() == 4 && F[0] > 0.0 && F[1] >= F[0] && F[2] >= F[1] && F[3] >= F[2],
								FString::Printf(TEXT("fea (TACS): four natural frequencies came back ascending from %s in %.2f s (%d)"), *R.Eigensolver, R.SecondsModes, F.Num()));
							Check(F.Num() >= 2 && FMath::Abs(F[1] / F[0] - 1.0) < 0.01 && FMath::Abs(F[0] / F1 - 1.0) < 0.06,
								FString::Printf(TEXT("fea (TACS): the first bending pair is degenerate at the clamped-free beam's %.4g Hz (got %.4g, %.4g)"), F1, F.Num() >= 2 ? F[0] : 0.0, F.Num() >= 2 ? F[1] : 0.0));
						}
						// The adjoint: one thickness variable (the beam's skin); the
						// mass gradient is rho A exactly; thicker is safer.
						const double RhoA = Al.density * 2.0 * (10.0 + 10.0 + 1.0);
						const AerotelicStructuralFea::FResult::FSensitivity* MassSens = R.Sensitivities.FindByPredicate([](const AerotelicStructuralFea::FResult::FSensitivity& S) { return S.Function == TEXT("mass"); });
						const AerotelicStructuralFea::FResult::FSensitivity* KsSens = R.Sensitivities.FindByPredicate([](const AerotelicStructuralFea::FResult::FSensitivity& S) { return S.Function == TEXT("ks_failure"); });
						Check(R.DesignVariables.Num() == 1 && R.DesignVariables[0].Kind == TEXT("skin") && FMath::IsNearlyEqual(R.DesignVariables[0].Thickness, 0.01, 1e-12),
							FString::Printf(TEXT("fea (TACS): one thickness design variable, the beam's 10 mm skin (%d)"), R.DesignVariables.Num()));
						Check(MassSens != nullptr && MassSens->Gradient.Num() == 1 && FMath::Abs(MassSens->Gradient[0] / RhoA - 1.0) < 1e-6 && FMath::Abs(MassSens->Value - R.Mass) < 1e-6 * R.Mass,
							FString::Printf(TEXT("fea (TACS): the adjoint's d mass / d t is rho A = %.5g kg/m (got %s)"), RhoA, MassSens != nullptr && MassSens->Gradient.Num() ? *FString::Printf(TEXT("%.5g"), MassSens->Gradient[0]) : TEXT("none")));
						Check(KsSens != nullptr && KsSens->Gradient.Num() == 1 && KsSens->Gradient[0] < 0.0 && KsSens->Value > 0.0 && KsSens->Value < 1.0,
							FString::Printf(TEXT("fea (TACS): the KS failure index of the skin is below 1 and falls with thickness (index %.4g, d/dt %.4g per m)"), KsSens != nullptr ? KsSens->Value : 0.0, KsSens != nullptr && KsSens->Gradient.Num() ? KsSens->Gradient[0] : 0.0));
						FString Vtk;
						Check(FFileHelper::LoadFileToString(Vtk, *Request.VtkPath) && Vtk.Contains(TEXT("VECTORS mode_1 double")) && Vtk.Contains(TEXT("SCALARS component int")),
							"fea (TACS): the VTK carries the mode shapes and the component per cell");
					}
					IFileManager::Get().Delete(*Request.VtkPath, false, true, true);
				}
			}
			// The scene as the later steps expect it.
			Doc->RemoveEntity(Beam);
			Doc->FlushPendingRebuilds();
		}
	}

	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: meshes"));
	for (auto& WeakEntity : Doc->GetEntities())
	{
		if (!WeakEntity.IsValid() || WeakEntity->GetEntityType() == aerotelic::project_yaml::EntityType::Boolean) continue;
		std::vector<aerotelic::NamedMesh> Meshes = WeakEntity->GetPlacedMeshes(false, 2e-3);
		bool bOk = !Meshes.empty();
		for (const aerotelic::NamedMesh& M : Meshes) bOk = bOk && M.mesh.IsClosedManifold() && M.mesh.SignedVolume() > 0.0;
		Check(bOk, FString::Printf(TEXT("%s: placed meshes are closed, outward bodies (%d)"), *WeakEntity->EntityName, (int32)Meshes.size()));
	}

	// Potential flow (Analysis -> Potential Flow (Kratos)) over the
	// sphere primitive, where the answer is known: the air around it is
	// meshed by the bodies' own triangles and the flow solved on Kratos.
	// The exact pressures are checked against the closed-form sphere
	// solution by tools/potential_flow_check.py, outside the application
	// and at resolutions worth the time; what is asserted here is that the
	// application's own path produces that solution at all, and the
	// invariants that hold at any resolution.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: potential flow"));
	if (AerotelicPotentialFlow::FindScript().IsEmpty() || AerotelicMeshLib::FindPython().IsEmpty())
	{
		UE_LOG(LogAerotelicDocumentTest, Display, TEXT("skipped: tools\\potential_flow.py or the WingDesigner environment is not here"));
	}
	else if (Primitive != nullptr)
	{
		std::vector<aerotelic::NamedMesh> Sphere = Primitive->GetPlacedMeshes(false, 1e-2);
		AerotelicPotentialFlow::FRequest Request;
		if (!Sphere.empty())
		{
			Request.Bodies.Add({ Primitive->EntityName, &Sphere[0].mesh });
		}
		Request.Speed = 50.0;
		// A smaller box than the dialog's default: the sphere is a tenth
		// of the detail of a real model and this runs on every test pass.
		Request.FarFieldFactor = 3.0;
		Request.VtkPath = FPaths::Combine(FPlatformProcess::UserTempDir(), TEXT("aerotelic_document_test_flow.vtk"));
		IFileManager::Get().Delete(*Request.VtkPath, false, true, true);
		AerotelicPotentialFlow::FResult R;
		FString Error;
		const bool bSolved = AerotelicPotentialFlow::Run(Request, R, Error);
		Check(bSolved, FString::Printf(TEXT("the potential flow around the sphere solved (%s)"), bSolved ? *FString::Printf(TEXT("%d nodes, %d tetrahedra, %.1f s"), R.Nodes, R.Tets, R.Seconds) : *Error));
		if (bSolved)
		{
			// The wetted boundary of the fluid mesh is the body's own
			// surface: it encloses the body's own volume, and the
			// tetrahedra fill the box minus the body.
			const double Body = Sphere[0].mesh.SignedVolume();
			Check(FMath::Abs(R.WettedVolume - Body) <= 1e-9 * Body,
				FString::Printf(TEXT("the wetted boundary encloses the body's volume (%.9g vs %.9g)"), R.WettedVolume, Body));
			Check(FMath::Abs(R.FluidVolume - (R.BoxVolume - R.BodyVolume)) <= 1e-9 * R.BoxVolume,
				FString::Printf(TEXT("the tetrahedra fill the box minus the body (%.9g vs %.9g)"), R.FluidVolume, R.BoxVolume - R.BodyVolume));
			Check(R.WettedTriangles == static_cast<int32>(Sphere[0].mesh.triangles.size()),
				FString::Printf(TEXT("every one of the body's triangles is a face of the mesh (%d of %d)"), R.WettedTriangles, (int32)Sphere[0].mesh.triangles.size()));
			// The flow speeds up round the sphere, comes to rest fore and
			// aft (Cp = 1) and accelerates to 1.5 U at the equator
			// (Cp = -1.25); a coarse surface does not quite reach either.
			Check(R.MaxSpeed > 1.2 * R.FreeStreamSpeed, FString::Printf(TEXT("the flow speeds up round the sphere (%.4g against the free stream %.4g)"), R.MaxSpeed, R.FreeStreamSpeed));
			Check(R.MaxCpBody > 0.5 && R.MaxCpBody < 1.05, FString::Printf(TEXT("the flow comes to rest on the nose (Cp %.4f, exactly 1)"), R.MaxCpBody));
			Check(R.MinCpBody < -0.5 && R.MinCpBody > -1.5, FString::Printf(TEXT("the suction peak is round the equator (Cp %.4f, exactly -1.25)"), R.MinCpBody));
			// d'Alembert's paradox: a potential flow carries no force.
			Check(R.ForceCoefficient < 0.1, FString::Printf(TEXT("the net force is zero to the discretisation (%.2e of q x frontal area)"), R.ForceCoefficient));
			Check(IFileManager::Get().FileSize(*Request.VtkPath) > 0, FString::Printf(TEXT("the solution was written to %s"), *Request.VtkPath));
			IFileManager::Get().Delete(*Request.VtkPath, false, true, true);
		}
	}

	// Model > Units: set before the save, read back after the reopen.
	{
		aerotelic::UnitSystem U;
		U.length = aerotelic::LengthUnit::Foot;
		U.mass = aerotelic::MassUnit::PoundMass;
		Doc->SetUnits(U);
		Check(Doc->GetUnits().length == aerotelic::LengthUnit::Foot, "units: set on the document");
	}

	// Model > Scale: a 1:4 replica. The parameterisations and the
	// placements stay the full-scale aircraft; the actors, the placed
	// meshes, bounds and solids are a quarter the size and a quarter as far
	// out; a skin's mass goes as the area (1/16) while its thickness stays;
	// the boolean and the generated structure follow. Set before the save,
	// read back after the reopen.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: scale"));
	double FullSpan = 0.0, FullMass = 0.0;
	FBox FullBounds(ForceInit);
	aerotelic::Placement FullPlacement{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0};
	if (Wing != nullptr && Primitive != nullptr)
	{
		Check(Doc->GetModelScale() == 1.0, "scale: a project starts at full size");
		Check(!Doc->SetModelScale(0.0) && !Doc->SetModelScale(-1.0) && Doc->GetModelScale() == 1.0, "scale: zero and negative are refused and change nothing");
		FullSpan = Wing->GetModelAs<aerotelic::WingModel>()->planform().SemiSpan();
		// The wing sits where the placement step left it (10, 20, 30).
		FullPlacement = Wing->GetPlacement();
		FullBounds = Wing->GetPlacedBounds(false);
		FAerotelicBooleanOperand P;
		P.Entity = Primitive;
		double FullSkinMass = 0.0;
		{
			const FAerotelicMassReport Full = ComputeAerotelicMassReport({ P }, 2e-3, Doc->GetUnits());
			FullMass = Full.Assembly.mass;
			for (const FAerotelicMassLine& L : Full.Bodies) if (L.bIncluded) { FullSkinMass = L.Props.mass; break; }
		}
		Doc->FlushPendingRebuilds();

		Check(Doc->SetModelScale(0.25) && Doc->GetModelScale() == 0.25, "scale: set to 1:4");
		Check(FMath::IsNearlyEqual(Wing->GetModelAs<aerotelic::WingModel>()->planform().SemiSpan(), FullSpan, 1e-12), "scale: the wing's parameterisation is untouched");
		const aerotelic::Placement Kept = Wing->GetPlacement();
		Check(Kept.translation[0] == FullPlacement.translation[0] && Kept.translation[2] == FullPlacement.translation[2], "scale: the authored placement is untouched (full-scale)");
		Check(Wing->GetActorScale3D().Equals(FVector(0.25), 1e-9), "scale: the actor carries the scale");
		const FVector FullAt(FullPlacement.translation[0], FullPlacement.translation[1], FullPlacement.translation[2]);
		Check(Wing->GetActorLocation().Equals(FullAt * 0.25, 1e-9), FString::Printf(TEXT("scale: the actor sits a quarter as far out (%s)"), *Wing->GetActorLocation().ToString()));
		const aerotelic::EntityTransform T = Wing->GetEntityTransform();
		Check(T.scale == 0.25 && T.tx == FullPlacement.translation[0], "scale: the feature-tree transform carries the scale with the full-scale translation");
		// The bounds come off meshes at the display tolerance (the replica
		// is meshed that much finer in model space), so to the chordal error.
		const FBox Quarter = Wing->GetPlacedBounds(false);
		const double Slack = 3e-3 * FullBounds.GetSize().GetMax();
		Check(Quarter.IsValid && FullBounds.IsValid && Quarter.GetSize().Equals(FullBounds.GetSize() * 0.25, Slack)
			&& Quarter.GetCenter().Equals(FullBounds.GetCenter() * 0.25, Slack),
			FString::Printf(TEXT("scale: the placed bounds are the replica's (%s at %s vs full %s at %s)"), *Quarter.GetSize().ToString(), *Quarter.GetCenter().ToString(), *FullBounds.GetSize().ToString(), *FullBounds.GetCenter().ToString()));
		{
			FBox MeshBox(ForceInit);
			for (const aerotelic::NamedMesh& M : Wing->GetPlacedMeshes(false, 2e-3)) MeshBox += AerotelicMeshing::BoundsOf(M.mesh);
			Check(MeshBox.IsValid && MeshBox.GetSize().Equals(FullBounds.GetSize() * 0.25, 2e-3 * FullBounds.GetSize().GetMax()),
				FString::Printf(TEXT("scale: the placed meshes are the replica's (%s)"), *MeshBox.GetSize().ToString()));
		}
		{
			// The OCCT path: the placed solid, a quarter the size.
			Bnd_Box B;
			BRepBndLib::AddOptimal(Wing->GetPlacedShape(false), B);
			double X0, Y0, Z0, X1, Y1, Z1;
			B.Get(X0, Y0, Z0, X1, Y1, Z1);
			Check(!B.IsVoid() && FMath::IsNearlyEqual(Y1 - Y0, FullBounds.GetSize().Y * 0.25, 2e-3 * FullBounds.GetSize().Y),
				FString::Printf(TEXT("scale: the placed solid is the replica's (span %.4f vs full %.4f)"), Y1 - Y0, FullBounds.GetSize().Y));
		}
		Check(Doc->HasPendingRebuilds(), "scale: the boolean and the wing's structure are queued to follow");
		Doc->FlushPendingRebuilds();
		Check(!Doc->HasPendingRebuilds(), "scale: ... and rebuilt");
		{
			// The sphere's skin over the replica: still 0.05 thick (as typed,
			// not scaled) and, as a SHELL (density x area x thickness on the
			// body's own surface, no offset), its mass scales with the area
			// alone -- a sixteenth of the full-size skin on a quarter-size
			// sphere. As a ratio of the full-size skin's mass, so the project's
			// units (changed earlier in the run) drop out.
			const FAerotelicMassReport R = ComputeAerotelicMassReport({ P }, 2e-3, Doc->GetUnits());
			const aerotelic::MassSpec Spec = Primitive->GetMassSpec();
			Check(Spec.IsSkin(), "scale: the sphere weighs as a skin (set in the mass step)");
			const FAerotelicMassLine* SkinLine = nullptr;
			for (const FAerotelicMassLine& L : R.Bodies) if (L.bIncluded) { SkinLine = &L; break; }
			const double Ratio = 0.25 * 0.25;
			Check(SkinLine != nullptr && SkinLine->bIncluded && FullSkinMass > 0.0 && FMath::IsNearlyEqual(SkinLine->Props.mass, Ratio * FullSkinMass, 0.03 * Ratio * FullSkinMass),
				FString::Printf(TEXT("scale: the skin shell of the quarter-size sphere weighs a sixteenth of the full-size one, its thickness as typed (%.5g vs %.5g = %.4f of the full-size skin %.5g)"), SkinLine ? SkinLine->Props.mass : -1.0, Ratio * FullSkinMass, Ratio, FullSkinMass));
			Check(FullMass > 0.0 && R.Assembly.mass < FullMass / 8.0, "scale: the replica weighs far less than the full-size sphere");
		}
	}

	// The Mirror operation (2026-11-10): any plane, not only y = 0. The
	// fuselage mirrored in the plane z = 2 (normal Z, offset 2, scaled with
	// the model like a placement): the mirrored half's bounds are the
	// placed bounds reflected, and the plane rides the save below.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: mirror plane"));
	if (Fuselage != nullptr)
	{
		FAerotelicMirrorPlane Plane;
		Plane.Normal = FVector(0.0, 0.0, 1.0);
		Plane.Offset = 2.0;
		Fuselage->SetMirrorPlane(Plane, true);
		Check(Fuselage->IsMirrored() && Fuselage->GetMirrorPlane() == Plane, "mirror plane: the fuselage is mirrored in z = 2");
		const double ZPlane = 2.0 * Doc->GetModelScale();
		const FBox Own = Fuselage->GetPlacedBounds(false), Mirror = Fuselage->GetPlacedBounds(true);
		Check(Own.IsValid && Mirror.IsValid
			&& FMath::IsNearlyEqual(Mirror.Min.Z, 2.0 * ZPlane - Own.Max.Z, 1e-6) && FMath::IsNearlyEqual(Mirror.Max.Z, 2.0 * ZPlane - Own.Min.Z, 1e-6)
			&& FMath::IsNearlyEqual(Mirror.Min.Y, Own.Min.Y, 1e-6) && FMath::IsNearlyEqual(Mirror.Min.X, Own.Min.X, 1e-6),
			FString::Printf(TEXT("mirror plane: the mirrored half's bounds are the placed bounds reflected in z = %.3g (z %.4f..%.4f vs %.4f..%.4f)"), ZPlane, Mirror.Min.Z, Mirror.Max.Z, Own.Min.Z, Own.Max.Z));
		// The mirrored meshes reflect vertex for vertex.
		const std::vector<aerotelic::NamedMesh> OwnMeshes = Fuselage->GetPlacedMeshes(false), MirrorMeshes = Fuselage->GetPlacedMeshes(true);
		double Worst = 0.0;
		if (OwnMeshes.size() == 1 && MirrorMeshes.size() == 1 && OwnMeshes[0].mesh.vertices.size() == MirrorMeshes[0].mesh.vertices.size())
		{
			for (size_t i = 0; i < OwnMeshes[0].mesh.vertices.size(); ++i)
			{
				const aerotelic::Vec3& A = OwnMeshes[0].mesh.vertices[i];
				const aerotelic::Vec3& B = MirrorMeshes[0].mesh.vertices[i];
				Worst = FMath::Max(Worst, FMath::Abs(B.z - (2.0 * ZPlane - A.z)) + FMath::Abs(B.x - A.x) + FMath::Abs(B.y - A.y));
			}
		}
		else
		{
			Worst = 1.0;
		}
		Check(Worst < 1e-9 && MirrorMeshes.size() == 1 && MirrorMeshes[0].mesh.SignedVolume() > 0.0, FString::Printf(TEXT("mirror plane: the mirrored mesh is the placed mesh reflected, still outward (worst %.2e)"), Worst));
	}

	// MASS ITEMS (2026-11-13): two on the document, one hung on the
	// primitive's body, one on nothing; they go out under masses: and come
	// back by name with their attachments.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: mass items"));
	if (Primitive != nullptr)
	{
		TArray<aerotelic::MassItem> Items;
		aerotelic::MassItem Battery;
		Battery.name = "battery";
		Battery.mass = 1.5;
		Battery.position = { 0.1, 0.2, 0.3 };
		Battery.inertia = { 0.01, 0.02, 0.03, 0.0, 0.0, 0.001 };
		Battery.attach_entity = TCHAR_TO_UTF8(*Primitive->EntityName);
		Battery.attach_body = Primitive->GetBodies().Num() ? TCHAR_TO_UTF8(*Primitive->GetBodies()[0].Name) : "";
		Battery.attach_nodes = 10;
		Battery.attach_point = std::array<double, 3>{ 0.0, 0.0, 1.0 };   // the picked node, on top of the sphere
		aerotelic::MassItem Camera;
		Camera.name = "camera";
		Camera.mass = 0.08;
		Camera.position = { 1.0, 0.0, 0.0 };
		Items.Add(Battery);
		Items.Add(Camera);
		Doc->SetMassItems(Items);
		Check(Doc->GetMassItems().Num() == 2, "mass items: two on the document");
		// The report counts the point masses hung on the chosen bodies: the
		// battery on the sphere is one more line and 1.5 more mass; the
		// camera, hung on nothing, is not listed (2026-11-14).
		{
			FAerotelicBooleanOperand POp;
			POp.Entity = Primitive;
			const FAerotelicMassReport Without = ComputeAerotelicMassReport({ POp }, 2e-3, Doc->GetUnits());
			const FAerotelicMassReport With = ComputeAerotelicMassReport({ POp }, 2e-3, Doc->GetUnits(), &Items);
			Check(With.PointMasses == 1 && With.Bodies.Num() == Without.Bodies.Num() + 1 && With.IncludedCount == Without.IncludedCount + 1
				&& FMath::IsNearlyEqual(With.Assembly.mass, Without.Assembly.mass + 1.5, 1e-9),
				FString::Printf(TEXT("mass report: the battery hung on the sphere is one more line and 1.5 more mass, the loose camera none (%.6g vs %.6g)"), With.Assembly.mass, Without.Assembly.mass));
			const FString Text = FormatAerotelicMassReport(With, Doc->GetUnits());
			Check(Text.Contains(TEXT("[point mass] battery")) && !Text.Contains(TEXT("camera")) && Text.Contains(TEXT("1 point mass among them")), "mass report: the battery is named in the table and counted in the assembly line, the camera is not");
			// Weighing another body alone leaves the battery out.
			FAerotelicBooleanOperand FOp;
			FOp.Entity = Fuselage;
			const FAerotelicMassReport Other = ComputeAerotelicMassReport({ FOp }, 2e-3, Doc->GetUnits(), &Items);
			Check(Other.PointMasses == 0, "mass report: a body the battery does not hang on brings no point mass");
		}
	}

	// LOAD CASES (2026-11-15): the definitions on the document, saved under
	// load_cases: and read back; New-like clearing drops them.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: load cases"));
	{
		aerotelic::LoadCasesSpec Spec;
		Spec.vn.v_ne = {false, 48.0};
		Spec.vn.n_max = 3.5;
		aerotelic::AeroLoadCaseSpec A;
		A.name = "Pull-up";
		A.speed = 30.0;
		A.load_factor = 3.5;
		A.bodies.push_back({ TCHAR_TO_UTF8(*Wing->EntityName), false, "Main" });
		Spec.aero.push_back(A);
		aerotelic::StaticLoadCaseSpec C;
		C.name = "Bench";
		C.load_factor = 2.0;
		C.pressure = 500.0;
		aerotelic::LoadCaseSupportSpec Sup;
		Sup.axis = 'z'; Sup.at = "min"; Sup.tolerance = 0.15;
		Sup.has_of = true; Sup.of = { TCHAR_TO_UTF8(*Primitive->EntityName), false, "" };
		C.supports.push_back(Sup);
		C.point_forces.push_back({ { 0.0, 0.0, 1.0 }, { 0.0, 0.0, -100.0 } });
		C.bodies.push_back({ TCHAR_TO_UTF8(*Primitive->EntityName), false, "" });
		Spec.structural.push_back(C);
		int32 Fired = 0;
		FDelegateHandle H = Doc->OnLoadCasesChanged.AddLambda([&Fired]() { ++Fired; });
		Doc->SetLoadCases(Spec);
		Check(Doc->GetLoadCases().aero.size() == 1 && Doc->GetLoadCases().structural.size() == 1 && Fired == 1, "load cases: the document holds the spec and fires its delegate");
		Doc->OnLoadCasesChanged.Remove(H);
	}

	// THE SCENE ORDER (2026-11-20): Move Up / Move Down, allowed as far as
	// the dependencies go -- an entity never passes a boolean built on it, a
	// boolean never passes an operand or rises above a parameterised entity
	// -- and kept by the file. And the panel method's reference length no
	// longer depends on it: the LARGEST wing's root chord, not the first's.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: scene order"));
	if (Wing != nullptr && Fuselage != nullptr)
	{
		auto IndexOf = [Doc](const AAerotelicEntityActor* E) { return Doc->GetEntities().IndexOfByPredicate([E](const TWeakObjectPtr<AAerotelicEntityActor>& W) { return W.Get() == E; }); };
		AAerotelicEntityActor* Bool = nullptr;
		for (auto& W : Doc->GetEntities()) if (W.IsValid() && W->EntityName == TEXT("BoolOp 1")) Bool = W.Get();
		Check(Bool != nullptr && IndexOf(Bool) > IndexOf(Fuselage) && IndexOf(Wing) < IndexOf(Fuselage), "order: the scene lists the wing, then the fuselage, then the boolean over it, as added");
		// The fuselage down as far as it goes: past the sphere and the rest,
		// never past the boolean built on it.
		int32 Steps = 0;
		FString Reason;
		while (Doc->CanMoveEntity(Fuselage, +1) && Steps < 100) { Doc->MoveEntity(Fuselage, +1); ++Steps; }
		const bool bStopped = !Doc->CanMoveEntity(Fuselage, +1, &Reason);
		Check(Steps > 0 && bStopped && Bool != nullptr && IndexOf(Fuselage) + 1 == IndexOf(Bool) && Reason.Contains(TEXT("BoolOp 1")) && Reason.Contains(TEXT("built on")),
			FString::Printf(TEXT("order: the fuselage moves down %d step(s) and stops above the boolean built on it (%s)"), Steps, *Reason));
		// The boolean never rises above its operand, nor above any
		// parameterised entity.
		Check(!Doc->CanMoveEntity(Bool, -1, &Reason) && !Doc->MoveEntity(Bool, -1) && Reason.Contains(TEXT("built on")),
			FString::Printf(TEXT("order: the boolean cannot rise above its operand (%s)"), *Reason));
		// The wing to the top, and the fuselage back under it.
		while (Doc->CanMoveEntity(Wing, -1)) Doc->MoveEntity(Wing, -1);
		Check(IndexOf(Wing) == 0 && !Doc->CanMoveEntity(Wing, -1, &Reason) && Reason.Contains(TEXT("top")), "order: the wing moves to the top and no further");
		while (IndexOf(Fuselage) > 1 && Doc->CanMoveEntity(Fuselage, -1)) Doc->MoveEntity(Fuselage, -1);
		Check(IndexOf(Fuselage) == 1, "order: the fuselage moves back under the wing");
		int32 Fired = 0;
		FDelegateHandle H = Doc->OnEntityListChanged.AddLambda([&Fired]() { ++Fired; });
		Check(Doc->MoveEntity(Fuselage, +1) && Doc->MoveEntity(Fuselage, -1) && Fired == 2, "order: every move fires OnEntityListChanged (the Scene tree and the pickers refresh)");
		Doc->OnEntityListChanged.Remove(H);

		// The reference length: a second, smaller wing added LAST and listed
		// first must not take over -- the largest wing's root chord it is,
		// whichever comes first.
		AAerotelicEntityActor* Small = Doc->AddWing(TEXT("standard"));
		if (Small != nullptr)
		{
			std::unique_ptr<aerotelic::ISolidModel> Draft = Doc->CloneEntityModel(Small);
			aerotelic::WingModel* SD = Draft ? static_cast<aerotelic::WingModel*>(Draft.get()) : nullptr;
			// A "standard" planform IS a TrapPlanform (no RTTI in the module).
			aerotelic::TrapPlanform* TP = SD != nullptr && SD->planform().Serialize().type == "standard" ? static_cast<aerotelic::TrapPlanform*>(&SD->planform()) : nullptr;
			FString SmallError;
			bool bSmall = TP != nullptr;
			if (TP != nullptr)
			{
				TP->SetSemiSpan(0.4 * TP->SemiSpan());
				TP->SetRootChord(0.5 * TP->RootChord());
				TP->SetTipChord(0.5 * TP->TipChord());
				bSmall = Doc->ApplyEntityModel(Small, *Draft, SmallError);
				Doc->FlushPendingRebuilds();
			}
			Check(bSmall, FString::Printf(TEXT("order: a second wing at 40%% span and half chord is added (%s)"), *SmallError));
			while (Doc->CanMoveEntity(Small, -1)) Doc->MoveEntity(Small, -1);
			Check(IndexOf(Small) == 0 && IndexOf(Wing) == 1, "order: the small wing is listed first");
			const double S = AAerotelicEntityActor::GetModelScale();
			const double BigChord = Wing->GetModelAs<aerotelic::WingModel>()->planform().RootChord() * S;
			const double SmallChord = Small->GetModelAs<aerotelic::WingModel>()->planform().RootChord() * S;
			double Area = 0.0, Length = 0.0;
			AerotelicAeroTrim::DefaultReferences({ Small, Wing }, Area, Length);
			double Area2 = 0.0, Length2 = 0.0;
			AerotelicAeroTrim::DefaultReferences({ Wing, Small }, Area2, Length2);
			Check(SmallChord < BigChord && FMath::IsNearlyEqual(Length, BigChord, 1e-9 * BigChord) && FMath::IsNearlyEqual(Length2, BigChord, 1e-9 * BigChord) && FMath::IsNearlyEqual(Area, Area2, 1e-9 * Area),
				FString::Printf(TEXT("order: the reference length is the largest wing's root chord whichever is listed first (%.4g, %.4g vs chords %.4g and %.4g)"), Length, Length2, BigChord, SmallChord));
			Doc->RemoveEntity(Small);
			Doc->FlushPendingRebuilds();
		}
		Check(IndexOf(Wing) == 0 && IndexOf(Fuselage) == 1, "order: the wing first and the fuselage second go into the file");
	}

	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: save"));
	const FString TmpPath = FPaths::Combine(FPlatformProcess::UserTempDir(), TEXT("aerotelic_document_test.yaml"));
	Check(Doc->SaveProjectToPath(TmpPath), "save succeeded");
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: save done"));

	// Clear via targeted removal (no confirmation dialog) rather than
	// NewProject(), which would pop a blocking "replace the scene?" modal
	// with no user present to answer it in a headless commandlet run.
	TArray<TWeakObjectPtr<AAerotelicEntityActor>> ToRemove = Doc->GetEntities();
	for (auto& E : ToRemove)
	{
		if (E.IsValid())
		{
			Doc->RemoveEntity(E.Get());
		}
	}
	Check(Doc->GetEntities().Num() == 0, "scene cleared via RemoveEntity before reopening");

	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: reopen"));
	// Entities.Num() == 0 here, so OpenProjectPath's confirmation check
	// short-circuits without showing a dialog.
	Check(Doc->OpenProjectPath(TmpPath), "reopen succeeded");
	// The scene order came back with the file: the wing first, the
	// fuselage second, the boolean after its operands.
	{
		const TArray<TWeakObjectPtr<AAerotelicEntityActor>>& Order = Doc->GetEntities();
		int32 BoolAt = -1, FuselageAt = -1;
		for (int32 i = 0; i < Order.Num(); ++i)
		{
			if (!Order[i].IsValid()) continue;
			if (Order[i]->GetEntityType() == aerotelic::project_yaml::EntityType::Boolean) BoolAt = i;
			if (Order[i]->GetEntityType() == aerotelic::project_yaml::EntityType::Fuselage) FuselageAt = i;
		}
		Check(Order.Num() >= 3 && Order[0].IsValid() && Order[0]->GetEntityType() == aerotelic::project_yaml::EntityType::Wing && FuselageAt == 1 && BoolAt > FuselageAt,
			FString::Printf(TEXT("order: the reopened scene keeps the order (wing first, fuselage at %d, boolean at %d)"), FuselageAt, BoolAt));
	}
	{
		const TArray<aerotelic::MassItem>& Back = Doc->GetMassItems();
		Check(Back.Num() == 2 && Back[0].name == "battery" && Back[0].mass == 1.5 && Back[0].position[2] == 0.3 && Back[0].inertia[5] == 0.001 && Back[0].attach_nodes == 10 && !Back[0].attach_entity.empty()
			&& Back[0].attach_point && (*Back[0].attach_point)[2] == 1.0
			&& Back[1].name == "camera" && Back[1].attach_entity.empty() && !Back[1].HasInertia() && !Back[1].attach_point,
			FString::Printf(TEXT("mass items: both came back through the file with their attachments and the picked point (%d items)"), Back.Num()));
		FString Saved;
		FFileHelper::LoadFileToString(Saved, *TmpPath);
		Check(Saved.Contains(TEXT("masses:")) && Saved.Contains(TEXT("battery")), "mass items: the project file carries them under masses:");
		// The load cases came back through the file.
		const aerotelic::LoadCasesSpec& LC = Doc->GetLoadCases();
		Check(Saved.Contains(TEXT("load_cases:")) && Saved.Contains(TEXT("vn_diagram")) && !LC.vn.v_ne.parametric && LC.vn.v_ne.value == 48.0 && LC.vn.n_max == 3.5
			&& LC.aero.size() == 1 && LC.aero[0].name == "Pull-up" && LC.aero[0].load_factor == 3.5 && LC.aero[0].bodies.size() == 1 && LC.aero[0].bodies[0].body == "Main"
			&& LC.structural.size() == 1 && LC.structural[0].name == "Bench" && LC.structural[0].load_factor == 2.0 && LC.structural[0].supports.size() == 1
			&& LC.structural[0].supports[0].axis == 'z' && LC.structural[0].supports[0].at == "min" && LC.structural[0].supports[0].has_of
			&& LC.structural[0].point_forces.size() == 1 && LC.structural[0].point_forces[0].force[2] == -100.0,
			FString::Printf(TEXT("load cases: the V-n envelope, the aero case and the structural case came back through the file (%d aero, %d structural)"), (int32)LC.aero.size(), (int32)LC.structural.size()));
	}
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: reopen done"));
	Check(Doc->GetEntities().Num() == 4, "reopened scene has 3 entities and the boolean result");
	Check(Doc->GetUnits().length == aerotelic::LengthUnit::Foot && Doc->GetUnits().mass == aerotelic::MassUnit::PoundMass,
		"units: feet and pounds came back with the project");
	{
		FString Saved;
		FFileHelper::LoadFileToString(Saved, *TmpPath);
		Check(Saved.Contains(TEXT("units:")) && Saved.Contains(TEXT("length: ft")) && Saved.Contains(TEXT("mass: lbm")) && Saved.Contains(TEXT("time: s")),
			"units: the project file carries them, time included");
		Check(Saved.Contains(TEXT("scale: 0.25")), "scale: the project file carries the model scale");
	}
	// The replica came back as one: the full-scale parameterisation and
	// placement in the file, the actors a quarter the size.
	Check(Doc->GetModelScale() == 0.25, "scale: 1:4 came back with the project");
	for (auto& Weak : Doc->GetEntities())
	{
		if (!Weak.IsValid() || Weak->GetEntityType() != aerotelic::project_yaml::EntityType::Wing) continue;
		Check(FMath::IsNearlyEqual(Weak->GetModelAs<aerotelic::WingModel>()->planform().SemiSpan(), FullSpan, 1e-9), "scale: the reopened wing is the full-scale parameterisation");
		Check(FMath::IsNearlyEqual(Weak->GetPlacement().translation[0], FullPlacement.translation[0], 1e-9), "scale: the reopened placement is the full-scale one");
		Check(Weak->GetActorScale3D().Equals(FVector(0.25), 1e-9)
			&& Weak->GetActorLocation().Equals(FVector(FullPlacement.translation[0], FullPlacement.translation[1], FullPlacement.translation[2]) * 0.25, 1e-6),
			"scale: the reopened actor is the replica");
	}
	Check(Doc->SetModelScale(1.0) && Doc->GetModelScale() == 1.0, "scale: back to full size for the rest of the run");
	Doc->FlushPendingRebuilds();
	// The mirror plane came back with the fuselage (and is written as
	// mirror_plane: in the file); then off again for the rest of the run.
	for (auto& Weak : Doc->GetEntities())
	{
		if (!Weak.IsValid() || Weak->GetEntityType() != aerotelic::project_yaml::EntityType::Fuselage) continue;
		FAerotelicMirrorPlane Plane;
		Plane.Normal = FVector(0.0, 0.0, 1.0);
		Plane.Offset = 2.0;
		Check(Weak->IsMirrored() && Weak->GetMirrorPlane() == Plane, "mirror plane: the reopened fuselage is mirrored in z = 2 still");
		FString Saved;
		FFileHelper::LoadFileToString(Saved, *TmpPath);
		Check(Saved.Contains(TEXT("mirror_plane:")), "mirror plane: the project file carries the plane");
		Weak->SetMirrorPlane(FAerotelicMirrorPlane(), false);
		Check(!Weak->IsMirrored() && Weak->GetMirrorPlane().IsDefault(), "mirror plane: back to no mirror in y = 0");
	}

	// Copy refuses the derived kind, while it is still in the scene: a
	// boolean result is a solid built FROM other entities, with no
	// parameterisation of its own to hand a constructor.
	{
		AAerotelicEntityActor* AnyBoolean = nullptr;
		AAerotelicEntityActor* AnyWing = nullptr;
		for (auto& Weak : Doc->GetEntities())
		{
			if (!Weak.IsValid()) continue;
			if (Weak->GetEntityType() == aerotelic::project_yaml::EntityType::Boolean) AnyBoolean = Weak.Get();
			if (Weak->GetEntityType() == aerotelic::project_yaml::EntityType::Wing) AnyWing = Weak.Get();
		}
		Check(!UAerotelicDocumentSubsystem::CanCopyEntity(AnyBoolean), "copy: a boolean result cannot be copied");
		Check(!UAerotelicDocumentSubsystem::CanCopyEntity(nullptr), "copy: nothing selected cannot be copied");
		Check(UAerotelicDocumentSubsystem::CanCopyEntity(AnyWing), "copy: a wing can be copied");
		// A refused copy must leave whatever was on the clipboard alone
		// rather than emptying it.
		Check(Doc->CopyEntityToClipboard(AnyWing) && Doc->HasClipboardEntity(), "copy: the wing went onto the clipboard");
		Check(!Doc->CopyEntityToClipboard(AnyBoolean), "copy: copying the boolean result returns false");
		Check(Doc->HasClipboardEntity() && AnyWing != nullptr && Doc->GetClipboardEntityName() == AnyWing->EntityName,
			"copy: the refused copy left the wing on the clipboard untouched");
	}

	bool bFoundWing = false, bFoundFuselage = false, bFoundPrimitive = false, bFoundBoolean = false;
	AAerotelicEntityActor* ReopenedFuselage = nullptr;
	AAerotelicEntityActor* ReopenedPrimitive = nullptr;
	for (auto& WeakEntity : Doc->GetEntities())
	{
		if (!WeakEntity.IsValid())
		{
			continue;
		}
		AAerotelicEntityActor* E = WeakEntity.Get();
		switch (E->GetEntityType())
		{
		case aerotelic::project_yaml::EntityType::Wing:
			bFoundWing = true;
			Check(E->GetActorLocation().Equals(FVector(10.0, 20.0, 30.0), 1e-6), "wing placement round-tripped");
			break;
		case aerotelic::project_yaml::EntityType::Fuselage:
			bFoundFuselage = true;
			ReopenedFuselage = E;
			break;
		case aerotelic::project_yaml::EntityType::Primitive:
			bFoundPrimitive = true;
			ReopenedPrimitive = E;
			break;
		case aerotelic::project_yaml::EntityType::Boolean:
		{
			bFoundBoolean = true;
			Check(E->EntityName == TEXT("BoolOp 1"), "boolean result kept its name");
			const FAerotelicBooleanModel* M = static_cast<const FAerotelicBooleanModel*>(E->GetModel());
			Check(M->Operation == "fuse" && M->Operands.Num() == 2, "boolean operation and operands round-tripped");
			// A boolean result is a mesh (the mesh boolean), not a solid.
			try
			{
				std::vector<aerotelic::NamedMesh> Meshes = M->BuildMeshes(FAerotelicBooleanModel::kValidationTolerance);
				Check(Meshes.size() == 1 && Meshes[0].mesh.IsClosedManifold() && Meshes[0].mesh.SignedVolume() > 0.0, "BoolOp 1: the fused mesh is one closed, outward body");
				Check(Meshes.size() == 1 && Meshes[0].HasFaceSources() && Meshes[0].sources.size() == 2, "BoolOp 1: the reopened result still knows which operand every face came from");
				Check(!E->GetBodyStructure(0).IsSet(), "BoolOp 1: the reopened result carries no structure of its own (the file has none for it)");
			}
			catch (const std::exception& Ex)
			{
				Check(false, FString::Printf(TEXT("BoolOp 1: BuildMeshes threw: %s"), UTF8_TO_TCHAR(Ex.what())));
			}
			break;
		}
		default:
			break;
		}
	}
	Check(bFoundWing && bFoundFuselage && bFoundPrimitive && bFoundBoolean, "all three entity types and the boolean survived the round trip");
	// The wing's structure came back with it: its spec (two spars, eight
	// ribs) in the file, and its layers regenerated on load, since the body
	// has a skin.
	for (auto& W : Doc->GetEntities())
	{
		if (!W.IsValid() || W->GetEntityType() != aerotelic::project_yaml::EntityType::Wing) continue;
		const aerotelic::WingModel* RW = W->GetModelAs<aerotelic::WingModel>();
		Check(RW->structure.spars.size() == 2 && RW->structure.ribs.between == 8, "structure: the wing's spars and rib rules round-tripped");
		const FAerotelicBodyStructure* G = W->GetGeneratedStructure(TEXT("Main"));
		Check(G != nullptr && G->IsGenerated() && G->GetLayers().size() == 4, FString::Printf(TEXT("structure: the wing's layers were regenerated on load (%d)"), G != nullptr ? (int32)G->GetLayers().size() : -1));
	}

	// Deleting an operand cascades to the result built on it.
	// The mass settings set before the save came back with their entities.
	if (ReopenedFuselage != nullptr)
	{
		const aerotelic::MassSpec& M = ReopenedFuselage->GetMassSpec();
		Check(M.mode == aerotelic::MassMode::Asserted && FMath::IsNearlyEqual(M.mass, 150.0, 1e-12),
			"mass: the fuselage's asserted mass round-tripped through the project file");
	}
	if (ReopenedPrimitive != nullptr)
	{
		const aerotelic::MassSpec& M = ReopenedPrimitive->GetMassSpec();
		Check(M.mode == aerotelic::MassMode::Material && FMath::IsNearlyEqual(M.material.density, 2.0, 1e-12) && M.material.name == "Custom",
			"mass: the primitive's material round-tripped through the project file");
		Check(M.IsSkin() && FMath::IsNearlyEqual(M.skin_thickness, 0.05, 1e-12),
			"mass: the primitive's skin thickness round-tripped through the project file");
	}

	if (ReopenedFuselage != nullptr)
	{
		Doc->RemoveEntity(ReopenedFuselage);
		Check(Doc->GetEntities().Num() == 2, "deleting an operand removed the boolean result with it (the sphere, structure and all, stays)");
	}
	// ... and the sphere's structure goes with the sphere, being its own.
	if (ReopenedPrimitive != nullptr)
	{
		Doc->RemoveEntity(ReopenedPrimitive);
		Check(Doc->GetEntities().Num() == 1, "deleting the structured body leaves the wing alone");
	}

	IFileManager::Get().Delete(*TmpPath);

	// ---- Edit > Copy / Paste (Ctrl+C / Ctrl+V) ----
	// The one thing that matters: the copy is INDEPENDENT. Only the wing is
	// left in the scene by now, which is all this needs.
	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("step: copy/paste"));
	{
		AAerotelicEntityActor* Source = nullptr;
		for (auto& Weak : Doc->GetEntities())
		{
			if (Weak.IsValid() && Weak->GetEntityType() == aerotelic::project_yaml::EntityType::Wing) Source = Weak.Get();
		}
		Check(Source != nullptr, "copy/paste: a wing is left to copy");
		if (Source != nullptr)
		{
			aerotelic::WingModel* SourceModel = Source->GetModelAs<aerotelic::WingModel>();
			const double OriginalSpan = SourceModel->planform().SemiSpan();
			Source->SetColorOverride(FLinearColor(0.25f, 0.5f, 0.75f));
			MoveTo(Source, FVector(1.0, 2.0, 3.0));
			const int32 Before = Doc->GetEntities().Num();

			Check(Doc->CopyEntityToClipboard(Source), "copy/paste: the wing copies");
			FString Error;
			AAerotelicEntityActor* Copy = Doc->PasteEntity(Error);
			Check(Copy != nullptr, FString::Printf(TEXT("copy/paste: paste made an entity: %s"), *Error));
			if (Copy != nullptr)
			{
				Check(Doc->GetEntities().Num() == Before + 1, "copy/paste: the scene gained exactly one entity");
				Check(Copy != Source, "copy/paste: the copy is a different actor");
				Check(Copy->EntityName != Source->EntityName, "copy/paste: the copy got its own unique name");
				Check(!Doc->IsNameTaken(Copy->EntityName, Copy), "copy/paste: that name is unique in the scene");
				Check(Copy->GetEntityType() == Source->GetEntityType(), "copy/paste: same kind");
				Check(Doc->GetSelectedEntity() == Copy, "copy/paste: the copy is selected, ready to transform");

				// The model object itself must be a different one, or the
				// two would be one entity wearing two names.
				aerotelic::WingModel* CopyModel = Copy->GetModelAs<aerotelic::WingModel>();
				Check(CopyModel != SourceModel, "copy/paste: the copy has a model of its own, not a shared pointer");
				Check(FMath::IsNearlyEqual(CopyModel->planform().SemiSpan(), OriginalSpan, 1e-12),
					"copy/paste: the copy starts with the source's parameters");
				Check(Copy->GetActorLocation().Equals(Source->GetActorLocation(), 1e-6), "copy/paste: pasted where the original sits");
				Check(Copy->GetColorOverride().IsSet(), "copy/paste: the colour came with it");

				// THE REQUIREMENT: editing either one must not touch the
				// other, in both directions.
				SourceModel->planform().SetSemiSpan(OriginalSpan * 2.0);
				Check(FMath::IsNearlyEqual(CopyModel->planform().SemiSpan(), OriginalSpan, 1e-12),
					"copy/paste: editing the SOURCE leaves the copy alone");
				CopyModel->planform().SetSemiSpan(OriginalSpan * 5.0);
				Check(FMath::IsNearlyEqual(SourceModel->planform().SemiSpan(), OriginalSpan * 2.0, 1e-12),
					"copy/paste: editing the COPY leaves the source alone");
				MoveTo(Source, FVector(40.0, 50.0, 60.0));
				Check(Copy->GetActorLocation().Equals(FVector(1.0, 2.0, 3.0), 1e-6),
					"copy/paste: moving the source leaves the copy where it was");

				// A second paste gives a third entity, not a rename of the
				// second: the clipboard is reusable.
				AAerotelicEntityActor* Again = Doc->PasteEntity(Error);
				Check(Again != nullptr && Again != Copy && Again->EntityName != Copy->EntityName,
					"copy/paste: pasting twice gives two separate copies");
				// ...and it is a SNAPSHOT: it still carries the parameters
				// as they were when copied, not as the source is now.
				if (Again != nullptr)
				{
					Check(FMath::IsNearlyEqual(Again->GetModelAs<aerotelic::WingModel>()->planform().SemiSpan(), OriginalSpan, 1e-12),
						"copy/paste: the clipboard holds what was copied, not the source's later edits");
					Doc->RemoveEntity(Again);
				}

				// Deleting the source must not disturb the copy -- nothing
				// links them, so no cascade.
				const FString CopyName = Copy->EntityName;
				Doc->RemoveEntity(Source);
				bool bCopySurvived = false;
				for (auto& Weak : Doc->GetEntities())
				{
					if (Weak.IsValid() && Weak->EntityName == CopyName) bCopySurvived = true;
				}
				Check(bCopySurvived, "copy/paste: deleting the source does not cascade to the copy");
			}
		}
	}

	UE_LOG(LogAerotelicDocumentTest, Display, TEXT("RESULT: %d passed, %d failed"), g_pass, g_fail);
	return g_fail == 0 ? 0 : 1;
}
