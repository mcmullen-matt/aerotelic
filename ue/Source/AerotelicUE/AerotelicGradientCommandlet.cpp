#include "AerotelicGradientCommandlet.h"

#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "HAL/FileManager.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"

#include "Entity/AerotelicDocumentSubsystem.h"
#include "Entity/AerotelicEntityActor.h"
#include "Entity/AerotelicAeroTrim.h"
#include "Entity/AerotelicMeshing.h"

#include "aerotelic/galerkin_panel.hpp"
#include "aerotelic/mesh_boolean.hpp"
#include "aerotelic/optimization_spec.hpp"
#include "aerotelic/tri_panel.hpp"
#include "aerotelic/wing_model.hpp"
#include "aerotelic/wing_sensitivity.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <string>
#include <vector>

DEFINE_LOG_CATEGORY_STATIC(LogAerotelicGradient, Log, All);

namespace
{
	using aerotelic::project_yaml::EntityType;
	namespace tripanel = aerotelic::tripanel;
	namespace galerkin = aerotelic::galerkin;
	using AerotelicAeroTrim::FCase;

	AAerotelicEntityActor* FindEntity(UAerotelicDocumentSubsystem* Doc, const FString& Name)
	{
		for (const TWeakObjectPtr<AAerotelicEntityActor>& W : Doc->GetEntities())
			if (W.IsValid() && W->EntityName == Name) return W.Get();
		return nullptr;
	}

	TArray<TSharedPtr<FJsonValue>> NumberArray(const std::vector<double>& V)
	{
		TArray<TSharedPtr<FJsonValue>> Out;
		for (double X : V) Out.Add(MakeShared<FJsonValueNumber>(std::isfinite(X) ? X : 0.0));
		return Out;
	}

	TArray<TSharedPtr<FJsonValue>> StringArray(const TArray<FString>& V)
	{
		TArray<TSharedPtr<FJsonValue>> Out;
		for (const FString& S : V) Out.Add(MakeShared<FJsonValueString>(S));
		return Out;
	}

	bool SaveJsonFile(const TSharedPtr<FJsonObject>& Obj, const FString& Path)
	{
		FString Text;
		const TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&Text);
		if (!FJsonSerializer::Serialize(Obj.ToSharedRef(), Writer)) return false;
		return FFileHelper::SaveStringToFile(Text, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
	}

	// A variable's path split as entities[name=<entity>].model.planform.<parameter>;
	// false for any other shape.
	bool SplitPlanformPath(const std::string& Path, std::string& OutEntity, std::string& OutParameter)
	{
		const std::string Head = "entities[name=";
		if (Path.rfind(Head, 0) != 0) return false;
		const size_t Close = Path.find(']', Head.size());
		if (Close == std::string::npos) return false;
		OutEntity = Path.substr(Head.size(), Close - Head.size());
		const std::string Mid = "].model.planform.";
		if (Path.compare(Close, Mid.size(), Mid) != 0) return false;
		OutParameter = Path.substr(Close + Mid.size());
		return !OutParameter.empty();
	}

	// One variable of the file as the commandlet sees it.
	struct FVariable
	{
		std::string Path;
		bool bActive = true;
		double Min = 0.0, Max = 0.0;
		bool bHasMin = false, bHasMax = false;
		bool bSupported = false;
		FString Reason;             // why not
		std::string Entity, Parameter;
		double Value = std::numeric_limits<double>::quiet_NaN();
		bool bHasValue = false;
	};
}

int32 UAerotelicGradientCommandlet::Main(const FString& Params)
{
	const double TStart = FPlatformTime::Seconds();
	UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
	if (Doc == nullptr)
	{
		UE_LOG(LogAerotelicGradient, Error, TEXT("no document subsystem"));
		return 1;
	}
	FString OptPath, Project, OutDir, EntitiesArg, MomentArg, GridArg;
	FParse::Value(*Params, TEXT("Optimization="), OptPath);
	FParse::Value(*Params, TEXT("GradientProject="), Project);
	FParse::Value(*Params, TEXT("Out="), OutDir);
	// -Grid=<json>: the wings' aero grids to PRESCRIBE (a baseline result.json,
	// whose "grids" field holds them, or that object on its own).
	FParse::Value(*Params, TEXT("Grid="), GridArg);
	// Comma-separated values: FParse::Value stops at a separator unless told not to.
	FParse::Value(*Params, TEXT("Entities="), EntitiesArg, /*bShouldStopOnSeparator*/ false);
	FParse::Value(*Params, TEXT("MomentReference="), MomentArg, /*bShouldStopOnSeparator*/ false);
	// Doubles by hand: FParse::Value's double overload read "32.992235" as 32.
	auto ParseDouble = [&](const TCHAR* Key, double& Out)
	{
		FString Text;
		if (FParse::Value(*Params, Key, Text, false) && !Text.IsEmpty()) Out = FCString::Atod(*Text);
	};
	double Alpha = 4.0, Beta = 0.0, WakeChords = 20.0, ReferenceArea = 0.0, ReferenceLength = 0.0;
	ParseDouble(TEXT("Alpha="), Alpha);
	ParseDouble(TEXT("Beta="), Beta);
	ParseDouble(TEXT("WakeChords="), WakeChords);
	// The references held FIXED across an optimisation's evaluations (the
	// driver passes the baseline's): the coefficients are then the forces per
	// dynamic pressure over one constant area, which is what the gradient
	// rows differentiate; left at 0 the project's own references are taken.
	ParseDouble(TEXT("ReferenceArea="), ReferenceArea);
	ParseDouble(TEXT("ReferenceLength="), ReferenceLength);
	// The DIMENSIONAL functionals (Matt, 2026-12-23: a lift constraint in
	// newtons, a pitching moment about the centre of gravity, no trim): the
	// equivalent airspeed (m/s) and the density (kg/m^3, sea level) give q.
	double Speed = 0.0, Density = 1.225;
	ParseDouble(TEXT("Speed="), Speed);
	ParseDouble(TEXT("Density="), Density);
	const bool bNoFuse = FParse::Param(*Params, TEXT("NoFuse"));
	// Without -Grid=, the wings' grids are harvested from a first (refined)
	// build and PRESCRIBED to the build that is solved, so that this result's
	// "grids" reproduce this very mesh when passed back; -NoFreezeGrid solves
	// the refined build itself (the project's own grid, as the app panels it).
	const bool bNoFreezeGrid = FParse::Param(*Params, TEXT("NoFreezeGrid"));
	if (OutDir.IsEmpty() || (OptPath.IsEmpty() && Project.IsEmpty()))
	{
		UE_LOG(LogAerotelicGradient, Error, TEXT("usage: -run=AerotelicGradient -Optimization=<yaml> -Out=<dir> [-GradientProject=<yaml>] [-Alpha=4] [-Beta=0] [-WakeChords=20] [-Entities=a,b] [-MomentReference=x,y,z|cg] [-NoFuse] [-ReferenceArea=S] [-ReferenceLength=L] [-Speed=V] [-Density=rho] [-Grid=<baseline result.json>] [-NoFreezeGrid]"));
		return 1;
	}
	OutDir = FPaths::ConvertRelativePathToFull(OutDir);
	IFileManager::Get().MakeDirectory(*OutDir, true);

	TSharedPtr<FJsonObject> Result = MakeShared<FJsonObject>();
	TArray<FString> Notes;
	auto Finish = [&](int32 Code, const FString& Error)
	{
		Result->SetBoolField(TEXT("ok"), Code == 0);
		Result->SetStringField(TEXT("error"), Error);
		Result->SetArrayField(TEXT("notes"), StringArray(Notes));
		Result->SetNumberField(TEXT("seconds"), FPlatformTime::Seconds() - TStart);
		SaveJsonFile(Result, FPaths::Combine(OutDir, TEXT("result.json")));
		if (!Error.IsEmpty()) { UE_LOG(LogAerotelicGradient, Error, TEXT("RESULT: %s"), *Error); }
		else { UE_LOG(LogAerotelicGradient, Display, TEXT("RESULT: gradient written to %s in %.0f s"), *OutDir, FPlatformTime::Seconds() - TStart); }
		return Code;
	};

	// ---- the optimisation file: the variables, and the project it names ----
	std::vector<FVariable> Variables;
	if (!OptPath.IsEmpty())
	{
		OptPath = FPaths::ConvertRelativePathToFull(OptPath);
		FString Text;
		if (!FFileHelper::LoadFileToString(Text, *OptPath)) return Finish(1, TEXT("could not read the optimisation file ") + OptPath);
		aerotelic::OptimizationSpec Spec;
		try
		{
			Spec = aerotelic::ReadOptimizationYaml(std::string(TCHAR_TO_UTF8(*Text)));
		}
		catch (const std::exception& E)
		{
			return Finish(1, FString::Printf(TEXT("the optimisation file could not be read: %s"), UTF8_TO_TCHAR(E.what())));
		}
		if (Project.IsEmpty() && !Spec.project.empty())
			Project = UTF8_TO_TCHAR(aerotelic::OptimizationResolvePath(std::string(TCHAR_TO_UTF8(*OptPath)), Spec.project).c_str());
		for (const aerotelic::OptimizationVariable& V : Spec.variables)
		{
			FVariable X;
			X.Path = V.path;
			X.bActive = V.active;
			X.bHasMin = V.HasMin(); X.bHasMax = V.HasMax();
			X.Min = V.min; X.Max = V.max;
			if (aerotelic::IsThicknessPath(V.path)) X.Reason = TEXT("a shell thickness: the inner sizing's variable, not the aero chain's");
			else if (!SplitPlanformPath(V.path, X.Entity, X.Parameter)) X.Reason = TEXT("not a wing planform parameter (placements, lengths of other bodies are not differentiated yet)");
			Variables.push_back(X);
		}
	}
	Result->SetStringField(TEXT("optimization"), OptPath);
	if (Project.IsEmpty()) return Finish(1, TEXT("no project: the optimisation file names none and -GradientProject= was not given"));
	Project = FPaths::ConvertRelativePathToFull(Project);
	Result->SetStringField(TEXT("project"), Project);
	Result->SetNumberField(TEXT("alpha_deg"), Alpha);
	Result->SetNumberField(TEXT("beta_deg"), Beta);

	UE_LOG(LogAerotelicGradient, Display, TEXT("opening %s"), *Project);
	if (!Doc->OpenProjectPath(Project, /*bAdopt*/ false)) return Finish(1, TEXT("could not open the project"));
	Doc->FlushPendingRebuilds();

	// ---- the entities and the set-up ----
	TArray<AAerotelicEntityActor*> Entities;
	if (!EntitiesArg.IsEmpty())
	{
		TArray<FString> Names;
		EntitiesArg.ParseIntoArray(Names, TEXT(","), true);
		for (FString N : Names)
		{
			N.TrimStartAndEndInline();
			AAerotelicEntityActor* E = FindEntity(Doc, N);
			if (E == nullptr) return Finish(1, TEXT("no entity named '") + N + TEXT("'"));
			Entities.Add(E);
		}
	}
	else
	{
		Entities = AerotelicAeroTrim::PanelableEntities();
	}
	if (Entities.Num() == 0) return Finish(1, TEXT("nothing to panel"));
	AerotelicAeroTrim::FSetup Setup;
	for (AAerotelicEntityActor* E : Entities) Setup.Entities.Add(E);
	Setup.bFuse = !bNoFuse;
	Setup.WakeChords = WakeChords;
	Setup.bSymmetry = AerotelicAeroTrim::DefaultSymmetry(Entities);
	Setup.Backend = AerotelicAeroTrim::EAeroBackend::Galerkin;
	Setup.bGradient = true;
	// The prescribed grids (the driver passes the baseline's result.json):
	// every evaluation of a run then lofts the same stations and ring
	// parameters, so the functionals are one function of the design and not
	// a comparison across two refinements.
	if (!GridArg.IsEmpty())
	{
		GridArg = FPaths::ConvertRelativePathToFull(GridArg);
		FString Text;
		if (!FFileHelper::LoadFileToString(Text, *GridArg)) return Finish(1, TEXT("-Grid=: could not read ") + GridArg);
		TSharedPtr<FJsonObject> Root;
		TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Text);
		if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid()) return Finish(1, TEXT("-Grid=: not a JSON object: ") + GridArg);
		TSharedPtr<FJsonObject> Grids = Root->HasTypedField<EJson::Object>(TEXT("grids")) ? Root->GetObjectField(TEXT("grids")) : Root;
		for (const TPair<FString, TSharedPtr<FJsonValue>>& Pair : Grids->Values)
		{
			const TSharedPtr<FJsonObject>* G = nullptr;
			if (!Pair.Value.IsValid() || !Pair.Value->TryGetObject(G) || G == nullptr || !G->IsValid()) continue;
			aerotelic::AeroLoftGrid Grid;
			const TArray<TSharedPtr<FJsonValue>>* U = nullptr;
			const TArray<TSharedPtr<FJsonValue>>* V = nullptr;
			if ((*G)->TryGetArrayField(TEXT("u"), U)) for (const TSharedPtr<FJsonValue>& X : *U) Grid.u.push_back(X->AsNumber());
			if ((*G)->TryGetArrayField(TEXT("v"), V)) for (const TSharedPtr<FJsonValue>& X : *V) Grid.v.push_back(X->AsNumber());
			if (!Grid.empty()) Setup.FrozenGrids.Add(Pair.Key, Grid);
		}
		if (Setup.FrozenGrids.Num() == 0) return Finish(1, TEXT("-Grid=: no wing grid (u, v arrays) in ") + GridArg);
		Notes.Add(FString::Printf(TEXT("aero grids prescribed from %s for %d wing(s)"), *GridArg, Setup.FrozenGrids.Num()));
	}
	AerotelicAeroTrim::DefaultReferences(Entities, Setup.ReferenceArea, Setup.ReferenceLength);
	if (ReferenceArea > 0.0) Setup.ReferenceArea = ReferenceArea;
	if (ReferenceLength > 0.0) Setup.ReferenceLength = ReferenceLength;
	// The mass report of the chosen entities: the weight the lift must carry
	// and the centre of gravity the pitching moment is taken about
	// (-MomentReference=cg). Reported every time so a run can watch both
	// drift with the design (they are held across a run by the driver).
	aerotelic::Vec3 MomentRef{ 0.0, 0.0, 0.0 };
	{
		double MassKg = 0.0;
		aerotelic::Vec3 Centre{ 0.0, 0.0, 0.0 };
		FString MassText;
		// Weighed once each: a boolean result stands for its operands, which
		// are in the list themselves (the mass report takes the list as given).
		TArray<AAerotelicEntityActor*> ForMass;
		for (AAerotelicEntityActor* E : Entities) if (E->GetEntityType() != EntityType::Boolean) ForMass.Add(E);
		const bool bHasMass = AerotelicAeroTrim::MassAndCentre(ForMass, Doc->GetUnits(), MassKg, Centre, MassText);
		Result->SetStringField(TEXT("mass_text"), MassText);
		Result->SetNumberField(TEXT("mass_kg"), MassKg);
		Result->SetNumberField(TEXT("weight_n"), MassKg * 9.80665);
		Result->SetArrayField(TEXT("mass_centre"), NumberArray({ Centre.x, Centre.y, Centre.z }));
		if (MomentArg.Equals(TEXT("cg"), ESearchCase::IgnoreCase))
		{
			if (!bHasMass) return Finish(1, TEXT("-MomentReference=cg: the chosen entities have no mass"));
			MomentRef = Centre;
		}
		else if (!MomentArg.IsEmpty())
		{
			TArray<FString> Parts;
			MomentArg.ParseIntoArray(Parts, TEXT(","), true);
			if (Parts.Num() == 3) MomentRef = { FCString::Atod(*Parts[0]), FCString::Atod(*Parts[1]), FCString::Atod(*Parts[2]) };
			else return Finish(1, TEXT("-MomentReference= takes x,y,z or cg"));
		}
	}
	Result->SetNumberField(TEXT("reference_area"), Setup.ReferenceArea);
	Result->SetNumberField(TEXT("reference_length"), Setup.ReferenceLength);
	Result->SetBoolField(TEXT("symmetry_plane"), Setup.bSymmetry);
	Result->SetArrayField(TEXT("moment_reference"), NumberArray({ MomentRef.x, MomentRef.y, MomentRef.z }));
	Result->SetNumberField(TEXT("length_to_si"), Doc->GetUnits().LengthToSI());
	Notes.Add(TEXT("the coefficients are at the solve's FIXED reference area and moment reference: a variable that changes the planform area changes S_ref too, and that is not in these derivatives (multiply by S_ref for the force per dynamic pressure, whose derivative these are)"));

	// The variables' entities must be wings among the pieces; their values
	// are read off the planform.
	for (FVariable& X : Variables)
	{
		if (!X.Reason.IsEmpty()) continue;
		AAerotelicEntityActor* E = FindEntity(Doc, UTF8_TO_TCHAR(X.Entity.c_str()));
		const aerotelic::WingModel* W = E != nullptr ? E->GetModelAs<aerotelic::WingModel>() : nullptr;
		if (E == nullptr || E->GetEntityType() != EntityType::Wing || W == nullptr) { X.Reason = TEXT("its entity is not a wing of this project"); continue; }
		double V = 0.0;
		if (!aerotelic::PlanformSpecValue(W->planform().Serialize(), X.Parameter, V)) { X.Reason = TEXT("the parameter is not one the planform sensitivity knows"); continue; }
		X.Value = V;
		X.bHasValue = true;
		X.bSupported = true;
	}

	// ---- the case: built with the gradient's records, solved with the adjoint ----
	TSharedPtr<FCase> C;
	galerkin::Sensitivity S;
	galerkin::Result Fwd;
	const double TBuild0 = FPlatformTime::Seconds();
	double TAdjoint = 0.0;
	try
	{
		if (Setup.FrozenGrids.Num() == 0 && !bNoFreezeGrid)
		{
			// The harvest: the refined build's grids, then the build to solve
			// on them (the one every later evaluation of a run reproduces).
			TSharedPtr<FCase> Probe = AerotelicAeroTrim::BuildCase(Setup, Alpha, Beta);
			for (const AerotelicAeroTrim::FGradientPiece& Piece : Probe->GradientPieces)
				if (Piece.bWing && !Piece.bMirror && Piece.Entity.IsValid() && !Piece.Grid.empty()) Setup.FrozenGrids.Add(Piece.Entity->EntityName, Piece.Grid);
			Notes.Add(FString::Printf(TEXT("the aero grids of %d wing(s) were harvested from a first, refined build and prescribed to the build solved (result.json's \"grids\": pass this file back with -Grid= to loft the same mesh; -NoFreezeGrid solves the refined build itself)"), Setup.FrozenGrids.Num()));
		}
		C = AerotelicAeroTrim::BuildCase(Setup, Alpha, Beta);
		const tripanel::Options Opt = AerotelicAeroTrim::SolveOptions(Setup, &MomentRef);
		galerkin::Options G;
		G.base = Opt;
		const double T0 = FPlatformTime::Seconds();
		S = galerkin::Adjoint(C->Bodies, C->Stream, G, &Fwd);
		TAdjoint = FPlatformTime::Seconds() - T0;
		C->MomentReference = Opt.moment_reference;
		C->bImagedSolve = Opt.symmetry_y.has_value();
		C->ReferenceAreaSolved = Opt.reference_area > 0.0 ? Opt.reference_area : 1.0;
		C->Sol = Fwd.solution;
		C->bSolved = true;
		AerotelicAeroTrim::Derive(*C, Setup.ReferenceLength);
	}
	catch (const std::exception& E)
	{
		return Finish(1, FString::Printf(TEXT("the case could not be built or solved: %s"), UTF8_TO_TCHAR(E.what())));
	}
	for (const FString& N : C->Notes) Notes.Add(N);
	for (const FString& W : C->Warnings) Notes.Add(TEXT("warning: ") + W);
	for (const std::string& N : C->Sol.notes) Notes.Add(UTF8_TO_TCHAR(N.c_str()));
	Result->SetStringField(TEXT("mesh_report"), C->MeshReport);
	Result->SetNumberField(TEXT("unknowns"), Fwd.unknowns);
	Result->SetNumberField(TEXT("triangles"), C->Triangles);
	Result->SetNumberField(TEXT("seconds_build"), TAdjoint > 0.0 ? (FPlatformTime::Seconds() - TBuild0) - TAdjoint : 0.0);
	Result->SetNumberField(TEXT("seconds_forward"), S.seconds_forward);
	Result->SetNumberField(TEXT("seconds_adjoint"), S.seconds_post + S.seconds_adjoint_solve + S.seconds_pair_loop);
	Result->SetNumberField(TEXT("adjoint_iterations"), S.adjoint_iterations);

	// ---- the geometry chain: per wing piece its planform Jacobian, placed ----
	const int32 NV = static_cast<int32>(Variables.size());
	const int32 NP = C->GradientPieces.Num();
	// A wing the case does not panel (left out by -Entities=) has no column.
	for (FVariable& X : Variables)
	{
		if (!X.bSupported) continue;
		bool bPaneled = false;
		for (int32 p = 0; p < NP; ++p)
		{
			const AerotelicAeroTrim::FGradientPiece& Piece = C->GradientPieces[p];
			if (Piece.bWing && Piece.Entity.IsValid() && std::string(TCHAR_TO_UTF8(*Piece.Entity->EntityName)) == X.Entity) bPaneled = true;
		}
		if (!bPaneled) { X.bSupported = false; X.Reason = TEXT("its wing is not among the paneled entities"); }
	}
	// d(placed vertices of piece)/d(variable), empty where the piece does not depend on it.
	std::vector<std::vector<std::vector<aerotelic::Vec3>>> DPiece(NP, std::vector<std::vector<aerotelic::Vec3>>(NV));
	const double TGeom0 = FPlatformTime::Seconds();
	int32 WingsDifferentiated = 0;
	for (int32 p = 0; p < NP; ++p)
	{
		const AerotelicAeroTrim::FGradientPiece& Piece = C->GradientPieces[p];
		if (!Piece.bWing || !Piece.Entity.IsValid()) continue;
		AAerotelicEntityActor* E = Piece.Entity.Get();
		const aerotelic::WingModel* W = E->GetModelAs<aerotelic::WingModel>();
		if (W == nullptr) continue;
		const std::string EntityName = TCHAR_TO_UTF8(*E->EntityName);
		std::vector<std::string> ParamsHere;
		std::vector<int32> VarIndex;
		for (int32 v = 0; v < NV; ++v)
		{
			if (Variables[v].bSupported && Variables[v].Entity == EntityName) { ParamsHere.push_back(Variables[v].Parameter); VarIndex.push_back(v); }
		}
		if (ParamsHere.empty()) continue;
		aerotelic::WingMeshJacobian J;
		try
		{
			J = aerotelic::WingAeroMeshSensitivity(*W, ParamsHere, E->DisplayTolerance(), nullptr, 0.05, Setup.FrozenGrids.Find(E->EntityName));
		}
		catch (const std::exception& Ex)
		{
			return Finish(1, FString::Printf(TEXT("%s: the planform sensitivity failed: %s"), *E->EntityName, UTF8_TO_TCHAR(Ex.what())));
		}
		for (const std::string& N : J.notes) Notes.Add(E->EntityName + TEXT(": ") + UTF8_TO_TCHAR(N.c_str()));
		// The differentiated mesh must be the one the case was built on.
		if (J.mesh.vertices.size() != Piece.ModelMesh.vertices.size())
			return Finish(1, FString::Printf(TEXT("%s: the sensitivity's aero copy has %d vertices, the case's %d"), *E->EntityName, (int32)J.mesh.vertices.size(), (int32)Piece.ModelMesh.vertices.size()));
		double Worst = 0.0;
		for (size_t i = 0; i < J.mesh.vertices.size(); ++i) Worst = std::max(Worst, aerotelic::Length(J.mesh.vertices[i] - Piece.ModelMesh.vertices[i]));
		if (Worst > 1e-9) return Finish(1, FString::Printf(TEXT("%s: the sensitivity's aero copy differs from the case's by %.2e"), *E->EntityName, Worst));
		if (J.uncovered > 0) Notes.Add(FString::Printf(TEXT("%s: %d vertices of the aero copy are not on a loft ring and carry no derivative"), *E->EntityName, J.uncovered));
		Notes.Add(FString::Printf(TEXT("%s: planform Jacobian over %d parameter(s), %d vertices%s, value mismatch %.1e"), *E->EntityName, (int32)ParamsHere.size(), (int32)J.mesh.vertices.size(), Piece.bMirror ? TEXT(" (the reflected copy)") : TEXT(""), J.max_value_mismatch));
		++WingsDifferentiated;
		// Through the placement (and the mirror): affine, so the derivative is
		// the placed perturbed mesh less the placed mesh, exactly.
		for (size_t k = 0; k < ParamsHere.size(); ++k)
		{
			aerotelic::TriMesh Moved;
			Moved.vertices.resize(J.mesh.vertices.size());
			for (size_t i = 0; i < J.mesh.vertices.size(); ++i) Moved.vertices[i] = J.mesh.vertices[i] + J.d_vertex[k][i];
			AerotelicMeshing::PlaceMesh(Moved, Piece.Transform);
			if (Piece.bMirror) E->ReflectMesh(Moved);
			std::vector<aerotelic::Vec3>& D = DPiece[p][VarIndex[k]];
			D.resize(Moved.vertices.size());
			for (size_t i = 0; i < Moved.vertices.size(); ++i) D[i] = Moved.vertices[i] - Piece.PlacedMesh.vertices[i];
		}
	}

	// ---- through the fuses to the solved bodies ----
	const int32 NB = static_cast<int32>(C->Bodies.size());
	std::vector<std::vector<std::vector<aerotelic::Vec3>>> DBody(NB, std::vector<std::vector<aerotelic::Vec3>>(NV));
	int32 UnknownProvenance = 0;
	for (int32 b = 0; b < NB; ++b)
	{
		if (b >= static_cast<int32>(C->GradientBodyPieces.size()) || C->GradientBodyPieces[b].empty()) continue;
		const std::vector<int32>& Members = C->GradientBodyPieces[b];
		static const std::vector<AerotelicAeroTrim::FGradientFuseStep> kNoSteps;
		const std::vector<AerotelicAeroTrim::FGradientFuseStep>& Steps = b < static_cast<int32>(C->GradientFuses.size()) ? C->GradientFuses[b] : kNoSteps;
		for (int32 v = 0; v < NV; ++v)
		{
			if (!Variables[v].bSupported) continue;
			bool bAny = false;
			for (int32 m : Members) if (!DPiece[m][v].empty()) bAny = true;
			if (!bAny) continue;
			std::vector<aerotelic::Vec3> Cur = DPiece[Members[0]][v];
			if (Cur.empty()) Cur.assign(C->GradientPieces[Members[0]].PlacedMesh.vertices.size(), aerotelic::Vec3{ 0.0, 0.0, 0.0 });
			for (const AerotelicAeroTrim::FGradientFuseStep& Step : Steps)
			{
				std::vector<aerotelic::Vec3> DB = DPiece[Step.Piece][v];
				if (DB.empty()) DB.assign(Step.B.vertices.size(), aerotelic::Vec3{ 0.0, 0.0, 0.0 });
				int Unknown = 0;
				try
				{
					Cur = aerotelic::MeshBooleanDerivative(Step.A, Step.B, Step.Provenance, Cur, DB, &Unknown);
				}
				catch (const std::exception& Ex)
				{
					return Finish(1, FString::Printf(TEXT("body %d: the fuse's chain rule failed: %s"), b, UTF8_TO_TCHAR(Ex.what())));
				}
				UnknownProvenance += Unknown;
			}
			if (Cur.size() != C->Bodies[b].mesh.vertices.size())
				return Finish(1, FString::Printf(TEXT("body %d: the chain's vertex count %d is not the body's %d"), b, (int32)Cur.size(), (int32)C->Bodies[b].mesh.vertices.size()));
			DBody[b][v] = std::move(Cur);
		}
	}
	if (UnknownProvenance > 0) Notes.Add(FString::Printf(TEXT("%d fused vertices without a provenance formula (refinement points) carry no derivative"), UnknownProvenance));
	Result->SetNumberField(TEXT("seconds_geometry"), FPlatformTime::Seconds() - TGeom0);
	Result->SetNumberField(TEXT("wings_differentiated"), WingsDifferentiated);

	// ---- the contraction: dJ/dp = sum over bodies and input vertices ----
	const int32 NF = static_cast<int32>(S.names.size());
	std::vector<std::vector<double>> Grad(NF, std::vector<double>(NV, 0.0));
	for (int32 f = 0; f < NF; ++f)
	{
		for (int32 v = 0; v < NV; ++v)
		{
			if (!Variables[v].bSupported) continue;
			double Sum = 0.0;
			for (int32 b = 0; b < NB; ++b)
			{
				const std::vector<aerotelic::Vec3>& D = DBody[b][v];
				if (D.empty() || b >= static_cast<int32>(S.d_input_vertex[f].size())) continue;
				const std::vector<aerotelic::Vec3>& A = S.d_input_vertex[f][b];
				const size_t n = std::min(A.size(), D.size());
				for (size_t i = 0; i < n; ++i) Sum += aerotelic::Dot(A[i], D[i]);
			}
			Grad[f][v] = Sum;
		}
	}
	auto IndexOf = [&](const char* Name) { for (int32 f = 0; f < NF; ++f) if (S.names[f] == Name) return f; return -1; };
	const int32 iFx = IndexOf("CFx"), iFy = IndexOf("CFy"), iFz = IndexOf("CFz"), iMx = IndexOf("CMx"), iMy = IndexOf("CMy"), iMz = IndexOf("CMz");

	// ---- the output ----
	TArray<TSharedPtr<FJsonValue>> Functionals;
	auto AddFunctional = [&](const FString& Name, double Value, const std::vector<double>& Row, const FString& What)
	{
		TSharedPtr<FJsonObject> J = MakeShared<FJsonObject>();
		J->SetStringField(TEXT("name"), Name);
		J->SetStringField(TEXT("description"), What);
		J->SetNumberField(TEXT("value"), std::isfinite(Value) ? Value : 0.0);
		J->SetArrayField(TEXT("gradient"), NumberArray(Row));
		Functionals.Add(MakeShared<FJsonValueObject>(J));
	};
	for (int32 f = 0; f < NF; ++f) AddFunctional(UTF8_TO_TCHAR(S.names[f].c_str()), S.values[f], Grad[f], TEXT("body axes, the solve's own"));
	// Wind-axis combinations: linear in the body-axis rows.
	auto Combine = [&](const aerotelic::Vec3& Dir, int32 ix, int32 iy, int32 iz, double Scale, double& OutValue)
	{
		std::vector<double> Row(NV, 0.0);
		OutValue = 0.0;
		if (ix < 0 || iy < 0 || iz < 0) return Row;
		OutValue = (Dir.x * S.values[ix] + Dir.y * S.values[iy] + Dir.z * S.values[iz]) * Scale;
		for (int32 v = 0; v < NV; ++v) Row[v] = (Dir.x * Grad[ix][v] + Dir.y * Grad[iy][v] + Dir.z * Grad[iz][v]) * Scale;
		return Row;
	};
	const double Chord = Setup.ReferenceLength > 0.0 ? Setup.ReferenceLength : 1.0;
	double V = 0.0;
	std::vector<double> Row;
	Row = Combine(C->LiftDir, iFx, iFy, iFz, 1.0, V); AddFunctional(TEXT("CL"), V, Row, TEXT("lift coefficient from the pressures (wind axes)"));
	Row = Combine(C->Stream, iFx, iFy, iFz, 1.0, V); AddFunctional(TEXT("CD_pressure"), V, Row, TEXT("pressure drag along the stream"));
	Row = Combine(C->SideDir, iFx, iFy, iFz, 1.0, V); AddFunctional(TEXT("CY"), V, Row, TEXT("side force"));
	Row = Combine(C->Stream, iMx, iMy, iMz, 1.0 / Chord, V); AddFunctional(TEXT("C_roll"), V, Row, TEXT("rolling moment about the stream, per reference length"));
	Row = Combine(C->SideDir, iMx, iMy, iMz, 1.0 / Chord, V); AddFunctional(TEXT("Cm"), V, Row, TEXT("pitching moment about the moment reference, per reference length"));
	Row = Combine(C->LiftDir, iMx, iMy, iMz, 1.0 / Chord, V); AddFunctional(TEXT("Cn"), V, Row, TEXT("yawing moment, per reference length"));
	// Dimensional, with -Speed=: q = rho V^2 / 2 (SI), the solve's reference
	// area and length in SI. The coefficients' denominators are constants
	// of the run, so these rows are the coefficient rows scaled.
	if (Speed > 0.0)
	{
		const double k = Doc->GetUnits().LengthToSI();
		const double q = 0.5 * Density * Speed * Speed;
		const double Sref = Setup.ReferenceArea * k * k, Lref = Setup.ReferenceLength * k;
		Result->SetNumberField(TEXT("speed_mps"), Speed);
		Result->SetNumberField(TEXT("density"), Density);
		Result->SetNumberField(TEXT("q_pa"), q);
		Result->SetNumberField(TEXT("reference_area_si"), Sref);
		Result->SetNumberField(TEXT("reference_length_si"), Lref);
		auto Scaled = [&](const aerotelic::Vec3& Dir, int32 ix, int32 iy, int32 iz, double Factor, const FString& Name, const FString& What)
		{
			double Val = 0.0;
			std::vector<double> R = Combine(Dir, ix, iy, iz, Factor, Val);
			AddFunctional(Name, Val, R, What);
		};
		Scaled(C->LiftDir, iFx, iFy, iFz, q * Sref, TEXT("Lift_N"), TEXT("lift from the pressures, newtons"));
		Scaled(C->Stream, iFx, iFy, iFz, q * Sref, TEXT("Drag_pressure_N"), TEXT("pressure drag along the stream, newtons"));
		Scaled(C->SideDir, iMx, iMy, iMz, q * Sref, TEXT("My_Nm"), TEXT("pitching moment about the moment reference (the centre of gravity with -MomentReference=cg), newton metres, nose up positive"));
		const int32 iW = IndexOf("CL_wake"), iD = IndexOf("CDi_trefftz");
		if (iW >= 0) { std::vector<double> R(NV); for (int32 v = 0; v < NV; ++v) R[v] = Grad[iW][v] * q * Sref; AddFunctional(TEXT("Lift_wake_N"), S.values[iW] * q * Sref, R, TEXT("lift from the shed circulation, newtons")); }
		if (iD >= 0) { std::vector<double> R(NV); for (int32 v = 0; v < NV; ++v) R[v] = Grad[iD][v] * q * Sref; AddFunctional(TEXT("Drag_induced_N"), S.values[iD] * q * Sref, R, TEXT("Trefftz-plane induced drag, newtons")); }
	}
	Result->SetArrayField(TEXT("functionals"), Functionals);

	TArray<TSharedPtr<FJsonValue>> Vars;
	for (const FVariable& X : Variables)
	{
		TSharedPtr<FJsonObject> J = MakeShared<FJsonObject>();
		J->SetStringField(TEXT("path"), UTF8_TO_TCHAR(X.Path.c_str()));
		J->SetBoolField(TEXT("active"), X.bActive);
		J->SetBoolField(TEXT("supported"), X.bSupported);
		if (!X.Reason.IsEmpty()) J->SetStringField(TEXT("reason"), X.Reason);
		if (X.bHasValue) J->SetNumberField(TEXT("value"), X.Value);
		if (X.bHasMin) J->SetNumberField(TEXT("min"), X.Min);
		if (X.bHasMax) J->SetNumberField(TEXT("max"), X.Max);
		if (X.bSupported) { J->SetStringField(TEXT("entity"), UTF8_TO_TCHAR(X.Entity.c_str())); J->SetStringField(TEXT("parameter"), UTF8_TO_TCHAR(X.Parameter.c_str())); }
		Vars.Add(MakeShared<FJsonValueObject>(J));
	}
	Result->SetArrayField(TEXT("variables"), Vars);

	TArray<TSharedPtr<FJsonValue>> Bodies;
	for (int32 b = 0; b < NB; ++b)
	{
		TSharedPtr<FJsonObject> J = MakeShared<FJsonObject>();
		J->SetStringField(TEXT("name"), UTF8_TO_TCHAR(C->Bodies[b].name.c_str()));
		J->SetNumberField(TEXT("vertices"), (double)C->Bodies[b].mesh.vertices.size());
		J->SetNumberField(TEXT("triangles"), (double)C->Bodies[b].mesh.triangles.size());
		J->SetNumberField(TEXT("fuse_steps"), b < static_cast<int32>(C->GradientFuses.size()) ? (double)C->GradientFuses[b].size() : 0.0);
		Bodies.Add(MakeShared<FJsonValueObject>(J));
	}
	Result->SetArrayField(TEXT("bodies"), Bodies);
	// The wings' aero grids as built (prescribed or refined): a later
	// evaluation passes this file back with -Grid= to loft the same ones.
	{
		TSharedPtr<FJsonObject> Grids = MakeShared<FJsonObject>();
		for (const AerotelicAeroTrim::FGradientPiece& Piece : C->GradientPieces)
		{
			if (!Piece.bWing || Piece.bMirror || !Piece.Entity.IsValid() || Piece.Grid.empty()) continue;
			TSharedPtr<FJsonObject> G = MakeShared<FJsonObject>();
			G->SetArrayField(TEXT("u"), NumberArray(Piece.Grid.u));
			G->SetArrayField(TEXT("v"), NumberArray(Piece.Grid.v));
			G->SetBoolField(TEXT("prescribed"), Setup.FrozenGrids.Contains(Piece.Entity->EntityName));
			Grids->SetObjectField(Piece.Entity->EntityName, G);
		}
		Result->SetObjectField(TEXT("grids"), Grids);
	}
	{
		TSharedPtr<FJsonObject> Coefs = MakeShared<FJsonObject>();
		Coefs->SetNumberField(TEXT("CL"), C->CL);
		Coefs->SetNumberField(TEXT("CD_pressure"), C->CD);
		Coefs->SetNumberField(TEXT("Cm"), C->Cm);
		if (C->Sol.lift_from_wake.has_value()) Coefs->SetNumberField(TEXT("CL_wake"), *C->Sol.lift_from_wake);
		Coefs->SetNumberField(TEXT("CDi_trefftz"), Fwd.induced_drag_trefftz);
		Result->SetObjectField(TEXT("coefficients"), Coefs);
	}
	return Finish(0, FString());
}
