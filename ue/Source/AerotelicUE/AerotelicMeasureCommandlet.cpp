#include "AerotelicMeasureCommandlet.h"

#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "HAL/FileManager.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"

#include "Entity/AerotelicDocumentSubsystem.h"
#include "Entity/AerotelicEntityActor.h"
#include "Entity/AerotelicAeroTrim.h"

#include "aerotelic/tri_panel.hpp"
#include "aerotelic/wing_measure.hpp"
#include "aerotelic/wing_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

DEFINE_LOG_CATEGORY_STATIC(LogAerotelicMeasure, Log, All);

namespace
{
	using aerotelic::project_yaml::EntityType;
	namespace tripanel = aerotelic::tripanel;
	using AerotelicAeroTrim::FCase;

	AAerotelicEntityActor* FindEntity(UAerotelicDocumentSubsystem* Doc, const FString& Name)
	{
		for (const TWeakObjectPtr<AAerotelicEntityActor>& W : Doc->GetEntities())
			if (W.IsValid() && W->EntityName == Name) return W.Get();
		return nullptr;
	}

	TArray<TSharedPtr<FJsonValue>> NumberArray(const TArray<double>& V)
	{
		TArray<TSharedPtr<FJsonValue>> Out;
		for (double X : V) Out.Add(MakeShared<FJsonValueNumber>(std::isfinite(X) ? X : 0.0));
		return Out;
	}

	FString JsonText(const TSharedPtr<FJsonObject>& Obj)
	{
		FString Text;
		const TSharedRef<TJsonWriter<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>> Writer = TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Text);
		FJsonSerializer::Serialize(Obj.ToSharedRef(), Writer);
		return Text;
	}

	// The configuration's lift per unit span along y, binned (as the range
	// evaluation writes it): l/q per unit length, project units.
	void SpanLoadingJson(const FCase& C, int32 NBins, const TSharedPtr<FJsonObject>& Into)
	{
		double YLo = 1e300, YHi = -1e300;
		for (const tripanel::Body& B : C.Bodies) for (const aerotelic::Vec3& V : B.mesh.vertices) { YLo = std::min(YLo, V.y); YHi = std::max(YHi, V.y); }
		if (C.bImagedSolve) { const double A = std::max(std::fabs(YLo), std::fabs(YHi)); YLo = -A; YHi = A; }
		if (!(YHi > YLo)) return;
		std::vector<double> Edges;
		for (int32 k = 0; k <= NBins; ++k) Edges.push_back(YLo + (YHi - YLo) * k / NBins);
		const std::vector<aerotelic::Vec3> Bins = tripanel::BinnedLoads(C.Sol, { 0.0, 1.0, 0.0 }, Edges, C.bImagedSolve);
		const double Dy = (YHi - YLo) / NBins;
		TArray<double> Y, L;
		for (int32 k = 0; k < NBins; ++k)
		{
			Y.Add(YLo + (k + 0.5) * Dy);
			L.Add(aerotelic::Dot(Bins[k], C.LiftDir) / Dy);
		}
		TSharedPtr<FJsonObject> J = MakeShared<FJsonObject>();
		J->SetNumberField(TEXT("y_min"), YLo);
		J->SetNumberField(TEXT("y_max"), YHi);
		J->SetArrayField(TEXT("y"), NumberArray(Y));
		J->SetArrayField(TEXT("l_over_q"), NumberArray(L));
		Into->SetObjectField(TEXT("span_loading"), J);
	}

	// One solve of the wing alone at alpha; nullptr with the error filled on failure.
	TSharedPtr<FCase> SolveAt(AerotelicAeroTrim::FSetup& S, double AlphaDeg, FString& Error)
	{
		TSharedPtr<FCase> C;
		try
		{
			C = AerotelicAeroTrim::BuildCase(S, AlphaDeg, 0.0);
			const tripanel::Options Opt = AerotelicAeroTrim::SolveOptions(S);
			AerotelicAeroTrim::SolveCaseNow(*C, Opt);
			AerotelicAeroTrim::Derive(*C, S.ReferenceLength);
		}
		catch (const std::exception& E)
		{
			Error = UTF8_TO_TCHAR(E.what());
			return nullptr;
		}
		return C;
	}

	TSharedPtr<FJsonObject> CaseJson(const FCase& C)
	{
		TSharedPtr<FJsonObject> J = MakeShared<FJsonObject>();
		J->SetNumberField(TEXT("alpha_deg"), C.AlphaDeg);
		J->SetNumberField(TEXT("CL"), C.CL);
		// A backend without a wake (MachLine) leaves it unset; TJsonWriter would write an invalid NaN token.
		if (C.Sol.lift_from_wake.has_value()) J->SetNumberField(TEXT("CL_wake"), *C.Sol.lift_from_wake);
		J->SetNumberField(TEXT("CD_pressure"), C.CD);
		J->SetNumberField(TEXT("Cm_origin"), C.Cm);
		J->SetNumberField(TEXT("C_roll"), C.Cl); // not "Cl": FJsonObject keys are case-insensitive and it would overwrite CL
		J->SetNumberField(TEXT("Cp_min"), C.CpMin);
		J->SetNumberField(TEXT("Cp_max"), C.CpMax);
		J->SetNumberField(TEXT("triangles"), C.Triangles);
		J->SetNumberField(TEXT("unknowns"), C.Sol.unknowns);
		J->SetNumberField(TEXT("seconds"), C.Sol.seconds_influence + C.Sol.seconds_solve);
		J->SetBoolField(TEXT("imaged"), C.bImagedSolve);
		TArray<TSharedPtr<FJsonValue>> Notes;
		for (const FString& N : C.Notes) Notes.Add(MakeShared<FJsonValueString>(N));
		for (const FString& W : C.Warnings) Notes.Add(MakeShared<FJsonValueString>(TEXT("warning: ") + W));
		for (const std::string& N : C.Sol.notes) Notes.Add(MakeShared<FJsonValueString>(UTF8_TO_TCHAR(N.c_str())));
		J->SetArrayField(TEXT("notes"), Notes);
		return J;
	}
}

int32 UAerotelicMeasureCommandlet::Main(const FString& Params)
{
	const double TStart = FPlatformTime::Seconds();
	UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
	if (Doc == nullptr)
	{
		UE_LOG(LogAerotelicMeasure, Error, TEXT("no document subsystem"));
		return 1;
	}

	FString ProjectPath;
	FParse::Value(*Params, TEXT("MeasureProject="), ProjectPath);
	FString EntityName, OutDir;
	FParse::Value(*Params, TEXT("Entity="), EntityName);
	FParse::Value(*Params, TEXT("Out="), OutDir);
	const bool bPanel = FParse::Param(*Params, TEXT("Panel"));
	double Alpha = 4.0;
	FParse::Value(*Params, TEXT("Alpha="), Alpha);
	int32 NBins = 40;
	FParse::Value(*Params, TEXT("Bins="), NBins);
	NBins = FMath::Clamp(NBins, 4, 400);
	if (ProjectPath.IsEmpty() || EntityName.IsEmpty())
	{
		UE_LOG(LogAerotelicMeasure, Error, TEXT("usage: -run=AerotelicMeasure -MeasureProject=<yaml> -Entity=<wing> [-Out=<dir>] [-Panel] [-Alpha=4] [-Bins=40]"));
		return 1;
	}
	if (OutDir.IsEmpty()) OutDir = FPaths::GetPath(ProjectPath);
	OutDir = FPaths::ConvertRelativePathToFull(OutDir);
	IFileManager::Get().MakeDirectory(*OutDir, true);

	UE_LOG(LogAerotelicMeasure, Display, TEXT("opening %s"), *ProjectPath);
	if (!Doc->OpenProjectPath(ProjectPath, /*bAdopt*/ false))
	{
		UE_LOG(LogAerotelicMeasure, Error, TEXT("could not open %s"), *ProjectPath);
		return 1;
	}
	Doc->FlushPendingRebuilds();

	AAerotelicEntityActor* E = FindEntity(Doc, EntityName);
	if (E == nullptr || E->GetEntityType() != EntityType::Wing)
	{
		TArray<FString> Wings;
		for (const TWeakObjectPtr<AAerotelicEntityActor>& W : Doc->GetEntities())
			if (W.IsValid() && W->GetEntityType() == EntityType::Wing) Wings.Add(W->EntityName);
		UE_LOG(LogAerotelicMeasure, Error, TEXT("no wing entity named '%s' (wings in this project: %s)"), *EntityName, *FString::Join(Wings, TEXT(", ")));
		return 1;
	}
	const aerotelic::WingModel* W = E->GetModelAs<aerotelic::WingModel>();
	if (W == nullptr)
	{
		UE_LOG(LogAerotelicMeasure, Error, TEXT("'%s' has no wing model"), *EntityName);
		return 1;
	}

	// The geometry, from the core.
	const std::vector<aerotelic::NamedMesh>& Meshes = E->GetLastMeshes();
	aerotelic::WingMeasurement M = aerotelic::MeasureWing(*W, &Meshes);
	if (Meshes.empty()) M.notes.push_back("the entity has no built bodies (the build failed or was refused; see the log)");

	std::vector<std::pair<std::string, std::string>> Extra;
	{
		TSharedPtr<FJsonObject> Meta = MakeShared<FJsonObject>();
		Meta->SetStringField(TEXT("project"), ProjectPath);
		Meta->SetStringField(TEXT("entity"), EntityName);
		Meta->SetNumberField(TEXT("length_to_si"), Doc->GetUnits().LengthToSI());
		Meta->SetBoolField(TEXT("mirror"), E->IsMirrored());
		const FVector T = E->GetActorTransform().GetTranslation();
		TArray<double> Tr = { T.X, T.Y, T.Z };
		Meta->SetArrayField(TEXT("translation_world"), NumberArray(Tr));
		Extra.emplace_back("meta", TCHAR_TO_UTF8(*JsonText(Meta)));
	}

	// The aerodynamics, optional: the wing alone at alpha and alpha + 2.
	if (bPanel)
	{
		TSharedPtr<FJsonObject> P = MakeShared<FJsonObject>();
		TArray<AAerotelicEntityActor*> Es;
		Es.Add(E);
		AerotelicAeroTrim::FSetup S;
		S.Entities.Add(E);
		S.bFuse = true;
		S.WakeChords = 20.0;
		S.Backend = Doc->GetAeroBackend();   // AEROTELIC_AERO_BACKEND=machline
		S.bSymmetry = AerotelicAeroTrim::DefaultSymmetry(Es);
		AerotelicAeroTrim::DefaultReferences(Es, S.ReferenceArea, S.ReferenceLength);
		P->SetNumberField(TEXT("reference_area"), S.ReferenceArea);
		P->SetNumberField(TEXT("reference_length"), S.ReferenceLength);
		P->SetBoolField(TEXT("symmetry_plane"), S.bSymmetry);
		FString Err;
		const double T0 = FPlatformTime::Seconds();
		TSharedPtr<FCase> C0 = SolveAt(S, Alpha, Err);
		if (C0.IsValid())
		{
			P->SetObjectField(TEXT("at_alpha"), CaseJson(*C0));
			SpanLoadingJson(*C0, NBins, P);
			TSharedPtr<FCase> C1 = SolveAt(S, Alpha + 2.0, Err);
			if (C1.IsValid())
			{
				P->SetObjectField(TEXT("at_alpha_plus_2"), CaseJson(*C1));
				const double Slope = (C1->CL - C0->CL) / 2.0;
				P->SetNumberField(TEXT("CL_alpha_per_deg"), Slope);
				P->SetNumberField(TEXT("CL_alpha_per_rad"), Slope * 180.0 / PI);
				if (C0->Sol.lift_from_wake.has_value() && C1->Sol.lift_from_wake.has_value())
					P->SetNumberField(TEXT("CL_alpha_wake_per_rad"), (*C1->Sol.lift_from_wake - *C0->Sol.lift_from_wake) / 2.0 * 180.0 / PI);
				// Zero-lift angle from the two points.
				if (std::fabs(Slope) > 1e-9) P->SetNumberField(TEXT("alpha_zero_lift_deg"), Alpha - C0->CL / Slope);
			}
			else P->SetStringField(TEXT("error_second_solve"), Err);
		}
		else P->SetStringField(TEXT("error"), Err);
		P->SetNumberField(TEXT("seconds"), FPlatformTime::Seconds() - T0);
		Extra.emplace_back("panel", TCHAR_TO_UTF8(*JsonText(P)));
	}

	{
		TSharedPtr<FJsonObject> Run = MakeShared<FJsonObject>();
		Run->SetNumberField(TEXT("seconds"), FPlatformTime::Seconds() - TStart);
		Run->SetBoolField(TEXT("ok"), true);
		Extra.emplace_back("run", TCHAR_TO_UTF8(*JsonText(Run)));
	}

	const std::string Json = aerotelic::WingMeasurementToJson(M, Extra);
	const FString OutPath = FPaths::Combine(OutDir, TEXT("measure.json"));
	if (!FFileHelper::SaveStringToFile(FString(UTF8_TO_TCHAR(Json.c_str())), *OutPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
	{
		UE_LOG(LogAerotelicMeasure, Error, TEXT("could not write %s"), *OutPath);
		return 1;
	}
	UE_LOG(LogAerotelicMeasure, Display, TEXT("RESULT: '%s' span %.4g area %.4g AR %.3f MAC %.4g; %d bodies; written to %s in %.1f s"),
		*EntityName, M.span, M.area, M.aspect_ratio, M.mac, (int32)M.bodies.size(), *OutPath, FPlatformTime::Seconds() - TStart);
	return 0;
}
