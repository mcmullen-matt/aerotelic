#include "AerotelicRangeEvalCommandlet.h"

#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "HAL/FileManager.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"

#include "Dialogs/FeaCaseState.h"
#include "Entity/AerotelicDocumentSubsystem.h"
#include "Entity/AerotelicEntityActor.h"
#include "Entity/AerotelicBooleanModel.h"
#include "Entity/AerotelicAeroTrim.h"
#include "Entity/AerotelicAeroLoads.h"
#include "Entity/AerotelicStructuralFea.h"

#include "aerotelic/aero_trim.hpp"
#include "aerotelic/fuselage_model.hpp"
#include "aerotelic/load_cases.hpp"
#include "aerotelic/structure_plan.hpp"
#include "aerotelic/tri_panel.hpp"
#include "aerotelic/wing_model.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

DEFINE_LOG_CATEGORY_STATIC(LogAerotelicRangeEval, Log, All);

namespace
{
	using aerotelic::project_yaml::EntityType;
	namespace aero = aerotelic::aero;
	namespace tripanel = aerotelic::tripanel;
	using AerotelicAeroTrim::FCase;

	// ---- JSON helpers ----

	TSharedPtr<FJsonObject> LoadJsonFile(const FString& Path)
	{
		FString Text;
		if (!FFileHelper::LoadFileToString(Text, *Path)) return nullptr;
		TSharedPtr<FJsonObject> Obj;
		const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Text);
		if (!FJsonSerializer::Deserialize(Reader, Obj)) return nullptr;
		return Obj;
	}

	double NumberOr(const TSharedPtr<FJsonObject>& Obj, const TCHAR* Field, double Default)
	{
		double V = Default;
		if (Obj.IsValid() && Obj->HasTypedField<EJson::Number>(Field)) Obj->TryGetNumberField(Field, V);
		return V;
	}

	FString StringOr(const TSharedPtr<FJsonObject>& Obj, const TCHAR* Field, const FString& Default)
	{
		FString V = Default;
		if (Obj.IsValid() && Obj->HasTypedField<EJson::String>(Field)) Obj->TryGetStringField(Field, V);
		return V;
	}

	TSharedPtr<FJsonObject> ObjectOr(const TSharedPtr<FJsonObject>& Obj, const TCHAR* Field)
	{
		if (!Obj.IsValid() || !Obj->HasTypedField<EJson::Object>(Field)) return nullptr;
		return Obj->GetObjectField(Field);
	}

	TArray<TSharedPtr<FJsonValue>> NumberArray(const TArray<double>& V)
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

	// ---- the scene ----

	AAerotelicEntityActor* FindEntity(UAerotelicDocumentSubsystem* Doc, const FString& Name)
	{
		for (const TWeakObjectPtr<AAerotelicEntityActor>& W : Doc->GetEntities())
			if (W.IsValid() && W->EntityName == Name) return W.Get();
		return nullptr;
	}

	std::string Utf8(const FString& S) { return std::string(TCHAR_TO_UTF8(*S)); }

	// The largest wing's planform area (both halves) in SI -- the V-n
	// diagram's reference area (Matt, 2026-12-02), distinct from the sum of
	// all lifting surfaces that the aero coefficients use.
	double LargestWingAreaSI(const TArray<AAerotelicEntityActor*>& Entities, const aerotelic::UnitSystem& Units)
	{
		const double Scale = AAerotelicEntityActor::GetModelScale();
		double Largest = 0.0;
		for (AAerotelicEntityActor* E : Entities)
		{
			if (E == nullptr || E->GetEntityType() != EntityType::Wing) continue;
			const aerotelic::WingModel* W = E->GetModelAs<aerotelic::WingModel>();
			if (W == nullptr) continue;
			Largest = std::max(Largest, W->planform().PlanformArea() * Scale * Scale);
		}
		return Largest * Units.AreaToSI();
	}

	// A lifting surface's geometry for the tail-volume coefficients, all in the
	// PROJECT full-scale frame (the replica model scale divided back out), so a
	// coefficient formed from these is dimensionless and scale-independent. area
	// is the planform area counting a mirrored surface's two halves (a single
	// centreline fin -- a vertical surface -- is halved, because PlanformArea()
	// always doubles and a fin has no mirror image). x_ac is the chord-weighted
	// quarter-chord of the MAC placed into the world/replica frame then put back
	// into project units -- the same frame as MassAndCentre's centre.
	struct FSurfaceGeom
	{
		bool bOk = false;
		bool bVertical = false;   // span axis ~ world z (a fin)
		double Area = 0.0;        // project units^2
		double Mac = 0.0;         // project units
		double Span = 0.0;        // both halves, project units
		double XAc = 0.0;         // quarter-chord-MAC x, project units
	};

	FSurfaceGeom SurfaceGeom(AAerotelicEntityActor* E)
	{
		FSurfaceGeom G;
		if (E == nullptr) return G;
		const aerotelic::WingModel* W = E->GetModelAs<aerotelic::WingModel>();
		if (W == nullptr) return G;
		const double Scale = AAerotelicEntityActor::GetModelScale();
		const aerotelic::Planform& P = W->planform();
		const aerotelic::MacGeometry Mac = aerotelic::ComputeMacGeometry(P);
		const FVector SpanAxis = E->GetActorTransform().TransformVectorNoScale(FVector(0.0, 1.0, 0.0)).GetSafeNormal();
		G.bVertical = FMath::Abs(SpanAxis.Z) > FMath::Abs(SpanAxis.Y);
		const FVector QcWorld = E->GetActorTransform().TransformPosition(FVector(Mac.qc_x, Mac.qc_y, Mac.qc_z));
		G.XAc = (Scale > 1e-9) ? (QcWorld.X / Scale) : QcWorld.X;   // world/replica -> project units
		G.Mac = Mac.mac;
		G.Span = P.Span();
		double Area = P.PlanformArea();              // both halves
		if (G.bVertical) Area *= 0.5;                // a single centreline fin is counted once
		G.Area = Area;
		G.bOk = true;
		return G;
	}

	// ---- the design: the wing's planform anchored on its quarter-chord line ----

	aerotelic::NurbsSpec PolylineCurve(const std::vector<double>& Etas, const std::vector<double>& Values)
	{
		// Degree 1 through every pole (interior knots at the inner etas): the
		// form my_drone's own trailing edge is written in.
		aerotelic::NurbsSpec S;
		S.degree = 1;
		std::vector<std::vector<double>> Rows;
		std::vector<double> Knots;
		for (size_t i = 0; i < Etas.size(); ++i)
		{
			Rows.push_back({ Etas[i], Values[i] });
			if (i > 0 && i + 1 < Etas.size()) Knots.push_back(Etas[i]);
		}
		S.poles = aerotelic::Mat::FromRows(Rows);
		S.weights = std::vector<double>(Etas.size(), 1.0);
		S.interior_knots = Knots;
		return S;
	}

	// Chord multipliers linear in eta from root to tip, the quarter-chord
	// line kept, the semi-span scaled, twist pole increments added.
	bool ApplyWingDesign(UAerotelicDocumentSubsystem* Doc, AAerotelicEntityActor* Actor, double SpanScale, double ChordRoot, double ChordTip,
		const TArray<double>& TwistAdd, const TSharedPtr<FJsonObject>& Structure, FString& OutError, FString& OutNote)
	{
		const aerotelic::WingModel* M = Actor->GetModelAs<aerotelic::WingModel>();
		if (M == nullptr) { OutError = TEXT("not a wing"); return false; }
		aerotelic::WingModelSpec Spec = M->Serialize();
		const bool bPlanform = !FMath::IsNearlyEqual(SpanScale, 1.0) || !FMath::IsNearlyEqual(ChordRoot, 1.0) || !FMath::IsNearlyEqual(ChordTip, 1.0)
			|| TwistAdd.ContainsByPredicate([](double V) { return FMath::Abs(V) > 1e-12; });
		if (bPlanform)
		{
			const std::vector<double> Etas{ 0.0, 0.5, 1.0 };
			std::vector<double> XLe, XTe;
			for (double Eta : Etas)
			{
				const aerotelic::Mat Q = M->planform().AirfoilCoordsToXyz(Eta, aerotelic::Mat::FromRows({ { 0.25, 0.0 } }));
				const double XQc = Q(0, 0);
				const double Mult = ChordRoot + (ChordTip - ChordRoot) * Eta;
				const double C = M->planform().ChordAt(Eta) * Mult;
				XLe.push_back(XQc - 0.25 * C);
				XTe.push_back(XQc + 0.75 * C);
			}
			aerotelic::PlanformSpec& P = Spec.planform;
			P.type = "nurbs";
			P.semi_span *= SpanScale;
			P.le_curve = PolylineCurve(Etas, XLe);
			P.te_curve = PolylineCurve(Etas, XTe);
			// Twist: increments on the poles after the root (a 3-pole curve:
			// mid and tip; a 2-pole curve: the tip alone).
			const int32 NPoles = P.twist_curve.poles.rows();
			for (int32 k = 0; k < TwistAdd.Num(); ++k)
			{
				const int32 Pole = NPoles - TwistAdd.Num() + k;
				if (Pole >= 1 && Pole < NPoles) P.twist_curve.poles(Pole, 1) += TwistAdd[k];
			}
			OutNote += FString::Printf(TEXT("%s: semi-span %.4f, chords %.4f / %.4f / %.4f, twist poles"), *Actor->EntityName, P.semi_span, XTe[0] - XLe[0], XTe[1] - XLe[1], XTe[2] - XLe[2]);
			for (int32 i = 0; i < NPoles; ++i) OutNote += FString::Printf(TEXT(" %.3f"), P.twist_curve.poles(i, 1));
			OutNote += TEXT("; ");
		}
		bool bStructure = false;
		if (Structure.IsValid())
		{
			const double Ribs = NumberOr(Structure, TEXT("ribs"), -1.0);
			if (Ribs > 0.0 && Ribs != Spec.structure.ribs.thickness) { Spec.structure.ribs.thickness = Ribs; bStructure = true; }
			if (const TSharedPtr<FJsonObject> Spars = ObjectOr(Structure, TEXT("spars")))
			{
				const double All = NumberOr(Spars, TEXT("*"), -1.0);
				for (aerotelic::WingSparSpec& Sp : Spec.structure.spars)
				{
					double T = NumberOr(Spars, UTF8_TO_TCHAR(Sp.name.c_str()), -1.0);
					if (T <= 0.0) T = All;
					if (T > 0.0 && T != Sp.thickness) { Sp.thickness = T; bStructure = true; }
				}
			}
		}
		if (!bPlanform && !bStructure) return true;   // nothing to rebuild
		try
		{
			aerotelic::WingModel Draft(Spec);
			Draft.mesh = M->mesh;
			// The chord must stay positive; a structure fault (a spar through
			// a flap's pocket) is tolerated as the application tolerates it --
			// the wing builds without that element and says so in its notes.
			Draft.RequirePositiveChord();
			if (!Doc->ApplyEntityModel(Actor, Draft, OutError)) return false;
		}
		catch (const std::exception& E)
		{
			OutError = UTF8_TO_TCHAR(E.what());
			return false;
		}
		return true;
	}

	bool ApplyFuselageStructure(UAerotelicDocumentSubsystem* Doc, AAerotelicEntityActor* Actor, const TSharedPtr<FJsonObject>& Structure, FString& OutError)
	{
		const aerotelic::FuselageModel* M = Actor->GetModelAs<aerotelic::FuselageModel>();
		if (M == nullptr) { OutError = TEXT("not a fuselage"); return false; }
		aerotelic::FuselageSpec Spec = M->Serialize();
		bool bChanged = false;
		const double Frames = NumberOr(Structure, TEXT("frames"), -1.0);
		if (Frames > 0.0 && Frames != Spec.structure.frames.thickness) { Spec.structure.frames.thickness = Frames; bChanged = true; }
		const double Stringers = NumberOr(Structure, TEXT("stringers"), -1.0);
		if (Stringers > 0.0) for (aerotelic::FrameStringerSpec& S : Spec.structure.stringers) if (S.thickness != Stringers) { S.thickness = Stringers; bChanged = true; }
		if (!bChanged) return true;
		try
		{
			aerotelic::FuselageModel Draft(Spec);
			Draft.mesh = M->mesh;
			if (!Doc->ApplyEntityModel(Actor, Draft, OutError)) return false;
		}
		catch (const std::exception& E)
		{
			OutError = UTF8_TO_TCHAR(E.what());
			return false;
		}
		return true;
	}

	// ---- the trim, driven synchronously (the Boolean probe's loop) ----

	struct FTrimOut
	{
		bool bOk = false;            // a best state exists
		bool bConverged = false;
		FString Note;
		TSharedPtr<FCase> Best;
		double CLRequired = 0.0, Q = 0.0, Weight = 0.0, AreaSI = 0.0;
		double LiftError = 0.0, Residual = 0.0;
		int32 Solves = 0, Iterations = 0, Jacobians = 0;
		TArray<FString> History;
	};

	FTrimOut RunTrim(const AerotelicAeroTrim::FSetup& S, const AerotelicAeroTrim::FCondition& Cond, const aerotelic::UnitSystem& Units)
	{
		FTrimOut Out;
		Out.Weight = Cond.MassKg * 9.80665;
		Out.Q = aero::DynamicPressure(Cond.Density, Cond.Speed);
		Out.AreaSI = (S.ReferenceArea > 0.0 ? S.ReferenceArea : 1.0) * Units.AreaToSI();
		Out.CLRequired = aero::RequiredLiftCoefficient(Cond.LoadFactor, Out.Weight, Out.Q, Out.AreaSI);
		UE_LOG(LogAerotelicRangeEval, Display, TEXT("trim '%s': n = %g at %g m/s (q = %.4g Pa); mass %.4g kg about (%.4f, %.4f, %.4f); S_ref %.5g m2; C_L required %.5f; control %s from alpha %.3f / delta %.3f; |C_m| tolerance %.4f"),
			*Cond.Name, Cond.LoadFactor, Cond.Speed, Out.Q, Cond.MassKg, Cond.MassCentre.x, Cond.MassCentre.y, Cond.MassCentre.z, Out.AreaSI, Out.CLRequired,
			Cond.Control.IsSet() ? *Cond.Control.Label : TEXT("none"), Cond.Alpha0, Cond.Delta0, Cond.TolCm);

		aero::TrimDriver::Settings TS;
		TS.CL_target = Out.CLRequired;
		TS.control = Cond.Control.IsSet();
		TS.tolerance = { Cond.TolCLFraction, Cond.TolCLFloor, Cond.TolCm };
		TS.step = Cond.Step;
		TS.max_step_deg = Cond.MaxStepDeg;
		TS.jacobian_move_deg = Cond.JacobianMoveDeg;
		TS.stall_ratio = Cond.StallRatio;
		TS.max_iterations = Cond.MaxIterations;
		TS.max_jacobians = Cond.MaxJacobians;
		aero::TrimDriver D(TS, Cond.Alpha0, Cond.Delta0);

		const AerotelicAeroTrim::FControl* Ctl = Cond.Control.IsSet() ? &Cond.Control : nullptr;
		const tripanel::Options Opt = AerotelicAeroTrim::SolveOptions(S, &Cond.MassCentre);
		TSharedPtr<FCase> Last;
		TMap<FString, TSharedPtr<FCase>> Solved;   // every healthy state by "alpha/delta", for Best
		auto Key = [](double A, double Dl) { return FString::Printf(TEXT("%.6f/%.6f"), A, Dl); };
		auto SolveAt = [&](double AlphaDeg, double DeltaDeg) -> TSharedPtr<FCase>
		{
			TSharedPtr<FCase> C;
			const double T0 = FPlatformTime::Seconds();
			try
			{
				C = AerotelicAeroTrim::BuildCase(S, AlphaDeg, 0.0, Ctl, DeltaDeg);
				AerotelicAeroTrim::SolveCaseNow(*C, Opt);
			}
			catch (const std::exception& E)
			{
				UE_LOG(LogAerotelicRangeEval, Error, TEXT("  solve failed at alpha %g, delta %g: %s"), AlphaDeg, DeltaDeg, UTF8_TO_TCHAR(E.what()));
				Out.Note = FString::Printf(TEXT("solve failed at alpha %g, delta %g: %s"), AlphaDeg, DeltaDeg, UTF8_TO_TCHAR(E.what()));
				return nullptr;
			}
			AerotelicAeroTrim::Derive(*C, S.ReferenceLength);
			++Out.Solves;
			const double CLw = C->Sol.lift_from_wake.value_or(0.0);
			const double Res = aero::ResidualNorm({ C->AlphaDeg, C->DeltaDeg, C->CL, C->Cm }, Out.CLRequired, TS.control, TS.tolerance);
			const FString Line = FString::Printf(TEXT("solve %d at alpha %8.4f, delta %8.4f: C_L %9.5f (wake %9.5f), C_D %8.5f, C_Df %8.5f, C_m %9.5f, residual %7.2f tol; %d unknowns, %.1f s"),
				Out.Solves, C->AlphaDeg, C->DeltaDeg, C->CL, CLw, C->CD, C->CDf, C->Cm, Res, C->Sol.unknowns, FPlatformTime::Seconds() - T0);
			UE_LOG(LogAerotelicRangeEval, Display, TEXT("  %s"), *Line);
			Out.History.Add(Line);
			if (Cond.WakeCheckFraction > 0.0 && C->Sol.lift_from_wake.has_value())
			{
				const double Band = FMath::Max(Cond.WakeCheckFraction * FMath::Abs(CLw), Cond.WakeCheckFloor);
				if (FMath::Abs(C->CL - CLw) > Band)
				{
					UE_LOG(LogAerotelicRangeEval, Warning, TEXT("    NOT AN OPERATING POINT: pressures C_L %.4f against wake %.4f (band %.4f)"), C->CL, CLw, Band);
					Out.Note = FString::Printf(TEXT("not an operating point at alpha %.3f / delta %.3f: pressures C_L %.4f against wake %.4f"), C->AlphaDeg, C->DeltaDeg, C->CL, CLw);
					return nullptr;
				}
			}
			Solved.Add(Key(C->AlphaDeg, C->DeltaDeg), C);
			return C;
		};

		using Ask = aero::TrimDriver::Ask;
		while (Out.Solves < 40)
		{
			const Ask A = D.Next();
			if (A == Ask::Done || A == Ask::Failed) break;
			if (A == Ask::Derivatives)
			{
				TSharedPtr<FCase> Base = D.BaseAlreadySolved() && Last.IsValid() ? Last : SolveAt(D.BaseState().alpha_deg, D.BaseState().delta_deg);
				TSharedPtr<FCase> AStep = Base.IsValid() ? SolveAt(D.StepAlphaState().alpha_deg, D.StepAlphaState().delta_deg) : nullptr;
				TSharedPtr<FCase> DStep;
				if (TS.control && AStep.IsValid()) DStep = SolveAt(D.StepDeltaState().alpha_deg, D.StepDeltaState().delta_deg);
				if (!Base.IsValid() || !AStep.IsValid() || (TS.control && !DStep.IsValid()))
				{
					if (!D.HasBest()) D.Fail("a state of the derivative set could not be solved");
					break;
				}
				auto P = [](const FCase& C) { return aero::TrimPoint{ C.AlphaDeg, C.DeltaDeg, C.CL, C.Cm }; };
				Last = Base;
				D.FeedDerivatives(P(*Base), P(*AStep), DStep.IsValid() ? P(*DStep) : P(*Base));
				const aero::TrimJacobian& J = D.Jacobian();
				UE_LOG(LogAerotelicRangeEval, Display, TEXT("  Jacobian: dC_L/dalpha %.5f, dC_m/dalpha %.5f, dC_L/ddelta %.5f, dC_m/ddelta %.5f per degree"), J.dCL_dalpha, J.dCm_dalpha, J.dCL_ddelta, J.dCm_ddelta);
			}
			else
			{
				TSharedPtr<FCase> C = SolveAt(D.NextState().alpha_deg, D.NextState().delta_deg);
				if (!C.IsValid())
				{
					if (!D.HasBest()) D.Fail("the corrected state could not be solved");
					break;
				}
				Last = C;
				D.FeedState({ C->AlphaDeg, C->DeltaDeg, C->CL, C->Cm });
			}
		}
		Out.Iterations = D.Iterations();
		Out.Jacobians = D.Jacobians();
		if (D.Next() == Ask::Failed || !D.HasBest())
		{
			if (Out.Note.IsEmpty()) Out.Note = UTF8_TO_TCHAR(D.Note().c_str());
			UE_LOG(LogAerotelicRangeEval, Error, TEXT("trim '%s': NO TRIM after %d solves: %s"), *Cond.Name, Out.Solves, *Out.Note);
			return Out;
		}
		const aero::TrimPoint& B = D.Best();
		TSharedPtr<FCase>* Found = Solved.Find(Key(B.alpha_deg, B.delta_deg));
		if (Found == nullptr)
		{
			Out.Note = TEXT("the best iterate's solved state was not kept");
			return Out;
		}
		Out.Best = *Found;
		Out.bOk = true;
		Out.bConverged = D.Trimmed();
		Out.LiftError = D.BestLiftErrorFraction();
		Out.Residual = D.BestNorm();
		if (Out.Note.IsEmpty() && !D.Note().empty()) Out.Note = UTF8_TO_TCHAR(D.Note().c_str());
		UE_LOG(LogAerotelicRangeEval, Display, TEXT("trim '%s': %s -- alpha %.4f, delta %.4f, C_L %.5f against %.5f (%+.2f%%), C_m %.5f, residual %.2f; %d corrections, %d Jacobians, %d solves"),
			*Cond.Name, Out.bConverged ? TEXT("TRIMMED") : TEXT("not converged"), B.alpha_deg, B.delta_deg, B.CL, Out.CLRequired, 100.0 * Out.LiftError, B.Cm, Out.Residual, Out.Iterations, Out.Jacobians, Out.Solves);
		return Out;
	}

	TSharedPtr<FJsonObject> TrimJson(const FTrimOut& T)
	{
		TSharedPtr<FJsonObject> J = MakeShared<FJsonObject>();
		J->SetBoolField(TEXT("ok"), T.bOk);
		J->SetBoolField(TEXT("converged"), T.bConverged);
		J->SetStringField(TEXT("note"), T.Note);
		J->SetNumberField(TEXT("cl_required"), T.CLRequired);
		J->SetNumberField(TEXT("q"), T.Q);
		J->SetNumberField(TEXT("weight"), T.Weight);
		J->SetNumberField(TEXT("area_si"), T.AreaSI);
		J->SetNumberField(TEXT("lift_error"), T.LiftError);
		J->SetNumberField(TEXT("residual"), T.Residual);
		J->SetNumberField(TEXT("solves"), T.Solves);
		J->SetNumberField(TEXT("iterations"), T.Iterations);
		J->SetNumberField(TEXT("jacobians"), T.Jacobians);
		if (T.Best.IsValid())
		{
			const FCase& C = *T.Best;
			J->SetNumberField(TEXT("alpha"), C.AlphaDeg);
			J->SetNumberField(TEXT("delta"), C.DeltaDeg);
			J->SetNumberField(TEXT("cl"), C.CL);
			J->SetNumberField(TEXT("cl_wake"), C.Sol.lift_from_wake.value_or(0.0));
			J->SetNumberField(TEXT("cm"), C.Cm);
			J->SetNumberField(TEXT("cd_pressure"), C.CD);
			J->SetNumberField(TEXT("cd_friction"), C.CDf);
			J->SetNumberField(TEXT("cd_total"), C.CDtotal);
			J->SetNumberField(TEXT("l_over_d_panel"), std::isfinite(C.LoverD) ? C.LoverD : 0.0);
			J->SetNumberField(TEXT("unknowns"), C.Sol.unknowns);
			J->SetNumberField(TEXT("triangles"), C.Triangles);
			TArray<TSharedPtr<FJsonValue>> Shares;
			for (int32 s = 0; s < C.Shares.Num() && s < C.ByBody.Num(); ++s)
			{
				TSharedPtr<FJsonObject> Sh = MakeShared<FJsonObject>();
				Sh->SetStringField(TEXT("name"), C.Shares[s].Name);
				Sh->SetNumberField(TEXT("cl"), C.ByBody[s].CL);
				Sh->SetNumberField(TEXT("cd_pressure"), C.ByBody[s].CD);
				Sh->SetNumberField(TEXT("cd_friction"), C.ByBody[s].CDf);
				Sh->SetNumberField(TEXT("cm"), C.ByBody[s].Cm);
				Sh->SetNumberField(TEXT("laminar_fraction"), C.ByBody[s].LaminarFraction);
				Shares.Add(MakeShared<FJsonValueObject>(Sh));
			}
			J->SetArrayField(TEXT("shares"), Shares);
			TArray<FString> Notes;
			for (const std::string& N : C.Sol.notes) Notes.Add(UTF8_TO_TCHAR(N.c_str()));
			J->SetArrayField(TEXT("solver_notes"), StringArray(Notes));
			J->SetArrayField(TEXT("warnings"), StringArray(C.Warnings));
		}
		J->SetArrayField(TEXT("history"), StringArray(T.History));
		return J;
	}

	// The configuration's lift per unit span along y, binned (the Span
	// Loading tab's "All bodies" view): l/q per unit length, project units,
	// over the whole span (the image included when the plane was on).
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

	TSharedPtr<FJsonObject> FeaJson(const AerotelicStructuralFea::FResult& R, const FString& JobDir, const FString& Error, double Seconds)
	{
		TSharedPtr<FJsonObject> J = MakeShared<FJsonObject>();
		J->SetBoolField(TEXT("ok"), Error.IsEmpty());
		J->SetStringField(TEXT("error"), Error);
		J->SetStringField(TEXT("job_dir"), JobDir);
		J->SetNumberField(TEXT("seconds"), Seconds);
		if (!Error.IsEmpty()) return J;
		J->SetNumberField(TEXT("mass"), R.Mass);
		J->SetNumberField(TEXT("mass_structure"), R.MassStructure);
		J->SetNumberField(TEXT("mass_items"), R.MassItems);
		J->SetNumberField(TEXT("nodes"), R.Nodes);
		J->SetNumberField(TEXT("dofs"), R.Dofs);
		J->SetNumberField(TEXT("load_factor_at_cg"), R.LoadFactorAtCg);
		J->SetBoolField(TEXT("balanced"), R.bBalanced);
		J->SetNumberField(TEXT("balance_error"), R.BalanceError);
		J->SetNumberField(TEXT("max_von_mises"), R.MaxVonMises);
		J->SetNumberField(TEXT("max_displacement"), R.MaxDisplacement);
		J->SetArrayField(TEXT("natural_frequencies"), NumberArray(R.NaturalFrequencies));
		J->SetArrayField(TEXT("warnings"), StringArray(R.Warnings));
		TArray<TSharedPtr<FJsonValue>> Entries, Ks, Dvs;
		for (const AerotelicStructuralFea::FEntryResult& E : R.Entries)
		{
			TSharedPtr<FJsonObject> O = MakeShared<FJsonObject>();
			O->SetNumberField(TEXT("region"), E.Region);
			O->SetStringField(TEXT("label"), E.Label);
			O->SetStringField(TEXT("kind"), E.Kind);
			O->SetNumberField(TEXT("max_von_mises"), E.MaxVonMises);
			O->SetNumberField(TEXT("allowable"), E.Allowable);
			O->SetNumberField(TEXT("margin"), E.Margin);
			O->SetNumberField(TEXT("mass"), E.Mass);
			Entries.Add(MakeShared<FJsonValueObject>(O));
		}
		for (const AerotelicStructuralFea::FResult::FSensitivity& S : R.Sensitivities)
		{
			if (S.Function != TEXT("ks_failure")) continue;
			TSharedPtr<FJsonObject> O = MakeShared<FJsonObject>();
			O->SetStringField(TEXT("component"), S.Component);
			O->SetNumberField(TEXT("region"), S.Region);
			O->SetNumberField(TEXT("value"), S.Value);
			Ks.Add(MakeShared<FJsonValueObject>(O));
		}
		for (const AerotelicStructuralFea::FResult::FDesignVariable& D : R.DesignVariables)
		{
			TSharedPtr<FJsonObject> O = MakeShared<FJsonObject>();
			O->SetStringField(TEXT("component"), D.Component);
			O->SetNumberField(TEXT("region"), D.Region);
			O->SetStringField(TEXT("kind"), D.Kind);
			O->SetNumberField(TEXT("thickness"), D.Thickness);
			Dvs.Add(MakeShared<FJsonValueObject>(O));
		}
		J->SetArrayField(TEXT("entries"), Entries);
		J->SetArrayField(TEXT("ks"), Ks);
		J->SetArrayField(TEXT("design_variables"), Dvs);
		return J;
	}
}

int32 UAerotelicRangeEvalCommandlet::Main(const FString& Params)
{
	const double TStart = FPlatformTime::Seconds();
	UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
	if (Doc == nullptr)
	{
		UE_LOG(LogAerotelicRangeEval, Error, TEXT("no document subsystem"));
		return 1;
	}
	FString Project = FPaths::Combine(FPaths::ProjectDir(), TEXT("Projects"), TEXT("my_drone.yaml"));
	FParse::Value(*Params, TEXT("RangeProject="), Project);
	FString DesignPath, OutDir;
	FParse::Value(*Params, TEXT("Design="), DesignPath);
	FParse::Value(*Params, TEXT("Out="), OutDir);
	if (OutDir.IsEmpty())
	{
		UE_LOG(LogAerotelicRangeEval, Error, TEXT("-Out=<directory> is required"));
		return 1;
	}
	OutDir = FPaths::ConvertRelativePathToFull(OutDir);
	IFileManager::Get().MakeDirectory(*OutDir, true);
	const bool bNoFea = FParse::Param(*Params, TEXT("NoFea"));
	const bool bNoCruise = FParse::Param(*Params, TEXT("NoCruise"));
	int32 Modes = 3;
	FParse::Value(*Params, TEXT("Modes="), Modes);

	TSharedPtr<FJsonObject> Design = DesignPath.IsEmpty() ? MakeShared<FJsonObject>() : LoadJsonFile(DesignPath);
	if (!Design.IsValid())
	{
		UE_LOG(LogAerotelicRangeEval, Error, TEXT("could not read the design %s"), *DesignPath);
		return 1;
	}
	TSharedPtr<FJsonObject> Result = MakeShared<FJsonObject>();
	Result->SetStringField(TEXT("project"), Project);
	Result->SetStringField(TEXT("design"), DesignPath);
	auto Finish = [&](int32 Code, const FString& Error)
	{
		Result->SetBoolField(TEXT("ok"), Code == 0);
		Result->SetStringField(TEXT("error"), Error);
		Result->SetNumberField(TEXT("seconds"), FPlatformTime::Seconds() - TStart);
		SaveJsonFile(Result, FPaths::Combine(OutDir, TEXT("result.json")));
		if (!Error.IsEmpty())
		{
			UE_LOG(LogAerotelicRangeEval, Error, TEXT("RESULT: %s"), *Error);
		}
		else
		{
			UE_LOG(LogAerotelicRangeEval, Display, TEXT("RESULT: evaluation written to %s in %.0f s"), *OutDir, FPlatformTime::Seconds() - TStart);
		}
		return Code;
	};

	UE_LOG(LogAerotelicRangeEval, Display, TEXT("opening %s"), *Project);
	if (!Doc->OpenProjectPath(Project, /*bAdopt*/ false)) return Finish(1, TEXT("could not open the project"));
	Doc->FlushPendingRebuilds();

	// ---- 1. the design ----
	FString Note;
	{
		FString Error;
		if (const TSharedPtr<FJsonObject> Wing = ObjectOr(Design, TEXT("wing")))
		{
			AAerotelicEntityActor* A = FindEntity(Doc, StringOr(Wing, TEXT("entity"), TEXT("Wing")));
			if (A == nullptr) return Finish(1, TEXT("the design's wing is not in the project"));
			TArray<double> Twist{ NumberOr(Wing, TEXT("twist_add_mid"), 0.0), NumberOr(Wing, TEXT("twist_add_tip"), 0.0) };
			if (!ApplyWingDesign(Doc, A, NumberOr(Wing, TEXT("span_scale"), 1.0), NumberOr(Wing, TEXT("chord_scale_root"), 1.0), NumberOr(Wing, TEXT("chord_scale_tip"), 1.0), Twist, ObjectOr(Wing, TEXT("structure")), Error, Note))
				return Finish(1, TEXT("the wing design could not be applied: ") + Error);
		}
		if (const TSharedPtr<FJsonObject> Ht = ObjectOr(Design, TEXT("ht")))
		{
			AAerotelicEntityActor* A = FindEntity(Doc, StringOr(Ht, TEXT("entity"), TEXT("HT")));
			if (A == nullptr) return Finish(1, TEXT("the design's tailplane is not in the project"));
			const double Scale = NumberOr(Ht, TEXT("chord_scale"), 1.0);
			TArray<double> Twist{ NumberOr(Ht, TEXT("twist_add_tip"), 0.0) };
			if (!ApplyWingDesign(Doc, A, NumberOr(Ht, TEXT("span_scale"), 1.0), Scale, Scale, Twist, ObjectOr(Ht, TEXT("structure")), Error, Note))
				return Finish(1, TEXT("the tailplane design could not be applied: ") + Error);
		}
		// Other wings' structures (the fin, the booms): thicknesses only.
		if (const TSharedPtr<FJsonObject> Wings = ObjectOr(Design, TEXT("wing_structures")))
		{
			for (const auto& KV : Wings->Values)
			{
				const FString Key(*KV.Key);
				AAerotelicEntityActor* A = FindEntity(Doc, Key);
				if (A == nullptr || A->GetEntityType() != EntityType::Wing || KV.Value->Type != EJson::Object) continue;
				if (!ApplyWingDesign(Doc, A, 1.0, 1.0, 1.0, {}, KV.Value->AsObject(), Error, Note))
					return Finish(1, FString::Printf(TEXT("the structure of %s could not be applied: %s"), *Key, *Error));
			}
		}
		if (const TSharedPtr<FJsonObject> Frames = ObjectOr(Design, TEXT("frame_structures")))
		{
			for (const auto& KV : Frames->Values)
			{
				const FString Key(*KV.Key);
				AAerotelicEntityActor* A = FindEntity(Doc, Key);
				if (A == nullptr || A->GetEntityType() != EntityType::Fuselage || KV.Value->Type != EJson::Object) continue;
				if (!ApplyFuselageStructure(Doc, A, KV.Value->AsObject(), Error))
					return Finish(1, FString::Printf(TEXT("the structure of %s could not be applied: %s"), *Key, *Error));
			}
		}
		// Skins: "<entity>/<body>": thickness (project units), or
		// {"thickness": t, "like": "<entity>/<body>"} to give a body that has
		// no material the material of another (my_drone's booms and cowlings
		// carry none, and a fused body with an unmaterialled piece is left out
		// of the FEA and the weight).
		if (const TSharedPtr<FJsonObject> Skins = ObjectOr(Design, TEXT("skins")))
		{
			auto StructureOf = [&](const FString& Key, aerotelic::BodyStructure& Out, AAerotelicEntityActor** OutActor, FString& OutBody) -> bool
			{
				FString Entity;
				if (!Key.Split(TEXT("/"), &Entity, &OutBody)) { Entity = Key; OutBody.Empty(); }
				AAerotelicEntityActor* A = FindEntity(Doc, Entity);
				if (A == nullptr) return false;
				const aerotelic::BodyStructure* Cur = A->GetBodyStructure(OutBody);
				if (Cur == nullptr) return false;
				Out = *Cur;
				if (OutActor) *OutActor = A;
				return true;
			};
			for (const auto& KV : Skins->Values)
			{
				const FString Key(*KV.Key);
				aerotelic::BodyStructure BS;
				AAerotelicEntityActor* A = nullptr;
				FString Body;
				if (!StructureOf(Key, BS, &A, Body)) return Finish(1, FString::Printf(TEXT("skin '%s': no such entity or body"), *Key));
				double T = -1.0;
				if (KV.Value->Type == EJson::Number) T = KV.Value->AsNumber();
				else if (KV.Value->Type == EJson::Object)
				{
					const TSharedPtr<FJsonObject> O = KV.Value->AsObject();
					T = NumberOr(O, TEXT("thickness"), -1.0);
					const FString Like = StringOr(O, TEXT("like"), FString());
					if (!Like.IsEmpty() && !BS.material.IsStructural())
					{
						aerotelic::BodyStructure Ref;
						FString RefBody;
						if (!StructureOf(Like, Ref, nullptr, RefBody)) return Finish(1, FString::Printf(TEXT("skin '%s': no reference body '%s'"), *Key, *Like));
						BS.material = Ref.material;
						if (T <= 0.0) T = Ref.skin_thickness;
						Note += FString::Printf(TEXT("%s given the material of %s; "), *Key, *Like);
					}
				}
				if (T > 0.0) BS.skin_thickness = T;
				const aerotelic::BodyStructure* Cur = A->GetBodyStructure(Body);
				if (Cur != nullptr && Cur->skin_thickness == BS.skin_thickness && Cur->material.name == BS.material.name && Cur->material.density == BS.material.density) continue;
				if (!A->SetBodyStructure(Body, BS)) return Finish(1, FString::Printf(TEXT("skin '%s' could not be set"), *Key));
			}
		}
		UE_LOG(LogAerotelicRangeEval, Display, TEXT("design applied: %s rebuilding..."), *Note);
		Doc->FlushPendingRebuilds();
		Result->SetStringField(TEXT("design_note"), Note);
	}

	// ---- 2. the airframe: the boolean result, its weight, the references ----
	const FString BoolName = StringOr(Design, TEXT("boolean"), TEXT("BoolOp 1"));
	AAerotelicEntityActor* Bool = FindEntity(Doc, BoolName);
	if (Bool == nullptr || Bool->GetEntityType() != EntityType::Boolean) return Finish(1, FString::Printf(TEXT("no boolean result '%s' in the project"), *BoolName));
	const FAerotelicBooleanModel* BM = Bool->GetModelAs<FAerotelicBooleanModel>();
	TArray<AAerotelicEntityActor*> Panelable, ForMass;
	ForMass.Add(Bool);
	for (const FAerotelicBooleanOperand& Op : BM->Operands)
		if (Op.Entity.IsValid() && AerotelicAeroTrim::IsPanelable(Op.Entity->GetEntityType())) Panelable.AddUnique(Op.Entity.Get());
	if (Panelable.Num() == 0) return Finish(1, TEXT("nothing of the boolean can be paneled"));
	const int32 NBodies = Bool->GetBodies().Num();
	TArray<FString> BodyNames;
	for (const FAerotelicBody& B : Bool->GetBodies()) BodyNames.Add(B.Name);
	UE_LOG(LogAerotelicRangeEval, Display, TEXT("%s: %d bodies (%s)"), *BoolName, NBodies, *FString::Join(BodyNames, TEXT(", ")));
	Result->SetArrayField(TEXT("bodies"), StringArray(BodyNames));

	double MassKg = 0.0;
	aerotelic::Vec3 Centre;
	FString MassText;
	if (!AerotelicAeroTrim::MassAndCentre(ForMass, Doc->GetUnits(), MassKg, Centre, MassText)) return Finish(1, TEXT("the airframe weighs nothing: ") + MassText);
	UE_LOG(LogAerotelicRangeEval, Display, TEXT("%s"), *MassText);
	const double Weight = MassKg * 9.80665;
	AerotelicAeroTrim::FSetup Setup;
	for (AAerotelicEntityActor* E : Panelable) Setup.Entities.Add(E);
	Setup.bFuse = true;
	Setup.WakeChords = NumberOr(Design, TEXT("wake_chords"), 20.0);
	Setup.bSymmetry = AerotelicAeroTrim::DefaultSymmetry(Panelable);
	Setup.Backend = Doc->GetAeroBackend();   // AEROTELIC_AERO_BACKEND=machline switches the solver for a run
	AerotelicAeroTrim::DefaultReferences(Panelable, Setup.ReferenceArea, Setup.ReferenceLength);
	const double AreaSI = Setup.ReferenceArea * Doc->GetUnits().AreaToSI();
	const double Nu = NumberOr(ObjectOr(Design, TEXT("cruise")), TEXT("nu"), 1.4607e-5);   // m^2/s, air at sea level
	{
		TSharedPtr<FJsonObject> J = MakeShared<FJsonObject>();
		J->SetNumberField(TEXT("mass_kg"), MassKg);
		J->SetNumberField(TEXT("weight_n"), Weight);
			// How many disconnected pieces the fuse produced: the boolean splits
			// its result into one shell per connected component (a body that no
			// longer touches what it joins is its own piece). The range driver
			// ignores a design whose count rose above the baseline's.
			J->SetNumberField(TEXT("n_components"), NBodies);
		J->SetArrayField(TEXT("mass_centre"), NumberArray({ Centre.x, Centre.y, Centre.z }));
		J->SetStringField(TEXT("mass_text"), MassText);
		J->SetNumberField(TEXT("reference_area_si"), AreaSI);
		J->SetNumberField(TEXT("reference_length"), Setup.ReferenceLength);
		J->SetBoolField(TEXT("symmetry"), Setup.bSymmetry);
		// The wing's own figures, for the driver's aspect ratio.
		if (AAerotelicEntityActor* W = FindEntity(Doc, StringOr(ObjectOr(Design, TEXT("wing")), TEXT("entity"), TEXT("Wing"))))
		{
			if (const aerotelic::WingModel* WM = W->GetModelAs<aerotelic::WingModel>())
			{
				J->SetNumberField(TEXT("wing_span"), WM->planform().Span() * Doc->GetUnits().LengthToSI());
				J->SetNumberField(TEXT("wing_area_si"), WM->planform().PlanformArea() * Doc->GetUnits().AreaToSI());   // both halves (as DefaultReferences counts it)
				J->SetNumberField(TEXT("wing_root_chord"), WM->planform().RootChord() * Doc->GetUnits().LengthToSI());
				J->SetNumberField(TEXT("wing_tip_chord"), WM->planform().TipChord() * Doc->GetUnits().LengthToSI());
				J->SetNumberField(TEXT("wing_mac_si"), aerotelic::ComputeMacGeometry(WM->planform()).mac * Doc->GetUnits().LengthToSI());
			}
		}
		Result->SetObjectField(TEXT("airframe"), J);
	}

	// ---- 2b. tail volume coefficients (constraint functions the driver reads) ----
	// Horizontal: V_H = (x_ht - x_cg) * S_ht / (mac_wing * S_wing).
	// Vertical:   V_V = (x_vt - x_cg) * S_vt / (b_wing  * S_wing), span-normalised
	// per Raymer/Nicolai/Roskam/Etkin. The moment arm is CG->tail-AC (the
	// stability convention Matt specified); x_tail is the quarter-chord of the
	// tail MAC (its aerodynamic centre). Everything is formed in project units
	// so the ratio is dimensionless; the raw terms are also emitted in SI.
	{
		const TSharedPtr<FJsonObject> DWing = ObjectOr(Design, TEXT("wing"));
		const TSharedPtr<FJsonObject> DHt = ObjectOr(Design, TEXT("ht"));
		const TSharedPtr<FJsonObject> DVt = ObjectOr(Design, TEXT("vt"));
		AAerotelicEntityActor* WingE = FindEntity(Doc, StringOr(DWing, TEXT("entity"), TEXT("Wing")));
		AAerotelicEntityActor* HtE = FindEntity(Doc, StringOr(DHt, TEXT("entity"), TEXT("HT")));
		AAerotelicEntityActor* VtE = FindEntity(Doc, StringOr(DVt, TEXT("entity"), TEXT("VT")));
		const FSurfaceGeom WingG = SurfaceGeom(WingE);
		// Geometric fallback when a tail is not found by name: among the other
		// panelable wings, a vertical surface is the fin, an aft horizontal one
		// is the tailplane.
		if ((HtE == nullptr || VtE == nullptr) && WingG.bOk)
		{
			for (AAerotelicEntityActor* E : Panelable)
			{
				if (E == nullptr || E == WingE) continue;
				if (E->GetEntityType() != EntityType::Wing) continue;
				const FSurfaceGeom G = SurfaceGeom(E);
				if (!G.bOk) continue;
				if (VtE == nullptr && G.bVertical) { VtE = E; continue; }
				if (HtE == nullptr && !G.bVertical && G.XAc > WingG.XAc) HtE = E;
			}
		}
		const FSurfaceGeom HtG = SurfaceGeom(HtE);
		const FSurfaceGeom VtG = SurfaceGeom(VtE);
		const double Scale = AAerotelicEntityActor::GetModelScale();
		const double XCg = (Scale > 1e-9) ? (Centre.x / Scale) : Centre.x;   // project units, as the surfaces
		const double LtoSI = Doc->GetUnits().LengthToSI();
		const double AtoSI = Doc->GetUnits().AreaToSI();

		TSharedPtr<FJsonObject> TV = MakeShared<FJsonObject>();
		TV->SetNumberField(TEXT("x_cg_si"), XCg * LtoSI);
		if (WingG.bOk)
		{
			TV->SetNumberField(TEXT("wing_mac_si"), WingG.Mac * LtoSI);
			TV->SetNumberField(TEXT("wing_span_si"), WingG.Span * LtoSI);
			TV->SetNumberField(TEXT("wing_area_si"), WingG.Area * AtoSI);
		}
		if (WingG.bOk && HtG.bOk)
		{
			const double VH = (HtG.XAc - XCg) * HtG.Area / (WingG.Mac * WingG.Area);
			TV->SetNumberField(TEXT("ht_volume_coefficient"), VH);
			TV->SetNumberField(TEXT("ht_arm_si"), (HtG.XAc - XCg) * LtoSI);
			TV->SetNumberField(TEXT("ht_area_si"), HtG.Area * AtoSI);
			TV->SetNumberField(TEXT("x_ht_si"), HtG.XAc * LtoSI);
			UE_LOG(LogAerotelicRangeEval, Display, TEXT("tail volumes: V_H %.4f (arm %.3f m, S_ht %.4f m^2)"), VH, (HtG.XAc - XCg) * LtoSI, HtG.Area * AtoSI);
		}
		if (WingG.bOk && VtG.bOk)
		{
			const double VV = (VtG.XAc - XCg) * VtG.Area / (WingG.Span * WingG.Area);
			TV->SetNumberField(TEXT("vt_volume_coefficient"), VV);
			TV->SetNumberField(TEXT("vt_arm_si"), (VtG.XAc - XCg) * LtoSI);
			TV->SetNumberField(TEXT("vt_area_si"), VtG.Area * AtoSI);
			TV->SetNumberField(TEXT("x_vt_si"), VtG.XAc * LtoSI);
			UE_LOG(LogAerotelicRangeEval, Display, TEXT("tail volumes: V_V %.4f (arm %.3f m, S_vt %.4f m^2)"), VV, (VtG.XAc - XCg) * LtoSI, VtG.Area * AtoSI);
		}
		Result->SetObjectField(TEXT("tail_volumes"), TV);
	}

	// ---- 3. the parametric V-n envelope (2026-12-02: follows the weight) ----
	aerotelic::LoadCasesSpec LC = Doc->GetLoadCases();
	aerotelic::VnDiagramSpec& Vn = LC.vn;
	// The optimisation drives V_D and V_ne parametrically (multiples of V_A).
	Vn.v_d = { true, 1.5 };
	Vn.v_ne = { true, 1.35 };
	if (const TSharedPtr<FJsonObject> VnJson = ObjectOr(Design, TEXT("vn")))
	{
		Vn.cl_max = NumberOr(VnJson, TEXT("cl_max"), Vn.cl_max);
		Vn.cl_min = NumberOr(VnJson, TEXT("cl_min"), Vn.cl_min);
		Vn.n_max = NumberOr(VnJson, TEXT("n_max"), Vn.n_max);
		Vn.n_min = NumberOr(VnJson, TEXT("n_min"), Vn.n_min);
		Vn.v_d.value = NumberOr(VnJson, TEXT("v_d_ratio"), Vn.v_d.value);
		Vn.v_ne.value = NumberOr(VnJson, TEXT("v_ne_ratio"), Vn.v_ne.value);
		Vn.v_c_k_min = NumberOr(VnJson, TEXT("k_min"), Vn.v_c_k_min);
		Vn.v_c_k_max = NumberOr(VnJson, TEXT("k_max"), Vn.v_c_k_max);
	}
	// The cruise ratio k = V_C / V_A: the optimiser's variable, clamped to the band.
	Vn.v_c_k = FMath::Clamp(NumberOr(ObjectOr(Design, TEXT("cruise")), TEXT("k"), Vn.v_c_k), Vn.v_c_k_min, Vn.v_c_k_max);
	// The reference area for CL_max, and therefore the whole envelope: the
	// LARGEST wing's planform (Matt, 2026-12-02), not the sum of lifting
	// surfaces the aero coefficients use.
	double WingAreaSI = LargestWingAreaSI(Panelable, Doc->GetUnits());
	if (!(WingAreaSI > 0.0)) WingAreaSI = AreaSI;
	const aerotelic::VnSpeeds Speeds = aerotelic::ResolveVnSpeeds(Vn, Weight, WingAreaSI);
	if (!(Speeds.v_a > 0.0) || !(Speeds.v_a_negative > 0.0))
		return Finish(1, FString::Printf(TEXT("the V-n stall speeds could not be computed (V_A %.3f, negative %.3f)"), Speeds.v_a, Speeds.v_a_negative));
	UE_LOG(LogAerotelicRangeEval, Display, TEXT("V-n for W = %.2f N, wing S = %.4f m2: V_A %.3f, V_D %.3f, V_ne %.3f, V_C %.3f (k %.3f, cruise C_L %.4f); negative stall %.3f m/s"),
		Weight, WingAreaSI, Speeds.v_a, Speeds.v_d, Speeds.v_ne, Speeds.v_c, Speeds.k_c, Vn.CruiseLiftCoefficient(Speeds.k_c), Speeds.v_a_negative);

	// The control, from the file's first aero case or the design.
	std::string ControlEntity, ControlFlap;
	if (!LC.aero.empty()) { ControlEntity = LC.aero[0].control_entity; ControlFlap = LC.aero[0].control_flap; }
	if (const TSharedPtr<FJsonObject> Ctl = ObjectOr(Design, TEXT("control")))
	{
		ControlEntity = Utf8(StringOr(Ctl, TEXT("entity"), UTF8_TO_TCHAR(ControlEntity.c_str())));
		ControlFlap = Utf8(StringOr(Ctl, TEXT("flap"), UTF8_TO_TCHAR(ControlFlap.c_str())));
	}
	// The aero cases: the PROJECT's own (the Load Cases dialog) when it has any,
	// else a default set of four structural corners + cruise. Either way the
	// bodies are reassigned to the current fused airframe's (a saved body list
	// goes stale as the geometry -- and the body count -- change each design) and
	// each case's anchor re-resolves against the per-design V-n, so the cases
	// follow the weight. The cruise (V_C, n = 1) is both the aero operating point
	// and a required FEA constraint (Matt, 2026-12-02).
	struct FAnchorDef { const char* Name; const char* Speed; const char* Load; };
	const TArray<FAnchorDef> DefaultDefs{
		{ "Case 1", "VA", "n_max" },
		{ "Case 2", "VD", "n_max" },
		{ "Case 3", "VD", "n_min" },
		{ "Case 4", "VAN", "n_min" },
		{ "Cruise", "VC", "one" },
	};
	auto AirframeBodies = [&]()
	{
		std::vector<aerotelic::LoadCaseBody> Out;
		for (const FString& B : BodyNames) { aerotelic::LoadCaseBody LB; LB.entity = Utf8(BoolName); LB.body = Utf8(B); Out.push_back(LB); }
		return Out;
	};
	{
		std::vector<aerotelic::AeroLoadCaseSpec> Aero;
		if (!LC.aero.empty())
		{
			for (aerotelic::AeroLoadCaseSpec A : LC.aero)   // the project's own cases
			{
				A.bodies = AirframeBodies();
				if (A.control_entity.empty() && !ControlEntity.empty()) { A.control_entity = ControlEntity; A.control_flap = ControlFlap; }
				Aero.push_back(A);
			}
			UE_LOG(LogAerotelicRangeEval, Display, TEXT("running the project's %d aero case(s)"), (int32)Aero.size());
		}
		else
		{
			for (const FAnchorDef& D : DefaultDefs)
			{
				aerotelic::AeroLoadCaseSpec A;
				A.name = D.Name;
				A.anchor.speed = D.Speed;
				A.anchor.load = D.Load;
				A.control_entity = ControlEntity;
				A.control_flap = ControlFlap;
				A.bodies = AirframeBodies();
				Aero.push_back(A);
			}
		}
		LC.aero = Aero;
		Doc->SetLoadCases(LC);   // design.yaml then carries the resolved envelope
	}
	// Which case is the cruise (the range operating point + span loading) and
	// which carries the modal analysis. The optimisation file names them
	// (design "cases": {"cruise": name, "modes": name}, 2026-12-07); without a
	// name the cruise is the V_C-anchored case or one named "Cruise", and the
	// modes go on the first non-cruise case.
	const TSharedPtr<FJsonObject> CaseChoice = ObjectOr(Design, TEXT("cases"));
	const FString CruiseName = StringOr(CaseChoice, TEXT("cruise"), FString());
	const FString ModesName = StringOr(CaseChoice, TEXT("modes"), FString());
	TArray<bool> IsCruise;
	IsCruise.SetNum((int32)LC.aero.size());
	int32 FirstNonCruise = -1;
	for (int32 i = 0; i < (int32)LC.aero.size(); ++i)
	{
		const FString Name = UTF8_TO_TCHAR(LC.aero[i].name.c_str());
		IsCruise[i] = CruiseName.IsEmpty()
			? ((LC.aero[i].anchor.speed == "VC") || Name.Equals(TEXT("Cruise"), ESearchCase::IgnoreCase))
			: Name.Equals(CruiseName, ESearchCase::CaseSensitive);
		if (!ModesName.IsEmpty()) { if (Name.Equals(ModesName, ESearchCase::CaseSensitive) && !IsCruise[i]) FirstNonCruise = i; }
		else if (!IsCruise[i] && FirstNonCruise < 0) FirstNonCruise = i;
	}
	if (!CruiseName.IsEmpty() && !IsCruise.Contains(true)) UE_LOG(LogAerotelicRangeEval, Warning, TEXT("the named cruise case '%s' is not among the project's aero cases; no cruise will be run"), *CruiseName);
	if (!ModesName.IsEmpty() && FirstNonCruise < 0) UE_LOG(LogAerotelicRangeEval, Warning, TEXT("the named modes case '%s' is not a structural case of the project; no modes will be computed"), *ModesName);
	TArray<aerotelic::ResolvedAeroCase> Resolved;
	for (const aerotelic::AeroLoadCaseSpec& A : LC.aero) Resolved.Add(aerotelic::ResolveAeroCase(A, Vn, Speeds));
	{
		TSharedPtr<FJsonObject> J = MakeShared<FJsonObject>();
		J->SetNumberField(TEXT("v_a"), Speeds.v_a);
		J->SetNumberField(TEXT("v_a_negative"), Speeds.v_a_negative);
		J->SetNumberField(TEXT("v_c"), Speeds.v_c);
		J->SetNumberField(TEXT("v_d"), Speeds.v_d);
		J->SetNumberField(TEXT("v_ne"), Speeds.v_ne);
		J->SetNumberField(TEXT("k_c"), Speeds.k_c);
		J->SetNumberField(TEXT("v_stall"), aerotelic::VnDiagramSpec::StallSpeed(Vn.cl_max, 1.0, aerotelic::kSeaLevelDensity, Weight, WingAreaSI));
		J->SetNumberField(TEXT("cruise_cl"), Vn.CruiseLiftCoefficient(Speeds.k_c));
		J->SetNumberField(TEXT("cl_max"), Vn.cl_max);
		J->SetNumberField(TEXT("cl_min"), Vn.cl_min);
		J->SetNumberField(TEXT("n_max"), Vn.n_max);
		J->SetNumberField(TEXT("n_min"), Vn.n_min);
		J->SetNumberField(TEXT("wing_area_si"), WingAreaSI);
		Result->SetObjectField(TEXT("vn"), J);
	}

	// ---- 4-6. trim and FEA each case; the cruise also gives the span loading ----
	const TSharedPtr<FJsonObject> Tolerances = ObjectOr(Design, TEXT("tolerances"));
	const TSharedPtr<FJsonObject> TrimStart = ObjectOr(Design, TEXT("trim_start"));
	// A case's control (a wing's flap) resolved to the paneled FControl + its
	// baseline deflection; an empty control entity means trimming the lift alone
	// (no moment trim), which is what a case with control: none asks for.
	auto ResolveControl = [&](const std::string& Ent, const std::string& Flap, double& OutDelta) -> AerotelicAeroTrim::FControl
	{
		AerotelicAeroTrim::FControl C;
		OutDelta = 0.0;
		if (Ent.empty()) return C;
		int32 Def = -1;
		for (const AerotelicAeroTrim::FControl& Cc : AerotelicAeroTrim::Controls(Panelable, Def))
			if (Cc.Wing.IsValid() && Cc.Wing->EntityName == UTF8_TO_TCHAR(Ent.c_str()) && Cc.Label.EndsWith(UTF8_TO_TCHAR(Flap.c_str()))) { C = Cc; break; }
		if (C.IsSet())
		{
			const aerotelic::WingModel* W = C.Wing->GetModelAs<aerotelic::WingModel>();
			if (W != nullptr && C.Flap < (int32)W->flaps.size()) OutDelta = W->flaps[C.Flap].deflection_deg;
		}
		else UE_LOG(LogAerotelicRangeEval, Warning, TEXT("the control %s / %s is not among the paneled bodies: trimming the lift alone"), UTF8_TO_TCHAR(Ent.c_str()), UTF8_TO_TCHAR(Flap.c_str()));
		return C;
	};
	auto MakeCondition = [&](const FString& Name, double Speed, double N, const AerotelicAeroTrim::FControl& Control, double DeltaModel) -> AerotelicAeroTrim::FCondition
	{
		AerotelicAeroTrim::FCondition Cond;
		Cond.Name = Name;
		Cond.LoadFactor = N;
		Cond.Speed = Speed;
		Cond.Density = aerotelic::kSeaLevelDensity;   // EAS: the loads are at sea-level dynamic pressure
		Cond.MassKg = MassKg;
		Cond.MassCentre = Centre;
		Cond.Control = Control;
		Cond.Alpha0 = 2.0;
		Cond.Delta0 = DeltaModel;
		if (const TSharedPtr<FJsonObject> St = ObjectOr(TrimStart, *Name))
		{
			Cond.Alpha0 = NumberOr(St, TEXT("alpha"), Cond.Alpha0);
			Cond.Delta0 = NumberOr(St, TEXT("delta"), Cond.Delta0);
		}
		// Matt's convergence rule (2026-12-01): |C_m| about the mass centre
		// below 0.05; the lift tolerance as the application has it.
		Cond.TolCm = NumberOr(Tolerances, TEXT("cm"), 0.05);
		Cond.TolCLFraction = NumberOr(Tolerances, TEXT("cl_fraction"), Cond.TolCLFraction);
		Cond.MaxIterations = (int32)NumberOr(Tolerances, TEXT("max_iterations"), Cond.MaxIterations);
		Cond.MaxJacobians = (int32)NumberOr(Tolerances, TEXT("max_jacobians"), Cond.MaxJacobians);
		Cond.Alpha0 = FMath::Clamp(Cond.Alpha0, -20.0, 22.0);
		Cond.Delta0 = FMath::Clamp(Cond.Delta0, -40.0, 40.0);
		return Cond;
	};

	// TACS availability, once.
	TSharedPtr<AerotelicFeaCase::FState> S;
	FString FeaWhy;
	if (!bNoFea)
	{
		if (!AerotelicStructuralFea::IsAvailable(AerotelicStructuralFea::EBackend::Tacs, FeaWhy))
		{
			UE_LOG(LogAerotelicRangeEval, Error, TEXT("TACS is not available: %s"), *FeaWhy);
			Result->SetStringField(TEXT("fea_unavailable"), FeaWhy);
		}
		else
		{
			S = MakeShared<AerotelicFeaCase::FState>();
			S->Status = [](const FText& T) { UE_LOG(LogAerotelicRangeEval, Display, TEXT("  fea: %s"), *T.ToString()); };
			S->Units = Doc->GetUnits();
			S->Backend = AerotelicStructuralFea::EBackend::Tacs;
			S->bSmoke = true;
			AerotelicFeaCase::FillOptions(S.ToSharedRef(), AerotelicFeaCase::AnalysableChoices());
		}
	}

	TArray<TSharedPtr<FJsonValue>> CasesJson;   // the four structural corners (the cruise goes under "cruise")
	for (int32 i = 0; i < (int32)LC.aero.size(); ++i)
	{
		const FString Name = UTF8_TO_TCHAR(LC.aero[i].name.c_str());
		const bool bCruise = IsCruise[i];
		if (bCruise && bNoCruise) continue;
		double DeltaModel = 0.0;
		const AerotelicAeroTrim::FControl Control = ResolveControl(LC.aero[i].control_entity, LC.aero[i].control_flap, DeltaModel);
		AerotelicAeroTrim::FCondition Cond = MakeCondition(Name, Resolved[i].speed, Resolved[i].load_factor, Control, DeltaModel);
		Setup.ReynoldsPerLength = Cond.Speed / Nu * Doc->GetUnits().LengthToSI();
		FTrimOut T = RunTrim(Setup, Cond, Doc->GetUnits());
		TSharedPtr<FJsonObject> J = TrimJson(T);
		J->SetStringField(TEXT("name"), Name);
		J->SetNumberField(TEXT("speed"), Cond.Speed);
		J->SetNumberField(TEXT("load_factor"), Cond.LoadFactor);
		if (bCruise)
		{
			J->SetNumberField(TEXT("reynolds_per_length"), Setup.ReynoldsPerLength);
			J->SetNumberField(TEXT("nu"), Nu);
			J->SetNumberField(TEXT("k_c"), Speeds.k_c);
			if (T.bOk) SpanLoadingJson(*T.Best, (int32)NumberOr(ObjectOr(Design, TEXT("cruise")), TEXT("bins"), 40.0), J);
		}
		TSharedPtr<FAerotelicAeroLoadCase> Field;
		if (T.bOk)
		{
			AerotelicAeroTrim::FOutcome O;
			O.bOk = true; O.bConverged = T.bConverged; O.Weight = T.Weight; O.CLRequired = T.CLRequired;
			O.DynamicPressure = T.Q; O.ReferenceAreaSI = T.AreaSI; O.LiftErrorFraction = T.LiftError;
			Field = AerotelicAeroTrim::MakeLoadCase(*T.Best, Setup, Name, T.Q, &Cond, &O);
			Doc->SetAeroLoadCase(Field);
		}
		if (S.IsValid())
		{
			const FString Tag = bCruise ? FString(TEXT("cruise")) : FString::Printf(TEXT("case%d"), i + 1);
			if (!Field.IsValid())
			{
				J->SetObjectField(TEXT("fea"), FeaJson(AerotelicStructuralFea::FResult(), FString(), TEXT("no trimmed state to load the structure with"), 0.0));
			}
			else
			{
				const double T0 = FPlatformTime::Seconds();
				S->Modes = i == FirstNonCruise ? static_cast<double>(Modes) : 0.0;   // the frequencies on one structural case only (a property of mass and stiffness)
				const TArray<FString> Missing = S->LoadAero(LC.aero[i], Field);
				for (const FString& M : Missing) UE_LOG(LogAerotelicRangeEval, Warning, TEXT("  %s: body not found: %s"), *Name, *M);
				FString Error;
				AerotelicStructuralFea::FResult R;
				const FString JobDir = FPaths::Combine(OutDir, Tag + TEXT("_job"));
				if (!S->BuildModel())
				{
					Error = TEXT("the FEA model could not be built: ") + FString::Join(S->Built.IsValid() ? S->Built->Problems : TArray<FString>(), TEXT("; "));
				}
				else
				{
					AerotelicStructuralFea::FRequest& Req = S->Built->Request;
					Req.VtkPath = FPaths::Combine(OutDir, Tag + TEXT("_fea.vtk"));
					Req.JobDir = JobDir;
					for (const FString& H : S->Built->Hinges) UE_LOG(LogAerotelicRangeEval, Display, TEXT("  %s hinge: %s"), *Name, *H);
					for (const FString& P : S->Built->Problems) UE_LOG(LogAerotelicRangeEval, Warning, TEXT("  %s left out: %s"), *Name, *P);
					for (const FString& N : S->Built->AeroNotes) UE_LOG(LogAerotelicRangeEval, Display, TEXT("  %s aero: %s"), *Name, *N);
					UE_LOG(LogAerotelicRangeEval, Display, TEXT("  %s: %d nodes, %d skin faces, %d rib faces, %d regions, %d masses, %d ties, %d bars; mapped resultant (%.1f, %.1f, %.1f) N against n W %.1f N; solving on TACS..."),
						*Name, (int32)S->Built->Nodes.size(), Req.ShellFaces.Num(), Req.RibFaces.Num(), Req.Regions.Num(), Req.Masses.Num(), Req.Ties.Num(), Req.Bars.Num(),
						S->Built->AeroMap.Resultant.X, S->Built->AeroMap.Resultant.Y, S->Built->AeroMap.Resultant.Z, Resolved[i].load_factor * Weight);
					if (!AerotelicStructuralFea::Run(Req, R, Error))
					{
						UE_LOG(LogAerotelicRangeEval, Error, TEXT("  %s: TACS failed: %s"), *Name, *Error);
					}
					else
					{
						FString Freq;
						for (double F : R.NaturalFrequencies) Freq += FString::Printf(TEXT(" %.3f"), F);
						UE_LOG(LogAerotelicRangeEval, Display, TEXT("  %s: mass %.4f kg (structure %.4f + items %.4f), n at cg %.3f, %s, peak von Mises %.3g Pa; frequencies%s Hz; %.1f s"),
							*Name, R.Mass, R.MassStructure, R.MassItems, R.LoadFactorAtCg, R.bBalanced ? TEXT("balanced") : TEXT("NOT BALANCED"), R.MaxVonMises, Freq.IsEmpty() ? TEXT(" -") : *Freq, FPlatformTime::Seconds() - T0);
					}
				}
				TSharedPtr<FJsonObject> F = FeaJson(R, JobDir, Error, FPlatformTime::Seconds() - T0);
				F->SetArrayField(TEXT("problems"), StringArray(S->Built.IsValid() ? S->Built->Problems : TArray<FString>()));
				F->SetArrayField(TEXT("hinges"), StringArray(S->Built.IsValid() ? S->Built->Hinges : TArray<FString>()));
				if (S->Built.IsValid())
				{
					F->SetArrayField(TEXT("mapped_resultant"), NumberArray({ S->Built->AeroMap.Resultant.X, S->Built->AeroMap.Resultant.Y, S->Built->AeroMap.Resultant.Z }));
					F->SetNumberField(TEXT("faces_covered"), S->Built->AeroMap.FacesCovered);
				}
				J->SetObjectField(TEXT("fea"), F);
			}
		}
		if (bCruise) Result->SetObjectField(TEXT("cruise"), J);
		else CasesJson.Add(MakeShared<FJsonValueObject>(J));
	}
	Result->SetArrayField(TEXT("cases"), CasesJson);

	// ---- 7. the design as a project file ----
	const FString Saved = FPaths::Combine(OutDir, TEXT("design.yaml"));
	if (!Doc->SaveProjectToPath(Saved)) UE_LOG(LogAerotelicRangeEval, Warning, TEXT("the design could not be saved to %s"), *Saved);
	Result->SetStringField(TEXT("saved_project"), Saved);
	return Finish(0, FString());
}
