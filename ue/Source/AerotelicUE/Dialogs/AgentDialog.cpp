#include "AgentDialog.h"

#include "Widgets/SWindow.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Input/SComboBox.h"
#include "Widgets/Input/SEditableTextBox.h"
#include "Widgets/Input/SMultiLineEditableTextBox.h"
#include "Framework/Application/SlateApplication.h"
#include "Styling/CoreStyle.h"
#include "Containers/Ticker.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformMisc.h"
#include "Misc/Paths.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"

#include "Widgets/AerotelicDialogWindow.h"
#include "Entity/AerotelicMeshLib.h"
#include "Entity/AerotelicDocumentSubsystem.h"
#include "Entity/AerotelicEntityActor.h"
#include "Entity/AerotelicBooleanModel.h"
#include "Entity/AerotelicAeroLoads.h"
#include "Entity/AerotelicMassProperties.h"

#include "aerotelic/project_yaml.hpp"
#include "aerotelic/wing_measure.hpp"
#include "aerotelic/wing_model.hpp"

#include <yaml-cpp/yaml.h>
#include <cmath>
#include <initializer_list>

// A Windows header reached through the includes above defines
// GetEnvironmentVariable as a macro (-> GetEnvironmentVariableW), which
// then mangles FPlatformMisc::GetEnvironmentVariable; the Optimization
// dialog carries the same undef.
#ifdef GetEnvironmentVariable
#undef GetEnvironmentVariable
#endif

#define LOCTEXT_NAMESPACE "AgentDialog"

DEFINE_LOG_CATEGORY_STATIC(LogAerotelicAgent, Log, All);

namespace
{
	TWeakPtr<SWindow> GWindow;

	const FLinearColor kUser(0.85f, 0.92f, 1.0f);
	const FLinearColor kAssistant(0.95f, 0.95f, 0.95f);
	const FLinearColor kTool(0.55f, 0.55f, 0.6f);
	const FLinearColor kLog(0.7f, 0.7f, 0.72f);
	const FLinearColor kQuestion(1.0f, 0.9f, 0.5f);
	const FLinearColor kGood(0.7f, 0.95f, 0.7f);
	const FLinearColor kBad(1.0f, 0.6f, 0.6f);

	FString ToolsDir() { return FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectDir(), TEXT("tools"))); }

	// The agents' python: the diagnostic venv (the Anthropic SDK lives there),
	// else the WingDesigner interpreter (the server then says the SDK is missing).
	FString FindAgentPython()
	{
		FString P = FPlatformMisc::GetEnvironmentVariable(TEXT("AEROTELIC_AGENT_PYTHON"));
		if (!P.IsEmpty() && FPaths::FileExists(P)) return P;
		P = FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectDir(), TEXT(".."), TEXT(".."), TEXT("aerotelic_opt"), TEXT("diag_venv"), TEXT("Scripts"), TEXT("python.exe")));
		if (FPaths::FileExists(P)) return P;
		return AerotelicMeshLib::FindPython();
	}

	using aerotelic::project_yaml::EntityType;

	TArray<TSharedPtr<FJsonValue>> NumberArray(std::initializer_list<double> V)
	{
		TArray<TSharedPtr<FJsonValue>> Out;
		for (double X : V) Out.Add(MakeShared<FJsonValueNumber>(std::isfinite(X) ? X : 0.0));
		return Out;
	}

	FString JsonLine(const TSharedRef<FJsonObject>& Obj)
	{
		FString Text;
		const TSharedRef<TJsonWriter<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>> Writer = TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Text);
		FJsonSerializer::Serialize(Obj, Writer);
		return Text + TEXT("\n");
	}

	struct FAgent : public TSharedFromThis<FAgent>
	{
		TFunction<void(const FText&)> Status;
		FString Mode = TEXT("general");
		FString RunFolder;
		TArray<TSharedPtr<FString>> Models;
		TSharedPtr<FString> ModelChoice;

		TSharedPtr<SScrollBox> Scroll;
		TSharedPtr<SVerticalBox> Rows;
		TSharedPtr<SMultiLineEditableTextBox> Input;
		TSharedPtr<STextBlock> StatusText;
		TSharedPtr<SEditableTextBox> RunBox;
		TSharedPtr<SCheckBox> DiagnoseCheck;

		FProcHandle Proc;
		void* OutRead = nullptr;   // the child's stdout, our end
		void* OutWrite = nullptr;  // the child's end
		void* InRead = nullptr;    // the child's stdin, its end
		void* InWrite = nullptr;   // our end
		FString Pending;
		FTSTicker::FDelegateHandle Ticker;
		bool bReady = false;
		bool bBusy = false;
		bool bAwaitingAnswer = false;
		TArray<FString> Queued;   // messages typed before the process was ready
		double Cost = 0.0;
		FString SessionDir;

		~FAgent() { Stop(false); }

		// ---- the transcript ----
		void Row(const FString& Text, const FLinearColor& Color, bool bMono = false)
		{
			if (!Rows.IsValid()) return;
			TSharedRef<STextBlock> T = SNew(STextBlock).AutoWrapText(true).Text(FText::FromString(Text)).ColorAndOpacity(FSlateColor(Color));
			if (bMono) T->SetFont(FCoreStyle::GetDefaultFontStyle("Mono", 9));
			Rows->AddSlot().AutoHeight().Padding(0, 2)[T];
			if (Scroll.IsValid()) Scroll->ScrollToEnd();
		}

		void SetStatus(const FString& S)
		{
			if (StatusText.IsValid()) StatusText->SetText(FText::FromString(S));
		}

		// ---- the process ----
		bool IsRunning() { return Proc.IsValid() && FPlatformProcess::IsProcRunning(Proc); }

		bool Start()
		{
			Stop(true);
			const FString Python = FindAgentPython();
			if (Python.IsEmpty()) { Row(TEXT("No python interpreter was found (set AEROTELIC_AGENT_PYTHON to the diagnostic venv's python.exe)."), kBad); return false; }
			const FString Server = FPaths::Combine(ToolsDir(), TEXT("agent_server.py"));
			if (!FPaths::FileExists(Server)) { Row(TEXT("tools/agent_server.py was not found at ") + Server, kBad); return false; }
			FString Params = FString::Printf(TEXT("-u \"%s\" --mode %s --model %s --hosted"), *Server, *Mode, ModelChoice.IsValid() ? **ModelChoice : TEXT("claude-opus-5"));
			if (Mode == TEXT("diagnose"))
			{
				if (RunFolder.IsEmpty()) { Row(TEXT("Give the run folder to diagnose (the Optimization dialog's output folder)."), kBad); return false; }
				Params += FString::Printf(TEXT(" --run \"%s\""), *FPaths::ConvertRelativePathToFull(RunFolder));
			}
			FPlatformProcess::CreatePipe(OutRead, OutWrite);
			FPlatformProcess::CreatePipe(InRead, InWrite, /*bWritePipeLocal*/ true);
			Proc = FPlatformProcess::CreateProc(*Python, *Params, /*bLaunchDetached*/ false, /*bLaunchHidden*/ true, /*bLaunchReallyHidden*/ true,
				nullptr, 0, *ToolsDir(), OutWrite, InRead, OutWrite);
			if (!Proc.IsValid())
			{
				Row(TEXT("The agent process could not be launched: ") + Python, kBad);
				FPlatformProcess::ClosePipe(OutRead, OutWrite);
				FPlatformProcess::ClosePipe(InRead, InWrite);
				OutRead = OutWrite = InRead = InWrite = nullptr;
				return false;
			}
			UE_LOG(LogAerotelicAgent, Display, TEXT("agent started: %s %s"), *Python, *Params);
			bReady = false;
			bBusy = false;
			bAwaitingAnswer = false;
			Pending.Empty();
			SetStatus(TEXT("starting..."));
			TWeakPtr<FAgent> Weak = AsShared();
			Ticker = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([Weak](float) -> bool
			{
				TSharedPtr<FAgent> P = Weak.Pin();
				if (!P.IsValid()) return false;
				return P->Pump();
			}), 0.1f);
			return true;
		}

		void Stop(bool bQuiet)
		{
			if (Ticker.IsValid()) { FTSTicker::GetCoreTicker().RemoveTicker(Ticker); Ticker.Reset(); }
			if (Proc.IsValid())
			{
				if (FPlatformProcess::IsProcRunning(Proc))
				{
					if (InWrite) FPlatformProcess::WritePipe(InWrite, TEXT("{\"type\": \"stop\"}\n"));
					FPlatformProcess::Sleep(0.05f);
					if (FPlatformProcess::IsProcRunning(Proc)) FPlatformProcess::TerminateProc(Proc, /*KillTree*/ true);
				}
				FPlatformProcess::CloseProc(Proc);
				Proc = FProcHandle();
				if (!bQuiet) Row(TEXT("(agent stopped)"), kTool);
			}
			if (OutRead || OutWrite) FPlatformProcess::ClosePipe(OutRead, OutWrite);
			if (InRead || InWrite) FPlatformProcess::ClosePipe(InRead, InWrite);
			OutRead = OutWrite = InRead = InWrite = nullptr;
			bReady = false;
			bBusy = false;
			bAwaitingAnswer = false;
			if (!bQuiet) SetStatus(TEXT("stopped"));
		}

		// Drains the child's stdout; false when the process is gone (the ticker stops).
		bool Pump()
		{
			if (OutRead)
			{
				const FString Chunk = FPlatformProcess::ReadPipe(OutRead);
				if (!Chunk.IsEmpty()) Pending += Chunk;
				int32 NL;
				while (Pending.FindChar(TEXT('\n'), NL))
				{
					FString Line = Pending.Left(NL);
					Pending.RightChopInline(NL + 1);
					Line.TrimEndInline();
					if (!Line.IsEmpty()) HandleLine(Line);
				}
			}
			if (!IsRunning())
			{
				if (!Pending.TrimEnd().IsEmpty()) { HandleLine(Pending); Pending.Empty(); }
				Row(TEXT("(the agent process ended)"), kTool);
				Stop(true);
				SetStatus(TEXT("ended -- Start to begin again"));
				return false;
			}
			return true;
		}

		static FString Str(const TSharedPtr<FJsonObject>& O, const TCHAR* Field)
		{
			FString V;
			if (O.IsValid() && O->HasTypedField<EJson::String>(Field)) O->TryGetStringField(Field, V);
			return V;
		}

		static TArray<FString> Strings(const TSharedPtr<FJsonObject>& O, const TCHAR* Field)
		{
			TArray<FString> Out;
			const TArray<TSharedPtr<FJsonValue>>* Arr = nullptr;
			if (O.IsValid() && O->TryGetArrayField(Field, Arr))
				for (const TSharedPtr<FJsonValue>& V : *Arr) { FString S; if (V->TryGetString(S)) Out.Add(S); }
			return Out;
		}

		void HandleLine(const FString& Line)
		{
			TSharedPtr<FJsonObject> O;
			const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Line);
			if (!Line.StartsWith(TEXT("{")) || !FJsonSerializer::Deserialize(Reader, O) || !O.IsValid())
			{
				Row(Line, kLog, true);   // stderr, or a stray print
				return;
			}
			const FString Type = Str(O, TEXT("type"));
			if (Type == TEXT("app_request"))
			{
				HandleAppRequest(Str(O, TEXT("id")), Str(O, TEXT("name")), O->HasTypedField<EJson::Object>(TEXT("args")) ? O->GetObjectField(TEXT("args")) : nullptr);
			}
			else if (Type == TEXT("ready"))
			{
				bReady = true;
				SessionDir = Str(O, TEXT("session"));
				SetStatus(FString::Printf(TEXT("ready (%s, %s)"), *Str(O, TEXT("mode")), *Str(O, TEXT("model"))));
				Row(Mode == TEXT("author") ? TEXT("Describe the wing. The agent builds it, measures it, and adds the accepted wing to the scene; follow-ups change it.")
					: Mode == TEXT("diagnose") ? TEXT("Ask about the run (or send an empty line for the default question). Each message is one diagnosis.")
					: TEXT("Ask anything about Aerotelic, the code, a project or a run; it can see this scene, read the repository and run the tools. Changes to files or the scene ask first."), kTool);
				for (const FString& Q : Queued) SendText(Q);
				Queued.Empty();
			}
			else if (Type == TEXT("assistant")) Row(Str(O, TEXT("text")), kAssistant);
			else if (Type == TEXT("tool"))
			{
				const bool bErr = O->HasTypedField<EJson::Boolean>(TEXT("error")) && O->GetBoolField(TEXT("error"));
				Row(FString::Printf(TEXT("-> %s(%s)%s"), *Str(O, TEXT("name")), *Str(O, TEXT("brief")), bErr ? TEXT("  ERROR") : TEXT("")), kTool);
				SetStatus(TEXT("working: ") + Str(O, TEXT("name")));
			}
			else if (Type == TEXT("log")) Row(Str(O, TEXT("text")), kLog, true);
			else if (Type == TEXT("authored"))
			{
				const bool bOk = O->HasTypedField<EJson::Boolean>(TEXT("ok")) && O->GetBoolField(TEXT("ok"));
				if (bOk)
				{
					Row(Str(O, TEXT("measurement")), kLog, true);
					for (const FString& S : Strings(O, TEXT("assumptions"))) Row(TEXT("  assumed: ") + S, kLog, true);
					for (const FString& S : Strings(O, TEXT("notes"))) Row(TEXT("  note: ") + S, kLog, true);
				}
				else
				{
					for (const FString& S : Strings(O, TEXT("errors"))) Row(TEXT("  error: ") + S, kBad, true);
				}
			}
			else if (Type == TEXT("question"))
			{
				bAwaitingAnswer = true;
				bBusy = false;
				Row(TEXT("? ") + Str(O, TEXT("text")), kQuestion);
				SetStatus(TEXT("the agent asks -- answer below"));
				if (Input.IsValid()) FSlateApplication::Get().SetKeyboardFocus(Input);
			}
			else if (Type == TEXT("submission"))
			{
				Row(TEXT("Wing submitted: ") + Str(O, TEXT("summary")), kGood);
				for (const FString& S : Strings(O, TEXT("verified"))) Row(TEXT("  verified: ") + S, kGood);
				for (const FString& S : Strings(O, TEXT("unverified"))) Row(TEXT("  not verifiable here: ") + S, kQuestion);
				for (const FString& S : Strings(O, TEXT("assumptions"))) Row(TEXT("  assumed: ") + S, kLog);
				const FString Plot = Str(O, TEXT("plot"));
				if (!Plot.IsEmpty()) Row(TEXT("  plot: ") + Plot, kLog, true);
				AddToScene(Str(O, TEXT("project")));
			}
			else if (Type == TEXT("report"))
			{
				const TArray<TSharedPtr<FJsonValue>>* Findings = nullptr;
				if (O->TryGetArrayField(TEXT("findings"), Findings))
				{
					int32 i = 0;
					for (const TSharedPtr<FJsonValue>& V : *Findings)
					{
						const TSharedPtr<FJsonObject>* F = nullptr;
						if (!V->TryGetObject(F)) continue;
						Row(FString::Printf(TEXT("%d. %s  (%s, confidence %s)"), ++i, *Str(*F, TEXT("title")), *Str(*F, TEXT("category")), *Str(*F, TEXT("confidence"))), kGood);
						Row(TEXT("   shown: ") + Str(*F, TEXT("finding")), kAssistant);
						Row(TEXT("   inferred: ") + Str(*F, TEXT("inference")), kAssistant);
						Row(TEXT("   option: ") + Str(*F, TEXT("remedy")), kAssistant);
					}
				}
				for (const FString& S : Strings(O, TEXT("undetermined"))) Row(TEXT("  not determined: ") + S, kQuestion);
				const FString Path = Str(O, TEXT("path"));
				if (!Path.IsEmpty()) Row(TEXT("written to ") + Path, kLog, true);
			}
			else if (Type == TEXT("turn"))
			{
				bBusy = false;
				double C = 0.0;
				O->TryGetNumberField(TEXT("cost_usd"), C);
				Cost = C;
				SetStatus(FString::Printf(TEXT("ready -- session cost $%.3f"), Cost));
			}
			else if (Type == TEXT("error"))
			{
				bBusy = false;
				Row(TEXT("Error: ") + Str(O, TEXT("text")), kBad);
				SetStatus(TEXT("error -- see the transcript"));
			}
			else if (Type == TEXT("bye"))
			{
				Row(TEXT("(agent finished)"), kTool);
			}
		}

		// ---- sending ----
		void SendText(const FString& Text)
		{
			if (!InWrite || !IsRunning()) { Queued.Add(Text); if (!IsRunning()) Start(); return; }
			if (!bReady) { Queued.Add(Text); return; }
			TSharedRef<FJsonObject> M = MakeShared<FJsonObject>();
			M->SetStringField(TEXT("type"), bAwaitingAnswer ? TEXT("answer") : TEXT("user"));
			M->SetStringField(TEXT("text"), Text);
			FPlatformProcess::WritePipe(InWrite, JsonLine(M));
			Row(TEXT("You: ") + Text, kUser);
			bAwaitingAnswer = false;
			bBusy = true;
			SetStatus(TEXT("thinking..."));
		}

		void SendFromInput()
		{
			if (!Input.IsValid()) return;
			FString Text = Input->GetText().ToString();
			Text.TrimStartAndEndInline();
			if (Text.IsEmpty() && Mode != TEXT("diagnose")) return;
			Input->SetText(FText::GetEmpty());
			SendText(Text);
		}

		// ---- the accepted wing into the document ----
		// Returns the added entity's name, or empty with Err.
		FString AddProjectEntity(const FString& ProjectPath, FString& Err)
		{
			UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			if (Doc == nullptr || ProjectPath.IsEmpty()) { Err = TEXT("no document or no path"); return FString(); }
			try
			{
				const aerotelic::project_yaml::ProjectFile P = aerotelic::project_yaml::LoadProjectYaml(TCHAR_TO_UTF8(*ProjectPath));
				if (P.entities.empty()) { Err = TEXT("the project holds no entity"); return FString(); }
				AAerotelicEntityActor* A = Doc->AddEntityFromSpec(P.entities.front(), Err);
				if (A == nullptr) return FString();
				if (Status) Status(FText::Format(LOCTEXT("AddedFmt", "Agent: added '{0}' to the scene"), FText::FromString(A->EntityName)));
				return A->EntityName;
			}
			catch (const std::exception& E)
			{
				Err = FString(UTF8_TO_TCHAR(E.what()));
				return FString();
			}
		}

		void AddToScene(const FString& ProjectPath)
		{
			if (ProjectPath.IsEmpty()) return;
			FString Err;
			const FString Name = AddProjectEntity(ProjectPath, Err);
			if (Name.IsEmpty()) Row(TEXT("The wing could not be added: ") + Err, kBad);
			else Row(FString::Printf(TEXT("Added '%s' to the scene%s"), *Name, Err.IsEmpty() ? TEXT(".") : *(TEXT(" (") + Err + TEXT(")"))), kGood);
		}

		// ---- the live scene for the general agent (app_request -> app_response) ----
		static FString YamlOf(const aerotelic::project_yaml::ProjectFile& P)
		{
			// The core writes files, not strings: through a temp file.
			const FString Tmp = FPaths::CreateTempFilename(FPlatformProcess::UserTempDir(), TEXT("aerotelic_scene_"), TEXT(".yaml"));
			aerotelic::project_yaml::SaveProjectYaml(P, TCHAR_TO_UTF8(*Tmp));
			FString Text;
			FFileHelper::LoadFileToString(Text, *Tmp);
			IFileManager::Get().Delete(*Tmp);
			return Text;
		}

		static AAerotelicEntityActor* FindEntity(UAerotelicDocumentSubsystem* Doc, const FString& Name)
		{
			for (const TWeakObjectPtr<AAerotelicEntityActor>& W : Doc->GetEntities())
				if (W.IsValid() && W->EntityName == Name) return W.Get();
			return nullptr;
		}

		TSharedPtr<FJsonValue> AppCall(const FString& Name, const TSharedPtr<FJsonObject>& Args, FString& Err)
		{
			UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			if (Doc == nullptr) { Err = TEXT("no document"); return nullptr; }
			auto ArgStr = [&](const TCHAR* K) { return Args.IsValid() ? Str(Args, K) : FString(); };
			try
			{
				if (Name == TEXT("scene_summary"))
				{
					TSharedRef<FJsonObject> S = MakeShared<FJsonObject>();
					S->SetStringField(TEXT("project_path"), Doc->GetCurrentPath());
					S->SetStringField(TEXT("length_unit"), UTF8_TO_TCHAR(Doc->GetUnits().LengthName()));
					S->SetStringField(TEXT("mass_unit"), UTF8_TO_TCHAR(Doc->GetUnits().MassName()));
					S->SetNumberField(TEXT("scale"), Doc->GetModelScale());
					AAerotelicEntityActor* Sel = Doc->GetSelectedEntity();
					S->SetStringField(TEXT("selected"), Sel ? Sel->EntityName : FString());
					TArray<TSharedPtr<FJsonValue>> Ents;
					for (const TWeakObjectPtr<AAerotelicEntityActor>& W : Doc->GetEntities())
					{
						if (!W.IsValid()) continue;
						AAerotelicEntityActor* E = W.Get();
						TSharedRef<FJsonObject> J = MakeShared<FJsonObject>();
						J->SetStringField(TEXT("name"), E->EntityName);
						J->SetStringField(TEXT("type"), UTF8_TO_TCHAR(aerotelic::project_yaml::EntityTypeName(E->GetEntityType())));
						J->SetBoolField(TEXT("hidden"), !E->IsEntityVisible());
						J->SetBoolField(TEXT("mirror"), E->IsMirrored());
						if (!E->GetBuildError().IsEmpty()) J->SetStringField(TEXT("build_error"), E->GetBuildError());
						if (E->GetEntityType() == EntityType::Boolean)
						{
							if (const FAerotelicBooleanModel* M = static_cast<const FAerotelicBooleanModel*>(E->GetModel()))
							{
								J->SetStringField(TEXT("operation"), UTF8_TO_TCHAR(M->Operation.c_str()));
								TArray<TSharedPtr<FJsonValue>> Ops;
								for (const FAerotelicBooleanOperand& Op : M->Operands)
									if (Op.Entity.IsValid()) Ops.Add(MakeShared<FJsonValueString>(Op.Entity->EntityName + (Op.bMirror ? TEXT(" (mirror)") : TEXT(""))));
								J->SetArrayField(TEXT("operands"), Ops);
							}
						}
						else
						{
							const aerotelic::Placement P = E->GetPlacement();
							J->SetArrayField(TEXT("translation"), NumberArray({ P.translation[0], P.translation[1], P.translation[2] }));
							J->SetArrayField(TEXT("rotation_axis"), NumberArray({ P.rotation_axis[0], P.rotation_axis[1], P.rotation_axis[2] }));
							J->SetNumberField(TEXT("rotation_deg"), P.rotation_deg);
							if (const TOptional<FAerotelicPlacementAnchor>& A = E->GetPlacementAnchor(); A.IsSet())
								J->SetStringField(TEXT("anchor"), FString::Printf(TEXT("%s / %s at u %.4f v %.4f"), *A->Entity, *A->Body, A->U, A->V));
						}
						TArray<TSharedPtr<FJsonValue>> Bodies;
						const TArray<FAerotelicBody>& Bs = E->GetBodies();
						for (int32 i = 0; i < Bs.Num(); ++i)
						{
							TSharedRef<FJsonObject> B = MakeShared<FJsonObject>();
							B->SetStringField(TEXT("name"), Bs[i].Name);
							const aerotelic::BodyStructure& St = E->GetBodyStructure(i);
							if (St.material.HasDensity()) B->SetStringField(TEXT("material"), UTF8_TO_TCHAR(St.material.name.c_str()));
							if (St.skin_thickness > 0.0) B->SetNumberField(TEXT("skin_thickness"), St.skin_thickness);
							if (St.asserted_mass) B->SetNumberField(TEXT("asserted_mass"), *St.asserted_mass);
							Bodies.Add(MakeShared<FJsonValueObject>(B));
						}
						J->SetArrayField(TEXT("bodies"), Bodies);
						Ents.Add(MakeShared<FJsonValueObject>(J));
					}
					S->SetArrayField(TEXT("entities"), Ents);
					TArray<TSharedPtr<FJsonValue>> Masses;
					for (const aerotelic::MassItem& M : Doc->GetMassItems())
						Masses.Add(MakeShared<FJsonValueString>(FString::Printf(TEXT("%s: %.4g at (%.3f, %.3f, %.3f)"), UTF8_TO_TCHAR(M.name.c_str()), M.mass, M.position[0], M.position[1], M.position[2])));
					S->SetArrayField(TEXT("mass_items"), Masses);
					TArray<TSharedPtr<FJsonValue>> Aero, Structural;
					for (const auto& C : Doc->GetLoadCases().aero) Aero.Add(MakeShared<FJsonValueString>(UTF8_TO_TCHAR(C.name.c_str())));
					for (const auto& C : Doc->GetLoadCases().structural) Structural.Add(MakeShared<FJsonValueString>(UTF8_TO_TCHAR(C.name.c_str())));
					S->SetArrayField(TEXT("aero_load_cases"), Aero);
					S->SetArrayField(TEXT("structural_load_cases"), Structural);
					S->SetNumberField(TEXT("trimmed_aero_cases_in_session"), Doc->GetAeroLoadCases().Num());
					S->SetBoolField(TEXT("optimization_running"), Doc->IsOptimizationRunning());
					S->SetStringField(TEXT("optimization_out_dir"), Doc->OptimizationOutDir());
					return MakeShared<FJsonValueObject>(S);
				}
				if (Name == TEXT("scene_yaml"))
				{
					if (Doc->GetEntities().Num() == 0) { Err = TEXT("the scene is empty"); return nullptr; }
					return MakeShared<FJsonValueString>(YamlOf(Doc->BuildProjectFile(Doc->GetCurrentPath())));
				}
				if (Name == TEXT("entity_detail"))
				{
					const std::string Want = TCHAR_TO_UTF8(*ArgStr(TEXT("name")));
					aerotelic::project_yaml::ProjectFile P = Doc->BuildProjectFile(Doc->GetCurrentPath());
					aerotelic::project_yaml::ProjectFile One;
					One.units = P.units;
					One.scale = P.scale;
					for (const auto& E : P.entities) if (E.name == Want) One.entities.push_back(E);
					for (const auto& B : P.booleans) if (B.name == Want) One.booleans.push_back(B);
					if (One.entities.empty() && One.booleans.empty()) { Err = TEXT("no entity named '") + ArgStr(TEXT("name")) + TEXT("'"); return nullptr; }
					return MakeShared<FJsonValueString>(YamlOf(One));
				}
				if (Name == TEXT("measure_entity"))
				{
					AAerotelicEntityActor* E = FindEntity(Doc, ArgStr(TEXT("name")));
					if (E == nullptr) { Err = TEXT("no entity named '") + ArgStr(TEXT("name")) + TEXT("'"); return nullptr; }
					if (E->GetEntityType() == EntityType::Wing)
					{
						const aerotelic::WingModel* W = E->GetModelAs<aerotelic::WingModel>();
						const aerotelic::WingMeasurement M = aerotelic::MeasureWing(*W, &E->GetLastMeshes());
						return MakeShared<FJsonValueString>(UTF8_TO_TCHAR(aerotelic::WingMeasurementToJson(M).c_str()));
					}
					TSharedRef<FJsonObject> J = MakeShared<FJsonObject>();
					J->SetStringField(TEXT("type"), UTF8_TO_TCHAR(aerotelic::project_yaml::EntityTypeName(E->GetEntityType())));
					TArray<TSharedPtr<FJsonValue>> Bodies;
					for (const aerotelic::NamedMesh& NM : E->GetLastMeshes())
					{
						TSharedRef<FJsonObject> B = MakeShared<FJsonObject>();
						B->SetStringField(TEXT("name"), UTF8_TO_TCHAR(NM.name.c_str()));
						B->SetNumberField(TEXT("triangles"), (double)NM.mesh.triangles.size());
						B->SetBoolField(TEXT("closed"), NM.mesh.IsClosedManifold());
						B->SetNumberField(TEXT("volume"), NM.mesh.SignedVolume());
						B->SetNumberField(TEXT("surface_area"), NM.mesh.SurfaceArea());
						const aerotelic::Box3 Bx = NM.mesh.Bounds();
						B->SetArrayField(TEXT("bounds_min"), NumberArray({ Bx.min.x, Bx.min.y, Bx.min.z }));
						B->SetArrayField(TEXT("bounds_max"), NumberArray({ Bx.max.x, Bx.max.y, Bx.max.z }));
						Bodies.Add(MakeShared<FJsonValueObject>(B));
					}
					J->SetArrayField(TEXT("bodies"), Bodies);
					return MakeShared<FJsonValueObject>(J);
				}
				if (Name == TEXT("mass_report"))
				{
					TArray<FAerotelicBooleanOperand> Ops;
					for (const TWeakObjectPtr<AAerotelicEntityActor>& W : Doc->GetEntities())
					{
						if (!W.IsValid() || !W->IsEntityVisible()) continue;
						FAerotelicBooleanOperand Op;
						Op.Entity = W;
						Ops.Add(Op);
					}
					if (Ops.Num() == 0) { Err = TEXT("nothing visible to weigh"); return nullptr; }
					TArray<aerotelic::MassItem> Items = Doc->GetMassItems();
					const FAerotelicMassReport R = ComputeAerotelicMassReport(Ops, 2e-3, Doc->GetUnits(), &Items);
					return MakeShared<FJsonValueString>(FormatAerotelicMassReport(R, Doc->GetUnits()));
				}
				if (Name == TEXT("load_cases"))
				{
					return MakeShared<FJsonValueString>(UTF8_TO_TCHAR(YAML::Dump(aerotelic::project_yaml::EncodeLoadCases(Doc->GetLoadCases())).c_str()));
				}
				if (Name == TEXT("aero_results"))
				{
					TArray<TSharedPtr<FJsonValue>> Out;
					for (const TSharedPtr<FAerotelicAeroLoadCase>& C : Doc->GetAeroLoadCases())
					{
						if (!C.IsValid()) continue;
						TSharedRef<FJsonObject> J = MakeShared<FJsonObject>();
						J->SetStringField(TEXT("name"), C->Name);
						J->SetNumberField(TEXT("dynamic_pressure_pa"), C->DynamicPressure);
						J->SetNumberField(TEXT("alpha_deg"), C->AlphaDeg);
						J->SetNumberField(TEXT("beta_deg"), C->BetaDeg);
						J->SetNumberField(TEXT("delta_deg"), C->DeltaDeg);
						J->SetNumberField(TEXT("CL"), C->CL);
						J->SetNumberField(TEXT("Cm"), C->Cm);
						J->SetNumberField(TEXT("pressure_samples"), (double)C->Samples.size());
						Out.Add(MakeShared<FJsonValueObject>(J));
					}
					return MakeShared<FJsonValueArray>(Out);
				}
				if (Name == TEXT("optimization_status"))
				{
					TSharedRef<FJsonObject> J = MakeShared<FJsonObject>();
					J->SetBoolField(TEXT("running"), Doc->IsOptimizationRunning());
					J->SetStringField(TEXT("out_dir"), Doc->OptimizationOutDir());
					return MakeShared<FJsonValueObject>(J);
				}
				if (Name == TEXT("select_entity"))
				{
					AAerotelicEntityActor* E = FindEntity(Doc, ArgStr(TEXT("name")));
					if (E == nullptr) { Err = TEXT("no entity named '") + ArgStr(TEXT("name")) + TEXT("'"); return nullptr; }
					Doc->SetSelectedEntity(E);
					return MakeShared<FJsonValueString>(TEXT("selected ") + E->EntityName);
				}
				if (Name == TEXT("add_entity_from_project"))
				{
					FString E2;
					const FString Added = AddProjectEntity(ArgStr(TEXT("project")), E2);
					if (Added.IsEmpty()) { Err = E2; return nullptr; }
					Row(TEXT("Added '") + Added + TEXT("' to the scene."), kGood);
					return MakeShared<FJsonValueString>(TEXT("added '") + Added + TEXT("'") + (E2.IsEmpty() ? TEXT("") : TEXT(" (") + E2 + TEXT(")")));
				}
				if (Name == TEXT("save_project"))
				{
					FString Path = ArgStr(TEXT("path"));
					if (Path.IsEmpty()) Path = Doc->GetCurrentPath();
					if (Path.IsEmpty()) { Err = TEXT("the document has no path yet: give one"); return nullptr; }
					if (!Doc->SaveProjectToPath(Path)) { Err = TEXT("the save failed"); return nullptr; }
					Row(TEXT("Saved ") + Path, kGood);
					return MakeShared<FJsonValueString>(TEXT("saved ") + Path);
				}
			}
			catch (const std::exception& E)
			{
				Err = FString(UTF8_TO_TCHAR(E.what()));
				return nullptr;
			}
			Err = TEXT("unknown request '") + Name + TEXT("'");
			return nullptr;
		}

		void HandleAppRequest(const FString& Id, const FString& Name, const TSharedPtr<FJsonObject>& Args)
		{
			FString Err;
			TSharedPtr<FJsonValue> Result = AppCall(Name, Args, Err);
			TSharedRef<FJsonObject> R = MakeShared<FJsonObject>();
			R->SetStringField(TEXT("type"), TEXT("app_response"));
			R->SetStringField(TEXT("id"), Id);
			if (!Err.IsEmpty() || !Result.IsValid()) R->SetStringField(TEXT("error"), Err.IsEmpty() ? TEXT("no result") : Err);
			else R->SetField(TEXT("result"), Result);
			if (InWrite) FPlatformProcess::WritePipe(InWrite, JsonLine(R));
			Row(FString::Printf(TEXT("   (scene: %s%s)"), *Name, Err.IsEmpty() ? TEXT("") : *(TEXT(" -- ") + Err)), kTool);
		}
	};

}

void ShowAerotelicAgentDialog(TFunction<void(const FText&)> Status, const FString& Mode, const FString& RunFolder)
{
	if (TSharedPtr<SWindow> Existing = GWindow.Pin())
	{
		Existing->BringToFront();
		FSlateApplication::Get().SetKeyboardFocus(Existing);
		return;
	}
	TSharedRef<FAgent> A = MakeShared<FAgent>();
	A->Status = Status;
	A->Mode = Mode == TEXT("diagnose") ? TEXT("diagnose") : Mode == TEXT("author") ? TEXT("author") : TEXT("general");
	A->RunFolder = RunFolder;
	if (A->RunFolder.IsEmpty())
		if (UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get()) A->RunFolder = Doc->OptimizationOutDir();
	A->Models = { MakeShared<FString>(TEXT("claude-opus-5")), MakeShared<FString>(TEXT("claude-sonnet-5")) };
	A->ModelChoice = A->Models[0];

	const FVector2D Size(820, 640);
	TSharedRef<SWindow> Window = SNew(SWindow)
		.Title(LOCTEXT("Title", "Agent"))
		.ClientSize(Size)
		.SupportsMaximize(true)
		.SupportsMinimize(true);
	TWeakPtr<SWindow> WeakWindow = Window;

	Window->SetContent(
		SNew(SBorder).Padding(10)
		[
			SNew(SVerticalBox)
			// the mode row
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 10, 0)
				[
					SNew(SCheckBox).Style(FCoreStyle::Get(), "RadioButton")
					.IsChecked_Lambda([A]() { return A->Mode == TEXT("general") ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
					.OnCheckStateChanged_Lambda([A](ECheckBoxState S) { if (S == ECheckBoxState::Checked) A->Mode = TEXT("general"); })
					[ SNew(STextBlock).Text(LOCTEXT("ModeGeneral", "General")) ]
				]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 10, 0)
				[
					SNew(SCheckBox).Style(FCoreStyle::Get(), "RadioButton")
					.IsChecked_Lambda([A]() { return A->Mode == TEXT("author") ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
					.OnCheckStateChanged_Lambda([A](ECheckBoxState S) { if (S == ECheckBoxState::Checked) A->Mode = TEXT("author"); })
					[ SNew(STextBlock).Text(LOCTEXT("ModeAuthor", "Author a wing")) ]
				]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 10, 0)
				[
					SNew(SCheckBox).Style(FCoreStyle::Get(), "RadioButton")
					.IsChecked_Lambda([A]() { return A->Mode == TEXT("diagnose") ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
					.OnCheckStateChanged_Lambda([A](ECheckBoxState S) { if (S == ECheckBoxState::Checked) A->Mode = TEXT("diagnose"); })
					[ SNew(STextBlock).Text(LOCTEXT("ModeDiagnose", "Diagnose a run")) ]
				]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 4, 0) [ SNew(STextBlock).Text(LOCTEXT("RunLabel", "run folder:")) ]
				+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center).Padding(0, 0, 10, 0)
				[
					SAssignNew(A->RunBox, SEditableTextBox).Text(FText::FromString(A->RunFolder))
					.IsEnabled_Lambda([A]() { return A->Mode == TEXT("diagnose"); })
					.OnTextCommitted_Lambda([A](const FText& T, ETextCommit::Type) { A->RunFolder = T.ToString().TrimStartAndEnd(); })
				]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 10, 0)
				[
					SNew(SComboBox<TSharedPtr<FString>>).OptionsSource(&A->Models).InitiallySelectedItem(A->ModelChoice)
					.OnGenerateWidget_Lambda([](TSharedPtr<FString> S) { return SNew(STextBlock).Text(FText::FromString(*S)); })
					.OnSelectionChanged_Lambda([A](TSharedPtr<FString> S, ESelectInfo::Type) { if (S.IsValid()) A->ModelChoice = S; })
					[ SNew(STextBlock).Text_Lambda([A]() { return FText::FromString(A->ModelChoice.IsValid() ? *A->ModelChoice : TEXT("")); }) ]
				]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 6, 0)
				[ SNew(SButton).Text(LOCTEXT("Start", "Start")).ToolTipText(LOCTEXT("StartTip", "Start (or restart) the agent in the chosen mode")).OnClicked_Lambda([A]() { if (A->RunBox.IsValid()) A->RunFolder = A->RunBox->GetText().ToString().TrimStartAndEnd(); A->Start(); return FReply::Handled(); }) ]
				+ SHorizontalBox::Slot().AutoWidth()
				[ SNew(SButton).Text(LOCTEXT("Stop", "Stop")).OnClicked_Lambda([A]() { A->Stop(false); return FReply::Handled(); }) ]
			]
			// the transcript
			+ SVerticalBox::Slot().FillHeight(1.0f).Padding(0, 0, 0, 6)
			[
				SNew(SBorder).Padding(8).BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush")).BorderBackgroundColor(FLinearColor(0.06f, 0.06f, 0.07f))
				[
					SAssignNew(A->Scroll, SScrollBox).ScrollBarAlwaysVisible(true)
					+ SScrollBox::Slot() [ SAssignNew(A->Rows, SVerticalBox) ]
				]
			]
			// the input
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 4)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(0, 0, 6, 0)
				[
					SNew(SBox).HeightOverride(72)
					[
						SAssignNew(A->Input, SMultiLineEditableTextBox).AutoWrapText(true)
						.HintText(LOCTEXT("InputHint", "Describe the wing, answer the agent, or ask for a change -- Enter sends, Shift+Enter for a new line"))
						.OnKeyDownHandler_Lambda([A](const FGeometry&, const FKeyEvent& E) -> FReply
						{
							if (E.GetKey() == EKeys::Enter && !E.IsShiftDown()) { A->SendFromInput(); return FReply::Handled(); }
							return FReply::Unhandled();
						})
					]
				]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Bottom)
				[ SNew(SButton).Text(LOCTEXT("Send", "Send")).IsEnabled_Lambda([A]() { return !A->bBusy; }).OnClicked_Lambda([A]() { A->SendFromInput(); return FReply::Handled(); }) ]
			]
			+ SVerticalBox::Slot().AutoHeight()
			[ SAssignNew(A->StatusText, STextBlock).AutoWrapText(true).ColorAndOpacity(FSlateColor(FLinearColor(0.8f, 0.9f, 0.8f))).Text(LOCTEXT("Idle", "not started -- type a message or press Start")) ]
		]);

	Window->SetOnWindowClosed(FOnWindowClosed::CreateLambda([A](const TSharedRef<SWindow>&)
	{
		A->Stop(true);
		A->Rows.Reset();
		A->Scroll.Reset();
		A->Input.Reset();
		A->StatusText.Reset();
		A->RunBox.Reset();
	}));
	GWindow = Window;
	ShowAerotelicDialogWindow(Window, Size);
	A->Start();
	if (A->Input.IsValid()) FSlateApplication::Get().SetKeyboardFocus(A->Input);
}

#undef LOCTEXT_NAMESPACE
