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

#include "aerotelic/project_yaml.hpp"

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
		FString Mode = TEXT("author");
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
			FString Params = FString::Printf(TEXT("-u \"%s\" --mode %s --model %s"), *Server, *Mode, ModelChoice.IsValid() ? **ModelChoice : TEXT("claude-opus-5"));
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
			if (Type == TEXT("ready"))
			{
				bReady = true;
				SessionDir = Str(O, TEXT("session"));
				SetStatus(FString::Printf(TEXT("ready (%s, %s)"), *Str(O, TEXT("mode")), *Str(O, TEXT("model"))));
				Row(Mode == TEXT("author") ? TEXT("Describe the wing. The agent builds it, measures it, and adds the accepted wing to the scene; follow-ups change it.")
					: TEXT("Ask about the run (or send an empty line for the default question). Each message is one diagnosis."), kTool);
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
		void AddToScene(const FString& ProjectPath)
		{
			if (ProjectPath.IsEmpty()) return;
			UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			if (Doc == nullptr) return;
			try
			{
				const aerotelic::project_yaml::ProjectFile P = aerotelic::project_yaml::LoadProjectYaml(TCHAR_TO_UTF8(*ProjectPath));
				if (P.entities.empty()) { Row(TEXT("The submitted project holds no entity."), kBad); return; }
				FString Err;
				AAerotelicEntityActor* A = Doc->AddEntityFromSpec(P.entities.front(), Err);
				if (A == nullptr) { Row(TEXT("The wing could not be added: ") + Err, kBad); return; }
				Row(FString::Printf(TEXT("Added '%s' to the scene%s"), *A->EntityName, Err.IsEmpty() ? TEXT(".") : *(TEXT(" (") + Err + TEXT(")"))), kGood);
				if (Status) Status(FText::Format(LOCTEXT("AddedFmt", "Agent: added '{0}' to the scene"), FText::FromString(A->EntityName)));
			}
			catch (const std::exception& E)
			{
				Row(TEXT("The submitted project could not be read: ") + FString(UTF8_TO_TCHAR(E.what())), kBad);
			}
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
	A->Mode = Mode == TEXT("diagnose") ? TEXT("diagnose") : TEXT("author");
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
