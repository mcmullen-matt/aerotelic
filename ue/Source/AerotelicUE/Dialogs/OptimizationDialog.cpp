#include "OptimizationDialog.h"

#include "Widgets/SWindow.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SSeparator.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Input/SEditableTextBox.h"
#include "Widgets/Views/STreeView.h"
#include "Widgets/Views/STableRow.h"
#include "Widgets/Input/SComboBox.h"
#include "Framework/Application/SlateApplication.h"
#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "HAL/PlatformProcess.h"
#include "HAL/FileManager.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"

#include "Containers/Ticker.h"
#include "DesktopPlatformModule.h"
#include "IDesktopPlatform.h"

#include "yaml-cpp/yaml.h"

#include "Widgets/AerotelicDialogWindow.h"
#include "Widgets/NumericEntry.h"
#include "Widgets/LinePlot.h"
#include "Widgets/TabStrip.h"
#include "Widgets/Layout/SWrapBox.h"

// Last: OCCT's Handle() macro vs engine headers.
#include "Entity/AerotelicDocumentSubsystem.h"

// The DesktopPlatform / HAL headers above drag in <windows.h>, whose
// GetEnvironmentVariable macro rewrites FPlatformMisc::GetEnvironmentVariable to
// ...VariableW (not a member). Drop the macro: this file makes no Win32 call and
// wants the engine function that returns an FString.
#ifdef GetEnvironmentVariable
#undef GetEnvironmentVariable
#endif

#define LOCTEXT_NAMESPACE "OptimizationDialog"

namespace
{
	// One node of the project YAML hierarchy shown in the tree. A leaf is a
	// numeric scalar the user may pick as a design variable; a branch groups
	// children and carries the path so the whole subtree is addressable.
	struct FVarNode : public TSharedFromThis<FVarNode>
	{
		FString Segment;     // the display label of this level
		FString Path;        // full path, the grammar range_opt.py navigates
		bool bLeaf = false;  // a numeric scalar
		double Value = 0.0;  // the leaf's current value
		TArray<TSharedPtr<FVarNode>> Children;
	};

	// A design variable the user has chosen: a path, its current value, and the
	// absolute min/max bounds (either may be blank = unbounded on that side).
	struct FSelVar
	{
		FString Path;
		double Current = 0.0;
		FString Min, Max;    // as typed; blank means unbounded
	};

	// One predefined constraint function the user may bound. Key must match a
	// CONSTRAINT_FUNCTIONS entry in range_opt.py; the driver reads the raw value
	// the commandlet emits and penalises a design outside [Min, Max].
	struct FConstraintRow
	{
		FString Key;
		FString Label;
		bool bEnabled = false;
		FString Min, Max;    // as typed; blank means unbounded on that side
		TSharedPtr<SEditableTextBox> MinBox, MaxBox;
	};

	// The predefined set (label mirrors the physics; the key is the contract with
	// range_opt.py). To add a function: emit its value from the commandlet, add it
	// to CONSTRAINT_FUNCTIONS in range_opt.py, and add a row here.
	struct FConstraintDef { const TCHAR* Key; const TCHAR* Label; };
	static const FConstraintDef kConstraintDefs[] = {
		{ TEXT("ht_volume"), TEXT("Horizontal tail volume coefficient   V_H = (x_HT - x_cg) S_HT / (mac_wing S_wing)") },
		{ TEXT("vt_volume"), TEXT("Vertical tail volume coefficient   V_V = (x_VT - x_cg) S_VT / (b_wing S_wing)") },
	};

	// Raymer Table 6.4 tail-volume coefficients by aircraft class (plus a
	// small-UAV row), offered as one-click band fills. Clicking a class sets each
	// function's band to the historical value +-20%. {name, V_H, V_V}.
	struct FTailCategory { const TCHAR* Name; double VH; double VV; };
	static const FTailCategory kTailCategories[] = {
		{ TEXT("Sailplane"),        0.50, 0.02 },
		{ TEXT("Homebuilt"),        0.50, 0.04 },
		{ TEXT("GA single"),        0.70, 0.04 },
		{ TEXT("GA twin"),          0.80, 0.07 },
		{ TEXT("Agricultural"),     0.50, 0.04 },
		{ TEXT("Twin turboprop"),   0.90, 0.08 },
		{ TEXT("Jet trainer"),      0.70, 0.06 },
		{ TEXT("Small UAV"),        0.45, 0.03 },
	};

	bool ParseNum(const YAML::Node& Y, double& Out)
	{
		if (!Y.IsScalar()) return false;
		try { Out = Y.as<double>(); return true; }
		catch (...) { return false; }
	}

	// Walk a YAML node into an FVarNode subtree. Non-numeric scalars (names,
	// types, booleans) and branches with no numeric descendant are pruned, so
	// the tree shows only paths that lead to a number. Spline weights and knots
	// are hidden unless bInternals (they are rarely design variables and are the
	// bulk of the leaves); poles stay (a wing's twist/dihedral live there).
	TSharedPtr<FVarNode> BuildNode(const YAML::Node& Y, const FString& Segment, const FString& Path, bool bInternals)
	{
		TSharedPtr<FVarNode> N = MakeShared<FVarNode>();
		N->Segment = Segment;
		N->Path = Path;
		if (Y.IsScalar())
		{
			double D = 0.0;
			if (ParseNum(Y, D)) { N->bLeaf = true; N->Value = D; return N; }
			return nullptr;
		}
		if (Y.IsMap())
		{
			for (YAML::const_iterator It = Y.begin(); It != Y.end(); ++It)
			{
				if (!It->first.IsScalar()) continue;
				const FString Key = UTF8_TO_TCHAR(It->first.Scalar().c_str());
				if (!bInternals && (Key == TEXT("weights") || Key == TEXT("interior_knots") || Key == TEXT("knots"))) continue;
				const FString ChildPath = Path.IsEmpty() ? Key : (Path + TEXT(".") + Key);
				TSharedPtr<FVarNode> C = BuildNode(It->second, Key, ChildPath, bInternals);
				if (C.IsValid()) N->Children.Add(C);
			}
		}
		else if (Y.IsSequence())
		{
			for (size_t i = 0; i < Y.size(); ++i)
			{
				const YAML::Node Elem = Y[i];
				FString Sel, Disp;
				if (Elem.IsMap() && Elem["name"] && Elem["name"].IsScalar())
				{
					const FString Name = UTF8_TO_TCHAR(Elem["name"].Scalar().c_str());
					Sel = FString::Printf(TEXT("[name=%s]"), *Name);
					Disp = Name;
				}
				else
				{
					// Carry the parent key into the display so an unnamed element
					// reads "translation[0]" / "poles[1][1]" instead of a bare
					// "[0]"; the Path (Sel) is unchanged. Named entities keep just
					// their name (the parent node supplies the context).
					Sel = FString::Printf(TEXT("[%d]"), (int32)i);
					Disp = Segment + Sel;
				}
				TSharedPtr<FVarNode> C = BuildNode(Elem, Disp, Path + Sel, bInternals);
				if (C.IsValid()) N->Children.Add(C);
			}
		}
		if (N->Children.Num() == 0) return nullptr;
		return N;
	}

	// Navigate the loaded YAML to the scalar at Path (the same grammar as the
	// tree and range_opt.py); false on any mismatch.
	bool YamlPathGet(const YAML::Node& Root, const FString& Path, double& Out)
	{
		TArray<FString> Tokens;
		FString Cur;
		for (int32 k = 0; k < Path.Len(); ++k)
		{
			const TCHAR c = Path[k];
			if (c == TEXT('.')) { if (!Cur.IsEmpty()) { Tokens.Add(Cur); Cur.Empty(); } }
			else if (c == TEXT('['))
			{
				if (!Cur.IsEmpty()) { Tokens.Add(Cur); Cur.Empty(); }
				FString B = TEXT("[");
				++k;
				while (k < Path.Len() && Path[k] != TEXT(']')) { B.AppendChar(Path[k]); ++k; }
				B.AppendChar(TEXT(']'));
				Tokens.Add(B);
			}
			else { Cur.AppendChar(c); }
		}
		if (!Cur.IsEmpty()) Tokens.Add(Cur);

		// yaml-cpp footgun: a YAML::Node copy SHARES the underlying graph, and
		// Node::operator= assigns CONTENT THROUGH that alias -- so `Node = child`
		// on a cursor that aliases Root would overwrite Root itself (here it turned
		// the project map into the entities sequence, so the whole tree then
		// rendered as "project[0]"). Rebind the handle with reset() instead, and
		// index a CONST node so the non-mutating operator[] is used (the non-const
		// one inserts a missing key before the IsDefined check).
		YAML::Node Node = Root;
		for (const FString& Tok : Tokens)
		{
			const YAML::Node CNode = Node;
			if (Tok.StartsWith(TEXT("[")))
			{
				const FString Sel = Tok.Mid(1, Tok.Len() - 2);
				if (!CNode.IsSequence()) return false;
				if (Sel.StartsWith(TEXT("name=")))
				{
					const FString Name = Sel.Mid(5);
					bool bFound = false;
					for (size_t j = 0; j < CNode.size(); ++j)
					{
						const YAML::Node E = CNode[j];
						if (E.IsMap() && E["name"] && E["name"].IsScalar() && FString(UTF8_TO_TCHAR(E["name"].Scalar().c_str())) == Name)
						{
							Node.reset(E); bFound = true; break;
						}
					}
					if (!bFound) return false;
				}
				else
				{
					const int32 Ix = FCString::Atoi(*Sel);
					if (Ix < 0 || (size_t)Ix >= CNode.size()) return false;
					Node.reset(CNode[Ix]);
				}
			}
			else
			{
				if (!CNode.IsMap()) return false;
				const YAML::Node Child = CNode[std::string(TCHAR_TO_UTF8(*Tok))];
				if (!Child.IsDefined()) return false;
				Node.reset(Child);
			}
		}
		return ParseNum(Node, Out);
	}

	struct FDialog : public TSharedFromThis<FDialog>
	{
		TFunction<void(const FText&)> Status;
		TWeakPtr<SWindow> Window;
		FString ConfigPath;
		YAML::Node RootYaml;
		TArray<TSharedPtr<FVarNode>> Roots;
		TArray<TSharedPtr<FSelVar>> Sel;
		TSharedPtr<STreeView<TSharedPtr<FVarNode>>> Tree;
		TSharedPtr<SVerticalBox> SelBox;
		TSharedPtr<STextBlock> Lbl;
		bool bInternals = false;
		TSharedPtr<SAerotelicTabStrip> Tabs;

		// ---- the Constraints tab (2026-12-04): predefined bounded functions ----
		TArray<FConstraintRow> ConstraintRows;

		// ---- the Run section (2026-12-04): launch range_opt.py and watch it ----
		FString OutDir, GroupsPath, ExtraPath;
		double MaxEvals = 60.0, BudgetHours = 10.0, Passes = 2.0, SizingMaxIter = 12.0, SizingFtol = 1.0e-4, FMin = 6.0, WeightTol = 0.02;
		bool bNoSizing = false;
		TSharedPtr<SEditableTextBox> OutBox, GroupsBox, ExtraBox;
		TSharedPtr<class SAerotelicLinePlot> ConvPlot;
		// Live history plots (2026-12-05): the objective, and ONE selectable series
		// -- a design variable (vs its min/max) OR a constraint function (vs its
		// band) -- chosen from a merged picker. Both read <out>/history.csv; the
		// ticker refreshes them. The picker item IS the history.csv column name
		// (a variable path, or a constraint key like "ht_volume").
		TSharedPtr<class SAerotelicLinePlot> SeriesPlot;
		TArray<TSharedPtr<FString>> SeriesItems;
		TSharedPtr<SComboBox<TSharedPtr<FString>>> SeriesCombo;
		FString SelectedSeries;
		TSharedPtr<STextBlock> RunStatus, InspectText;
		FTSTicker::FDelegateHandle PlotTicker;
		int32 LastHistoryRows = -1;
		// Per-chart user axis limits (blank = auto): [0]=x-min [1]=x-max [2]=y-min [3]=y-max.
		FString ObjAxis[4], SerAxis[4];
		TSharedPtr<SEditableTextBox> ObjAxBox[4], SerAxBox[4];

		// "Wing translation[0]" from "entities[name=Wing].placement.translation[0]".
		static FString ShortLabel(const FString& Path)
		{
			FString Ent;
			const int32 NameAt = Path.Find(TEXT("[name="));
			if (NameAt != INDEX_NONE)
			{
				const int32 Close = Path.Find(TEXT("]"), ESearchCase::IgnoreCase, ESearchDir::FromStart, NameAt);
				if (Close != INDEX_NONE) Ent = Path.Mid(NameAt + 6, Close - (NameAt + 6));
			}
			TArray<FString> Parts;
			Path.ParseIntoArray(Parts, TEXT("."), true);
			FString Tail = Parts.Num() >= 2 ? (Parts[Parts.Num() - 2] + TEXT(".") + Parts.Last()) : (Parts.Num() ? Parts.Last() : Path);
			return Ent.IsEmpty() ? Tail : (Ent + TEXT(" ") + Tail);
		}

		// The merged picker's display for one column id: a readable constraint
		// name, else the short variable label.
		static FString DisplayFor(const FString& Id)
		{
			if (Id == TEXT("ht_volume")) return TEXT("V_H  (constraint)");
			if (Id == TEXT("vt_volume")) return TEXT("V_V  (constraint)");
			if (Id == TEXT("worst_ks")) return TEXT("worst failure index  (KS <= 1)");
			if (Id == TEXT("f1")) return TEXT("first mode f1  (Hz, >= f_min)");
			return ShortLabel(Id);
		}

		// Push the stored axis-limit strings for a chart onto its plot.
		static void ApplyAxis(const TSharedPtr<SAerotelicLinePlot>& Plot, const FString* A)
		{
			auto O = [](const FString& S) -> TOptional<double> { const FString T = S.TrimStartAndEnd(); return T.IsEmpty() ? TOptional<double>() : TOptional<double>(FCString::Atod(*T)); };
			if (Plot.IsValid()) Plot->SetForcedRanges(O(A[0]), O(A[1]), O(A[2]), O(A[3]));
		}

		static FString DefaultConfigPath()
		{
			const UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			if (Doc != nullptr && Doc->HasCurrentPath())
			{
				const FString Path = Doc->GetCurrentPath();
				return FPaths::Combine(FPaths::GetPath(Path), FPaths::GetBaseFilename(Path) + TEXT("_optimization.json"));
			}
			return FPaths::Combine(FPlatformProcess::UserDir(), TEXT("aerotelic_optimization.json"));
		}

		// Serialise the live project to a temp YAML and load its node tree, so
		// the hierarchy and the paths match exactly what range_opt.py navigates.
		bool LoadProjectTree()
		{
			UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			if (Doc == nullptr) return false;
			const FString Temp = FPaths::Combine(FPlatformProcess::UserTempDir(), TEXT("aerotelic_opt_tree.yaml"));
			if (!Doc->SaveProjectToPath(Temp)) return false;
			try { RootYaml = YAML::LoadFile(TCHAR_TO_UTF8(*Temp)); }
			catch (...) { IFileManager::Get().Delete(*Temp); return false; }
			IFileManager::Get().Delete(*Temp);
			return RootYaml.IsDefined() && RootYaml.IsMap();
		}

		void BuildTree()
		{
			Roots.Reset();
			TSharedPtr<FVarNode> Top = BuildNode(RootYaml, TEXT("project"), FString(), bInternals);
			if (Top.IsValid())
			{
				// Mirror the scene graph (and the YAML's intent): the entities
				// themselves -- Wing, Fuselage, VT, HT, ... in project order -- are
				// the top-level rows, not the raw "entities" wrapper. Boolean
				// results are promoted the same way; any other top-level section
				// (load_cases, ...) stays as its own group below the entities.
				for (const TSharedPtr<FVarNode>& Child : Top->Children)
				{
					if (Child->Segment == TEXT("entities") || Child->Segment == TEXT("booleans"))
						Roots.Append(Child->Children);
					else
						Roots.Add(Child);
				}
			}
			if (Tree.IsValid())
			{
				Tree->RequestTreeRefresh();
				for (const TSharedPtr<FVarNode>& R : Roots) Tree->SetItemExpansion(R, false);
				if (Roots.Num() > 0) Tree->SetItemExpansion(Roots[0], true);   // open the first entity (the wing)
			}
		}

		bool Has(const FString& Path) const
		{
			for (const TSharedPtr<FSelVar>& V : Sel) if (V->Path == Path) return true;
			return false;
		}

		void AddPath(const FString& Path, double Value)
		{
			if (Path.IsEmpty() || Has(Path)) return;
			TSharedPtr<FSelVar> V = MakeShared<FSelVar>();
			V->Path = Path;
			V->Current = Value;
			Sel.Add(V);
			RebuildSel();
			Write();
		}

		void Remove(const FString& Path)
		{
			Sel.RemoveAll([&Path](const TSharedPtr<FSelVar>& V) { return V->Path == Path; });
			RebuildSel();
			Write();
		}

		// Keep the merged history-plot picker in step with Sel: the design
		// variables (by path) followed by the predefined constraint functions.
		void RebuildSeriesItems()
		{
			SeriesItems.Reset();
			for (const TSharedPtr<FSelVar>& V : Sel) SeriesItems.Add(MakeShared<FString>(V->Path));
			for (const FConstraintDef& Def : kConstraintDefs) SeriesItems.Add(MakeShared<FString>(FString(Def.Key)));
			// Structural constraints (populated only on a run WITH sizing): the
			// failure index (<= 1) and the first natural frequency (>= f_min).
			SeriesItems.Add(MakeShared<FString>(FString(TEXT("worst_ks"))));
			SeriesItems.Add(MakeShared<FString>(FString(TEXT("f1"))));
			const bool bHas = SeriesItems.ContainsByPredicate([this](const TSharedPtr<FString>& S) { return *S == SelectedSeries; });
			if (!bHas) SelectedSeries = SeriesItems.Num() > 0 ? *SeriesItems[0] : FString();
			if (SeriesCombo.IsValid())
			{
				SeriesCombo->RefreshOptions();
				TSharedPtr<FString>* Found = SeriesItems.FindByPredicate([this](const TSharedPtr<FString>& S) { return *S == SelectedSeries; });
				SeriesCombo->SetSelectedItem(Found ? *Found : nullptr);
			}
		}

		void Write()
		{
			TArray<TSharedPtr<FJsonValue>> Arr;
			for (const TSharedPtr<FSelVar>& V : Sel)
			{
				TSharedRef<FJsonObject> O = MakeShared<FJsonObject>();
				O->SetStringField(TEXT("path"), V->Path);
				const FString Mn = V->Min.TrimStartAndEnd();
				const FString Mx = V->Max.TrimStartAndEnd();
				if (!Mn.IsEmpty()) O->SetNumberField(TEXT("min"), FCString::Atod(*Mn));
				if (!Mx.IsEmpty()) O->SetNumberField(TEXT("max"), FCString::Atod(*Mx));
				Arr.Add(MakeShared<FJsonValueObject>(O));
			}
			// The chosen constraint functions (enabled rows only), a sibling array
			// range_opt.py reads via resolve_constraints: [{function, min?, max?}].
			TArray<TSharedPtr<FJsonValue>> ConArr;
			int32 NConEnabled = 0;
			for (const FConstraintRow& C : ConstraintRows)
			{
				if (!C.bEnabled) continue;
				++NConEnabled;
				TSharedRef<FJsonObject> O = MakeShared<FJsonObject>();
				O->SetStringField(TEXT("function"), C.Key);
				const FString Mn = C.Min.TrimStartAndEnd();
				const FString Mx = C.Max.TrimStartAndEnd();
				if (!Mn.IsEmpty()) O->SetNumberField(TEXT("min"), FCString::Atod(*Mn));
				if (!Mx.IsEmpty()) O->SetNumberField(TEXT("max"), FCString::Atod(*Mx));
				ConArr.Add(MakeShared<FJsonValueObject>(O));
			}

			TSharedRef<FJsonObject> Root = MakeShared<FJsonObject>();
			Root->SetArrayField(TEXT("variables"), Arr);
			if (ConArr.Num() > 0) Root->SetArrayField(TEXT("constraints"), ConArr);
			FString Out;
			const TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&Out);
			FJsonSerializer::Serialize(Root, Writer);
			const bool bOk = FFileHelper::SaveStringToFile(Out, *ConfigPath);
			const FText Msg = bOk
				? FText::Format(LOCTEXT("Saved", "{0} variable(s), {1} constraint(s). Saved to {2}  (run range_opt.py with  --config \"{2}\")"), FText::AsNumber(Sel.Num()), FText::AsNumber(NConEnabled), FText::FromString(ConfigPath))
				: FText::Format(LOCTEXT("SaveFail", "Could not write {0}"), FText::FromString(ConfigPath));
			if (Lbl.IsValid()) Lbl->SetText(Msg);
			if (Status) Status(Msg);
		}

		// ---- the Run section ----
		void DefaultsFromProject()
		{
			const UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			FString Dir, Base;
			if (Doc != nullptr && Doc->HasCurrentPath())
			{
				const FString P = Doc->GetCurrentPath();
				Dir = FPaths::GetPath(P);
				Base = FPaths::GetBaseFilename(P);
			}
			else { Dir = FPlatformProcess::UserDir(); Base = TEXT("aerotelic"); }
			OutDir = FPaths::Combine(Dir, Base + TEXT("_opt"));
			GroupsPath = FPaths::Combine(Dir, TEXT("groups.json"));
			ExtraPath = FPaths::Combine(Dir, Base + TEXT("_extra.json"));
		}

		static FString FindPythonExe()
		{
			TArray<FString> C;
			const FString Env = FPlatformMisc::GetEnvironmentVariable(TEXT("AEROTELIC_MESHLIB_PYTHON"));
			if (!Env.IsEmpty()) C.Add(Env);
			const FString Mamba = FPlatformMisc::GetEnvironmentVariable(TEXT("MAMBA_ROOT_PREFIX"));
			if (!Mamba.IsEmpty()) C.Add(FPaths::Combine(Mamba, TEXT("envs"), TEXT("WingDesigner"), TEXT("python.exe")));
			const FString Home = FPlatformMisc::GetEnvironmentVariable(TEXT("USERPROFILE"));
			if (!Home.IsEmpty()) C.Add(FPaths::Combine(Home, TEXT("micromamba"), TEXT("envs"), TEXT("WingDesigner"), TEXT("python.exe")));
			C.Add(TEXT("C:\\Users\\Matt\\micromamba\\envs\\WingDesigner\\python.exe"));
			for (const FString& P : C) if (FPaths::FileExists(P)) return FPaths::ConvertRelativePathToFull(P);
			return FString();
		}

		static FString ToolsDir() { return FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectDir(), TEXT("tools"))); }
		FString HistoryPath() const { return FPaths::Combine(OutDir.TrimStartAndEnd(), TEXT("history.csv")); }
		void SetRunStatus(const FString& S) { if (RunStatus.IsValid()) RunStatus->SetText(FText::FromString(S)); }

		void Launch()
		{
			UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			if (Doc == nullptr) return;
			if (Doc->IsOptimizationRunning()) { SetRunStatus(TEXT("an optimisation is already running; press Stop first")); return; }
			if (!Doc->HasCurrentPath()) { SetRunStatus(TEXT("save the project first: the optimiser runs on the project file on disk")); return; }
			const FString Python = FindPythonExe();
			if (Python.IsEmpty()) { SetRunStatus(TEXT("the WingDesigner python.exe was not found (set MAMBA_ROOT_PREFIX or AEROTELIC_MESHLIB_PYTHON)")); return; }
			const FString Tools = ToolsDir();
			const FString RangeOpt = FPaths::Combine(Tools, TEXT("range_opt.py"));
			if (!FPaths::FileExists(RangeOpt)) { SetRunStatus(FString::Printf(TEXT("range_opt.py was not found at %s"), *RangeOpt)); return; }
			const FString Project = Doc->GetCurrentPath();
			const FString Out = OutDir.TrimStartAndEnd();
			const FString Groups = GroupsPath.TrimStartAndEnd();
			const FString Extra = ExtraPath.TrimStartAndEnd();
			if (Out.IsEmpty() || Groups.IsEmpty()) { SetRunStatus(TEXT("set the output folder and the groups file")); return; }
			if (!FPaths::FileExists(Groups)) { SetRunStatus(FString::Printf(TEXT("the groups file does not exist: %s"), *Groups)); return; }
			if (Sel.Num() == 0) { SetRunStatus(TEXT("choose at least one design variable above")); return; }
			IFileManager::Get().MakeDirectory(*Out, true);
			Write();   // make sure the --config this dialog authors is current on disk
			const FString LogFile = FPaths::Combine(Out, TEXT("driver_log.txt"));
			FString ExtraArg;
			if (!Extra.IsEmpty() && FPaths::FileExists(Extra)) ExtraArg = FString::Printf(TEXT(" --extra-design \"%s\""), *Extra);
			// cmd /c "<command> > log 2>&1": the shell redirect gives a diagnosable
			// console log, and a tree-kill on Stop reaches python's UnrealEditor-Cmd
			// and wsl grandchildren.
			const FString Inner = FString::Printf(
				TEXT("\"%s\" -u \"%s\" --project \"%s\" --out \"%s\" --groups \"%s\" --config \"%s\"%s --max-evals %d --budget-hours %g --passes %d --sizing-max-iter %d --sizing-ftol %g --f-min %g --weight-tol %g%s > \"%s\" 2>&1"),
				*Python, *RangeOpt, *Project, *Out, *Groups, *ConfigPath, *ExtraArg,
				(int32)MaxEvals, BudgetHours, (int32)Passes, (int32)SizingMaxIter, SizingFtol, FMin, WeightTol,
				bNoSizing ? TEXT(" --no-sizing") : TEXT(""), *LogFile);
			FString ComSpec = FPlatformMisc::GetEnvironmentVariable(TEXT("ComSpec"));
			if (ComSpec.IsEmpty()) ComSpec = TEXT("cmd.exe");
			const FString Params = FString::Printf(TEXT("/c \"%s\""), *Inner);
			FString Err;
			if (!Doc->StartOptimization(ComSpec, Params, Tools, Out, Err)) { SetRunStatus(FString::Printf(TEXT("could not start: %s"), *Err)); return; }
			LastHistoryRows = -1;
			StartTicking();
			SetRunStatus(FString::Printf(TEXT("running -- log and results in %s"), *Out));
		}

		void Stop()
		{
			if (UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get()) Doc->StopOptimization();
			SetRunStatus(TEXT("stopped"));
		}

		void StartTicking()
		{
			if (PlotTicker.IsValid()) return;
			TWeakPtr<FDialog> Weak = AsShared();
			PlotTicker = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([Weak](float) -> bool
			{
				TSharedPtr<FDialog> P = Weak.Pin();
				if (!P.IsValid()) return false;
				P->RefreshPlot();
				return true;
			}), 1.5f);
		}

		void StopTicking()
		{
			if (PlotTicker.IsValid()) { FTSTicker::GetCoreTicker().RemoveTicker(PlotTicker); PlotTicker.Reset(); }
		}

		// Click-to-inspect: show the clicked evaluation's key numbers + the reason
		// it was penalised (the history.csv "notes"). Reads the output folder's CSV.
		void InspectEval(double EvalX)
		{
			if (!InspectText.IsValid()) return;
			TArray<FString> Lines;
			if (!FFileHelper::LoadFileToStringArray(Lines, *HistoryPath()) || Lines.Num() < 2) { InspectText->SetText(LOCTEXT("InspNone", "(no history to inspect)")); return; }
			TArray<FString> Head; Lines[0].ParseIntoArray(Head, TEXT(","), false);
			for (FString& H : Head) H = H.TrimStartAndEnd();
			auto Col = [&Head](const TCHAR* N) -> int32 { const FString S(N); for (int32 i = 0; i < Head.Num(); ++i) if (Head[i] == S) return i; return -1; };
			const int32 cEval = Col(TEXT("eval")), cNotes = Col(TEXT("notes"));
			if (cEval < 0) return;
			const int32 Target = FMath::RoundToInt(EvalX);
			FString Best; int32 BestD = TNumericLimits<int32>::Max();
			for (int32 r = 1; r < Lines.Num(); ++r)
			{
				TArray<FString> Ff; Lines[r].ParseIntoArray(Ff, TEXT(","), false);
				if (Ff.Num() <= cEval) continue;
				const int32 D = FMath::Abs(FCString::Atoi(*Ff[cEval]) - Target);
				if (D < BestD) { BestD = D; Best = Lines[r]; }
			}
			if (Best.IsEmpty()) return;
			TArray<FString> F; Best.ParseIntoArray(F, TEXT(","), false);
			auto Get = [&F](int32 c) -> FString { return (c >= 0 && c < F.Num()) ? F[c].TrimStartAndEnd() : FString(TEXT("-")); };
			FString Msg = FString::Printf(TEXT("eval %s:  J=%s  penalty=%s  feasible=%s   mass=%s kg  L/D=%s   f1=%s  worst_ks=%s   V_H=%s  V_V=%s"),
				*Get(cEval), *Get(Col(TEXT("J"))), *Get(Col(TEXT("penalty"))), *Get(Col(TEXT("feasible"))),
				*Get(Col(TEXT("mass"))), *Get(Col(TEXT("l_over_d"))), *Get(Col(TEXT("f1"))), *Get(Col(TEXT("worst_ks"))),
				*Get(Col(TEXT("ht_volume"))), *Get(Col(TEXT("vt_volume"))));
			if (cNotes >= 0 && F.Num() > cNotes)
			{
				FString Notes;
				for (int32 i = cNotes; i < F.Num(); ++i) { if (i > cNotes) Notes += TEXT(","); Notes += F[i]; }
				Notes = Notes.TrimStartAndEnd().TrimQuotes();
				if (!Notes.IsEmpty()) Msg += FString::Printf(TEXT("\nwhy: %s"), *Notes);
			}
			InspectText->SetText(FText::FromString(Msg));
		}

		void RefreshPlot()
		{
			UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			const bool bRunning = Doc != nullptr && Doc->IsOptimizationRunning();
			TArray<FString> Lines;
			if (!FFileHelper::LoadFileToStringArray(Lines, *HistoryPath()) || Lines.Num() < 2)
			{
				const bool bDir = !OutDir.TrimStartAndEnd().IsEmpty();
				SetRunStatus(bRunning ? TEXT("running -- waiting for the first evaluation...")
					: (bDir ? TEXT("no history.csv in the output folder yet") : TEXT("set an output folder to watch a run")));
				const FText Msg = LOCTEXT("NoHist", "No evaluations yet.");
				if (ConvPlot.IsValid()) ConvPlot->SetMessage(Msg);
				if (SeriesPlot.IsValid()) SeriesPlot->SetMessage(Msg);
				LastHistoryRows = -1;
				return;
			}
			if (Lines.Num() == LastHistoryRows) return;   // unchanged; reset LastHistoryRows to -1 to force a re-render
			LastHistoryRows = Lines.Num();

			TArray<FString> Head; Lines[0].ParseIntoArray(Head, TEXT(","), false);
			for (FString& H : Head) H = H.TrimStartAndEnd();
			auto Col = [&Head](const FString& Name) -> int32 { for (int32 i = 0; i < Head.Num(); ++i) if (Head[i] == Name) return i; return -1; };
			const int32 cEval = Col(TEXT("eval")), cJ = Col(TEXT("J")), cFeas = Col(TEXT("feasible")), cPen = Col(TEXT("penalty"));
			if (cEval < 0) return;

			TArray<TArray<FString>> Rows; Rows.Reserve(Lines.Num());
			for (int32 r = 1; r < Lines.Num(); ++r) { TArray<FString> F; Lines[r].ParseIntoArray(F, TEXT(","), false); Rows.Add(MoveTemp(F)); }
			auto Cell = [](const TArray<FString>& F, int32 c) -> double { return (c >= 0 && F.Num() > c) ? FCString::Atod(*F[c]) : TNumericLimits<double>::Max(); };

			double eMin = TNumericLimits<double>::Max(), eMax = -TNumericLimits<double>::Max();
			for (const TArray<FString>& F : Rows) { const double e = Cell(F, cEval); if (FMath::IsFinite(e)) { eMin = FMath::Min(eMin, e); eMax = FMath::Max(eMax, e); } }
			if (eMax < eMin) { eMin = 0.0; eMax = 1.0; }
			auto FlatLine = [eMin, eMax](double Y, const TCHAR* Label, const FLinearColor& C, bool bRight)
			{
				FAerotelicPlotSeries S; S.Label = Label; S.Color = C; S.bMarkers = false; S.bDashed = true; S.LineWidth = 1.0f; S.bRightAxis = bRight;
				S.Points.Add(FVector2D(eMin, Y)); S.Points.Add(FVector2D(eMax, Y)); return S;
			};

			// 1. objective convergence
			if (cJ >= 0 && ConvPlot.IsValid())
			{
				TArray<FVector2D> BestPts, GreenPts, TealPts, AmberPts;
				double best = TNumericLimits<double>::Max();
				int32 nAll = 0, nFeas = 0, nInBounds = 0; bool bAnySized = false;
				for (const TArray<FString>& F : Rows)
				{
					const double e = Cell(F, cEval), j = Cell(F, cJ);
					if (!FMath::IsFinite(e) || !FMath::IsFinite(j)) continue;
					++nAll; if (j < best) best = j; BestPts.Add(FVector2D(e, best));
					const bool bSized = (cFeas >= 0 && F.Num() > cFeas && F[cFeas].TrimStartAndEnd() == TEXT("True")); if (bSized) bAnySized = true; const bool bPen0 = true
						&& (cPen < 0 || F.Num() <= cPen || FCString::Atod(*F[cPen]) == 0.0);
					if (!bPen0) { AmberPts.Add(FVector2D(e, j)); } else if (bSized) { GreenPts.Add(FVector2D(e, j)); ++nFeas; } else { TealPts.Add(FVector2D(e, j)); ++nInBounds; }
				}
				TArray<FAerotelicPlotSeries> S;
				{ FAerotelicPlotSeries X; X.Label = TEXT("best so far"); X.Color = FLinearColor(0.12f, 0.31f, 0.55f); X.bMarkers = false; X.LineWidth = 1.8f; X.Points = BestPts; S.Add(X); }
				{ FAerotelicPlotSeries X; X.Label = TEXT("feasible (sized)"); X.Color = FLinearColor(0.16f, 0.62f, 0.16f); X.bLine = false; X.MarkerSize = 5.0f; X.Points = GreenPts; S.Add(X); }
				{ FAerotelicPlotSeries X; X.Label = TEXT("in bounds (not sized)"); X.Color = FLinearColor(0.15f, 0.65f, 0.70f); X.bLine = false; X.MarkerSize = 5.0f; X.Points = TealPts; S.Add(X); }
					{ FAerotelicPlotSeries X; X.Label = TEXT("penalised"); X.Color = FLinearColor(0.88f, 0.54f, 0.12f); X.bLine = false; X.MarkerSize = 5.0f; X.Points = AmberPts; S.Add(X); }
				ConvPlot->SetSeries(MoveTemp(S));
				const FString FeasTxt = bAnySized ? FString::Printf(TEXT("%d feasible"), nFeas) : FString::Printf(TEXT("%d in bounds (no sizing: structural constraints not evaluated)"), nInBounds);
					SetRunStatus(FString::Printf(TEXT("%s -- %d evaluation(s), %s, best J %.4f"), bRunning ? TEXT("running") : TEXT("finished"), nAll, *FeasTxt, best));
			}

			// 2. the selected series -- one design variable (vs its min/max) OR one
			//    constraint function (vs its band), from the merged picker. The item
			//    id IS the history.csv column; bounds come from Sel (a variable) or
			//    ConstraintRows (a constraint).
			if (SeriesPlot.IsValid())
			{
				if (SelectedSeries.IsEmpty() && Sel.Num() > 0) SelectedSeries = Sel[0]->Path;
				const int32 cSel = SelectedSeries.IsEmpty() ? -1 : Col(SelectedSeries);
				if (cSel < 0)
				{
					SeriesPlot->SetMessage(LOCTEXT("SerNoCol", "Pick a series above (this run did not record it)."));
				}
				else
				{
					TArray<FVector2D> Pts;
					for (const TArray<FString>& F : Rows) { const double e = Cell(F, cEval), v = Cell(F, cSel); if (FMath::IsFinite(e) && FMath::IsFinite(v)) Pts.Add(FVector2D(e, v)); }
					const bool bCon = (SelectedSeries == TEXT("ht_volume") || SelectedSeries == TEXT("vt_volume"));
					const bool bStruct = (SelectedSeries == TEXT("worst_ks") || SelectedSeries == TEXT("f1"));
					TArray<FAerotelicPlotSeries> S;
					{ FAerotelicPlotSeries X; X.Label = DisplayFor(SelectedSeries); X.Color = bStruct ? FLinearColor(0.88f, 0.45f, 0.16f) : (bCon ? FLinearColor(0.16f, 0.62f, 0.16f) : FLinearColor(0.20f, 0.45f, 0.85f)); X.MarkerSize = 4.0f; X.LineWidth = 1.6f; X.Points = Pts; S.Add(X); }
					FString Mn, Mx; bool bFound = false;
					if (bStruct) { bFound = true; if (SelectedSeries == TEXT("worst_ks")) Mx = TEXT("1"); else Mn = FString::SanitizeFloat(FMin); }
					for (const TSharedPtr<FSelVar>& V : Sel) if (V->Path == SelectedSeries) { Mn = V->Min; Mx = V->Max; bFound = true; break; }
					if (!bFound) for (const FConstraintRow& R : ConstraintRows) if (R.Key == SelectedSeries) { Mn = R.Min; Mx = R.Max; break; }
					Mn = Mn.TrimStartAndEnd(); Mx = Mx.TrimStartAndEnd();
					if (!Mn.IsEmpty()) S.Add(FlatLine(FCString::Atod(*Mn), TEXT("min"), FLinearColor(0.80f, 0.33f, 0.33f), false));
					if (!Mx.IsEmpty()) S.Add(FlatLine(FCString::Atod(*Mx), TEXT("max"), FLinearColor(0.80f, 0.33f, 0.33f), false));
					SeriesPlot->SetAxisLabels(LOCTEXT("EvalX", "evaluation"), FText::FromString(DisplayFor(SelectedSeries)));
					SeriesPlot->SetSeries(MoveTemp(S));
				}
			}
		}

		// The predefined constraint rows, bands pre-filled with the Small-UAV
		// defaults (disabled until the user ticks one or a config enables it).
		void InitConstraints()
		{
			ConstraintRows.Reset();
			double DefVH = 0.45, DefVV = 0.03;   // Small UAV (Raymer-adjacent); overridden by a config
			for (const FTailCategory& Cat : kTailCategories)
				if (FString(Cat.Name) == TEXT("Small UAV")) { DefVH = Cat.VH; DefVV = Cat.VV; }
			for (const FConstraintDef& Def : kConstraintDefs)
			{
				FConstraintRow R;
				R.Key = Def.Key;
				R.Label = Def.Label;
				const double T = (R.Key == TEXT("vt_volume")) ? DefVV : DefVH;
				R.Min = FString::Printf(TEXT("%g"), T * 0.8);
				R.Max = FString::Printf(TEXT("%g"), T * 1.2);
				ConstraintRows.Add(R);
			}
		}

		void Load()
		{
			FString Text;
			if (!FFileHelper::LoadFileToString(Text, *ConfigPath)) return;
			TSharedPtr<FJsonObject> Root;
			const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Text);
			if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid()) return;
			const TArray<TSharedPtr<FJsonValue>>* Arr = nullptr;
			if (Root->TryGetArrayField(TEXT("variables"), Arr))
			{
				for (const TSharedPtr<FJsonValue>& Val : *Arr)
				{
					const TSharedPtr<FJsonObject> O = Val.IsValid() ? Val->AsObject() : nullptr;
					if (!O.IsValid()) continue;
					FString Path;
					if (!O->TryGetStringField(TEXT("path"), Path) || Path.IsEmpty()) continue;   // path-format only
					if (Has(Path)) continue;
					TSharedPtr<FSelVar> V = MakeShared<FSelVar>();
					V->Path = Path;
					double Cur = 0.0;
					if (YamlPathGet(RootYaml, Path, Cur)) V->Current = Cur;
					double D = 0.0;
					if (O->TryGetNumberField(TEXT("min"), D)) V->Min = FString::Printf(TEXT("%g"), D);
					if (O->TryGetNumberField(TEXT("max"), D)) V->Max = FString::Printf(TEXT("%g"), D);
					Sel.Add(V);
				}
			}
			const TArray<TSharedPtr<FJsonValue>>* ConArr = nullptr;
			if (Root->TryGetArrayField(TEXT("constraints"), ConArr))
			{
				for (const TSharedPtr<FJsonValue>& Val : *ConArr)
				{
					const TSharedPtr<FJsonObject> O = Val.IsValid() ? Val->AsObject() : nullptr;
					if (!O.IsValid()) continue;
					FString Key;
					if (!O->TryGetStringField(TEXT("function"), Key)) continue;
					FConstraintRow* R = ConstraintRows.FindByPredicate([&Key](const FConstraintRow& C) { return C.Key == Key; });
					if (R == nullptr) continue;   // a function this build does not know
					R->bEnabled = true;
					double D = 0.0;
					R->Min = O->TryGetNumberField(TEXT("min"), D) ? FString::Printf(TEXT("%g"), D) : FString();
					R->Max = O->TryGetNumberField(TEXT("max"), D) ? FString::Printf(TEXT("%g"), D) : FString();
				}
			}
		}

		void RebuildSel()
		{
			RebuildSeriesItems();   // keep the history-plot series picker in sync with Sel
			if (!SelBox.IsValid()) return;
			SelBox->ClearChildren();
			SelBox->AddSlot().AutoHeight().Padding(0, 0, 0, 4)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().FillWidth(1.0f) [ SNew(STextBlock).Text(LOCTEXT("ColPath", "Variable (project path)")).ColorAndOpacity(FSlateColor(FLinearColor(0.7f, 0.8f, 0.95f))) ]
				+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0) [ SNew(SBox).WidthOverride(90.0f) [ SNew(STextBlock).Text(LOCTEXT("ColCur", "current")).ColorAndOpacity(FSlateColor(FLinearColor(0.7f, 0.8f, 0.95f))) ] ]
				+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0) [ SNew(SBox).WidthOverride(90.0f) [ SNew(STextBlock).Text(LOCTEXT("ColMin2", "min")).ColorAndOpacity(FSlateColor(FLinearColor(0.7f, 0.8f, 0.95f))) ] ]
				+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0) [ SNew(SBox).WidthOverride(90.0f) [ SNew(STextBlock).Text(LOCTEXT("ColMax2", "max")).ColorAndOpacity(FSlateColor(FLinearColor(0.7f, 0.8f, 0.95f))) ] ]
				+ SHorizontalBox::Slot().AutoWidth() [ SNew(SBox).WidthOverride(70.0f) ]
			];
			if (Sel.Num() == 0)
			{
				SelBox->AddSlot().AutoHeight().Padding(2)
				[ SNew(STextBlock).Text(LOCTEXT("NoVars", "No variables yet. Expand the tree above and press Add on a value to make it a design variable.")).ColorAndOpacity(FSlateColor(FLinearColor(0.6f, 0.6f, 0.6f))) ];
				return;
			}
			TSharedRef<FDialog> Self = SharedThis(this);
			for (const TSharedPtr<FSelVar>& V : Sel)
			{
				SelBox->AddSlot().AutoHeight().Padding(0, 0, 0, 2)
				[
					SNew(SBorder).Padding(4)
					[
						SNew(SHorizontalBox)
						+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center)
						[ SNew(STextBlock).Text(FText::FromString(V->Path)).ToolTipText(FText::FromString(V->Path)) ]
						+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0).VAlign(VAlign_Center)
						[ SNew(SBox).WidthOverride(90.0f) [ SNew(STextBlock).Text(FText::FromString(FString::Printf(TEXT("%g"), V->Current))) ] ]
						+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0).VAlign(VAlign_Center)
						[ SNew(SBox).WidthOverride(90.0f) [ SNew(SEditableTextBox).Text(FText::FromString(V->Min)).HintText(LOCTEXT("Blank", "(none)"))
							.OnTextCommitted_Lambda([Self, V](const FText& T, ETextCommit::Type) { V->Min = T.ToString(); Self->Write(); }) ] ]
						+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0).VAlign(VAlign_Center)
						[ SNew(SBox).WidthOverride(90.0f) [ SNew(SEditableTextBox).Text(FText::FromString(V->Max)).HintText(LOCTEXT("Blank2", "(none)"))
							.OnTextCommitted_Lambda([Self, V](const FText& T, ETextCommit::Type) { V->Max = T.ToString(); Self->Write(); }) ] ]
						+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
						[ SNew(SBox).WidthOverride(70.0f) [ SNew(SButton).Text(LOCTEXT("Remove", "Remove")).HAlign(HAlign_Center)
							.OnClicked_Lambda([Self, Path = V->Path]() { Self->Remove(Path); return FReply::Handled(); }) ] ]
					]
				];
			}
		}

		TSharedRef<ITableRow> OnGenerateRow(TSharedPtr<FVarNode> Node, const TSharedRef<STableViewBase>& Owner)
		{
			TSharedRef<FDialog> Self = SharedThis(this);
			TSharedRef<SHorizontalBox> Box = SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
				[ SNew(STextBlock).Text(FText::FromString(Node->Segment)) ];
			if (Node->bLeaf)
			{
				Box->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(8, 0, 0, 0)
				[ SNew(STextBlock).Text(FText::FromString(FString::Printf(TEXT("= %g"), Node->Value))).ColorAndOpacity(FSlateColor(FLinearColor(0.7f, 0.9f, 0.7f))) ];
				Box->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(10, 0, 0, 0)
				[ SNew(SButton).Text(LOCTEXT("Add", "Add")).ContentPadding(FMargin(6, 0))
					.IsEnabled_Lambda([Self, Path = Node->Path]() { return !Self->Has(Path); })
					.OnClicked_Lambda([Self, Node]() { Self->AddPath(Node->Path, Node->Value); return FReply::Handled(); }) ];
			}
			return SNew(STableRow<TSharedPtr<FVarNode>>, Owner)[ Box ];
		}
	};

	TSharedRef<SWidget> MakeGroup(const FText& Title, TSharedRef<SWidget> Body)
	{
		return SNew(SBorder).Padding(8)
			[
				SNew(SVerticalBox)
				+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
				[ SNew(STextBlock).Text(Title).ColorAndOpacity(FSlateColor(FLinearColor(0.8f, 0.85f, 1.0f))) ]
				+ SVerticalBox::Slot().AutoHeight() [ Body ]
			];
	}

	const TCHAR* kHelp = TEXT(
		"OPTIMIZATION VARIABLES\n\n"
		"Pick the numeric fields of the project the range optimiser (ue/tools/range_opt.py) may change over one run. The tree is the project's own hierarchy (entities, their planforms and structure, the load cases); expand it and press Add on a value to make it a design variable. "
		"Each chosen variable gets a minimum and a maximum -- ABSOLUTE constants in the field's own units (metres, degrees, dimensionless), not multipliers. Either bound may be left blank for unbounded on that side. The search starts from the value currently in the project.\n\n"
		"Spline weights and knots are hidden by default (they are rarely design variables); tick the box to show them. Airfoil and curve pole coordinates are present if you expand into a curve.\n\n"
		"The choices are written to a sidecar file beside the project, <project>_optimization.json; the project YAML itself is not touched. Pass it to the driver:\n"
		"    python range_opt.py --project my_drone.yaml --out <run_dir> --groups groups.json --config <project>_optimization.json\n"
		"range_opt writes a per-evaluation copy of the project with your variables set to the values the simplex chooses, so any field you pick is varied directly.\n\n"
		"Notes: a structure thickness is also sized by the inner TACS loop -- picking it here would have the two fight, so prefer geometry. For a NURBS-planform wing, 'chord' is not a single field; it lives in the leading/trailing-edge curve poles. A changed set of variables needs a FRESH --out (the evaluation cache is keyed on the design vector).");

	const TCHAR* kConstraintHelp = TEXT(
		"CONSTRAINTS\n\n"
		"A constraint holds a DERIVED quantity (not a design variable) inside a band. Tick a function and give it a minimum and a maximum -- absolute values of the coefficient, either may be blank for unbounded. A design whose value leaves [min, max] is penalised in proportion to how far it strays, so it is never chosen as the feasible best and the simplex is steered back.\n\n"
		"TAIL VOLUME COEFFICIENTS. These size the tail against the wing. The moment arm is measured from the aircraft centre of gravity to the tail's aerodynamic centre (the quarter-chord of its mean aerodynamic chord) -- the stability convention (Etkin, Roskam):\n"
		"    horizontal:  V_H = (x_HT - x_cg) * S_HT / (mac_wing * S_wing)\n"
		"    vertical:    V_V = (x_VT - x_cg) * S_VT / (b_wing  * S_wing)\n"
		"The horizontal coefficient is normalised by the wing mean aerodynamic chord, the vertical by the wing span (the pitch vs. yaw length scales). The tail aerodynamic centre, wing MAC/area/span and the CG are all taken from the built geometry and the mass model (point masses included). A single centreline fin's area is counted once.\n\n"
		"Typical values (Raymer, Table 6.4): V_H about 0.5-0.8 and V_V about 0.02-0.07 for light aircraft; small UAVs run a little lower (V_H ~0.45, V_V ~0.03). The preset buttons fill both bands at a class's historical value +-20%; edit freely afterwards.\n\n"
		"The tails are found by name (Wing / HT / VT) with a geometric fallback (a vertical surface is the fin; an aft horizontal surface is the tailplane). Saved to the same <project>_optimization.json the variables use.");
}

void ShowAerotelicOptimizationDialog(TFunction<void(const FText&)> Status)
{
	UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
	if (Doc == nullptr || Doc->GetEntities().Num() == 0)
	{
		if (Status) Status(LOCTEXT("NoProject", "Open or build a project first: the optimization variables are its fields."));
		return;
	}

	const FVector2D Size(1000, 1180);   // taller: two 1/3-height charts + the controls fit
	TSharedRef<SWindow> Window = SNew(SWindow)
		.Title(LOCTEXT("Title", "Optimization"))
		.ClientSize(Size)
		.SupportsMaximize(true)
		.SupportsMinimize(true);

	TSharedRef<FDialog> D = MakeShared<FDialog>();
	D->Status = Status;
	D->Window = Window;
	D->ConfigPath = FDialog::DefaultConfigPath();
	if (!D->LoadProjectTree())
	{
		if (Status) Status(LOCTEXT("NoTree", "Could not read the project's variables."));
		return;
	}
	D->InitConstraints();
	D->Load();

	TSharedRef<SWidget> TreeGroup = MakeGroup(LOCTEXT("TreeGroup", "Project variables (expand, then Add a value)"),
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
		[
			SNew(SCheckBox)
			.IsChecked_Lambda([D]() { return D->bInternals ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
			.OnCheckStateChanged_Lambda([D](ECheckBoxState St) { D->bInternals = (St == ECheckBoxState::Checked); D->BuildTree(); })
			[ SNew(STextBlock).Text(LOCTEXT("ShowInternals", "Show spline weights and knots")) ]
		]
		+ SVerticalBox::Slot().AutoHeight()
		[
			SNew(SBox).HeightOverride(240.0f)
			[
				SAssignNew(D->Tree, STreeView<TSharedPtr<FVarNode>>)
				.TreeItemsSource(&D->Roots)
				.OnGenerateRow_Lambda([D](TSharedPtr<FVarNode> N, const TSharedRef<STableViewBase>& O) { return D->OnGenerateRow(N, O); })
				.OnGetChildren_Lambda([](TSharedPtr<FVarNode> N, TArray<TSharedPtr<FVarNode>>& Out) { if (N.IsValid()) Out.Append(N->Children); })
				.SelectionMode(ESelectionMode::Single)
			]
		]);

	D->DefaultsFromProject();

	auto PickParent = [D]() -> const void*
	{
		TSharedPtr<SWindow> Win = D->Window.Pin();
		return Win.IsValid() ? FSlateApplication::Get().FindBestParentWindowHandleForDialogs(Win.ToSharedRef()) : nullptr;
	};
	auto Browse = [PickParent](TSharedPtr<SEditableTextBox> Box, FString* Target, bool bDir, FString Title)
	{
		IDesktopPlatform* Desktop = FDesktopPlatformModule::Get();
		if (Desktop == nullptr || !Box.IsValid()) return;
		const FString Start = Box->GetText().ToString();
		if (bDir)
		{
			FString Picked;
			if (Desktop->OpenDirectoryDialog(PickParent(), Title, Start, Picked)) { *Target = FPaths::ConvertRelativePathToFull(Picked); Box->SetText(FText::FromString(*Target)); }
		}
		else
		{
			TArray<FString> Files;
			if (Desktop->OpenFileDialog(PickParent(), Title, FPaths::GetPath(Start), FPaths::GetCleanFilename(Start), TEXT("JSON (*.json)|*.json|All Files (*.*)|*.*"), EFileDialogFlags::None, Files) && Files.Num() > 0)
			{ *Target = FPaths::ConvertRelativePathToFull(Files[0]); Box->SetText(FText::FromString(*Target)); }
		}
	};
	auto Num = [](const FText& Label, TFunction<double()> Get, TFunction<void(double)> Set, double Min, double Max, double Delta)
	{
		return SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 4, 0) [ SNew(STextBlock).Text(Label) ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 14, 0)
			[ SNew(SBox).WidthOverride(78.0f) [ SNew(SAerotelicNumericEntry).Value_Lambda([Get]() { return Get(); }).MinValue(Min).MaxValue(Max).Delta(Delta).LiveUpdate(false).OnValueCommitted_Lambda([Set](double V, ETextCommit::Type) { Set(V); }) ] ];
	};

	TSharedRef<SWidget> ControlsGroup = MakeGroup(LOCTEXT("RunGroup", "Run the optimiser"),
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0) [ SNew(SBox).WidthOverride(92.0f) [ SNew(STextBlock).Text(LOCTEXT("OutLbl", "Output folder:")) ] ]
			+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center) [ SAssignNew(D->OutBox, SEditableTextBox).Text(FText::FromString(D->OutDir)).OnTextCommitted_Lambda([D](const FText& T, ETextCommit::Type) { D->OutDir = T.ToString(); D->LastHistoryRows = -1; D->RefreshPlot(); }) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0, 0, 0).VAlign(VAlign_Center) [ SNew(SButton).Text(LOCTEXT("BrowseOut", "Browse...")).OnClicked_Lambda([D, Browse]() { Browse(D->OutBox, &D->OutDir, true, TEXT("Output folder")); D->LastHistoryRows = -1; D->RefreshPlot(); return FReply::Handled(); }) ]
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0) [ SNew(SBox).WidthOverride(92.0f) [ SNew(STextBlock).Text(LOCTEXT("GroupsLbl", "Groups file:")) ] ]
			+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center) [ SAssignNew(D->GroupsBox, SEditableTextBox).Text(FText::FromString(D->GroupsPath)).OnTextCommitted_Lambda([D](const FText& T, ETextCommit::Type) { D->GroupsPath = T.ToString(); }) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0, 0, 0).VAlign(VAlign_Center) [ SNew(SButton).Text(LOCTEXT("BrowseGroups", "Browse...")).OnClicked_Lambda([D, Browse]() { Browse(D->GroupsBox, &D->GroupsPath, false, TEXT("Sizing groups JSON")); return FReply::Handled(); }) ]
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0) [ SNew(SBox).WidthOverride(92.0f) [ SNew(STextBlock).Text(LOCTEXT("ExtraLbl", "Extra design:")) ] ]
			+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center) [ SAssignNew(D->ExtraBox, SEditableTextBox).Text(FText::FromString(D->ExtraPath)).HintText(LOCTEXT("ExtraHint", "(optional JSON of fixed skins/trim)")).OnTextCommitted_Lambda([D](const FText& T, ETextCommit::Type) { D->ExtraPath = T.ToString(); }) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0, 0, 0).VAlign(VAlign_Center) [ SNew(SButton).Text(LOCTEXT("BrowseExtra", "Browse...")).OnClicked_Lambda([D, Browse]() { Browse(D->ExtraBox, &D->ExtraPath, false, TEXT("Extra-design JSON")); return FReply::Handled(); }) ]
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 6)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth() [ Num(LOCTEXT("MaxEvals", "Max evals:"), [D]() { return D->MaxEvals; }, [D](double V) { D->MaxEvals = V; }, 1, 100000, 1) ]
			+ SHorizontalBox::Slot().AutoWidth() [ Num(LOCTEXT("Budget", "Budget h:"), [D]() { return D->BudgetHours; }, [D](double V) { D->BudgetHours = V; }, 0.1, 1000, 0.5) ]
			+ SHorizontalBox::Slot().AutoWidth() [ Num(LOCTEXT("Passes", "Passes:"), [D]() { return D->Passes; }, [D](double V) { D->Passes = V; }, 1, 5, 1) ]
			+ SHorizontalBox::Slot().AutoWidth() [ Num(LOCTEXT("SizeIter", "Sizing iters:"), [D]() { return D->SizingMaxIter; }, [D](double V) { D->SizingMaxIter = V; }, 1, 100, 1) ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
			  [ SNew(SCheckBox).IsChecked_Lambda([D]() { return D->bNoSizing ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; }).OnCheckStateChanged_Lambda([D](ECheckBoxState St) { D->bNoSizing = (St == ECheckBoxState::Checked); }) [ SNew(STextBlock).Text(LOCTEXT("NoSizing", "No sizing (geometry only, faster)")) ] ]
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 4)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 8, 0) [ SNew(SButton).Text(LOCTEXT("Run", "Run")).OnClicked_Lambda([D]() { D->Launch(); return FReply::Handled(); }) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 8, 0) [ SNew(SButton).Text(LOCTEXT("StopBtn", "Stop")).OnClicked_Lambda([D]() { D->Stop(); return FReply::Handled(); }) ]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 8, 0) [ SNew(SButton).Text(LOCTEXT("RefreshBtn", "Refresh")).ToolTipText(LOCTEXT("RefreshTip", "Re-read the output folder's history.csv now")).OnClicked_Lambda([D]() { D->LastHistoryRows = -1; D->RefreshPlot(); return FReply::Handled(); }) ]
			+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center) [ SAssignNew(D->RunStatus, STextBlock).AutoWrapText(true).ColorAndOpacity(FSlateColor(FLinearColor(0.8f, 0.9f, 0.8f))).Text(LOCTEXT("Idle", "idle")) ]
		]
	);

	// Two live charts for the Optimization-process tab: the objective (height = 1/3
	// of the window) and ONE picked series -- a design variable (vs its min/max) or
	// a constraint function (vs its band), from a merged dropdown -- at least 1/3 of
	// the window, filling the rest. Each chart has its own axis-limit row (blank = auto).
	const float ThirdH = (float)(Size.Y / 3.0);
	auto AxisRow = [D](const FText& Caption, FString* A, TSharedPtr<SEditableTextBox>* B, bool bObj)
	{
		auto Commit = [D, A, bObj](int32 i, const FText& T) { A[i] = T.ToString(); FDialog::ApplyAxis(bObj ? D->ConvPlot : D->SeriesPlot, A); };
		return SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0) [ SNew(STextBlock).Text(Caption).ColorAndOpacity(FSlateColor(FLinearColor(0.7f, 0.8f, 0.95f))) ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 3, 0) [ SNew(STextBlock).Text(LOCTEXT("AxX", "x")) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 3, 0) [ SNew(SBox).WidthOverride(54.0f) [ SAssignNew(B[0], SEditableTextBox).HintText(LOCTEXT("AxMn", "min")).OnTextCommitted_Lambda([Commit](const FText& T, ETextCommit::Type) { Commit(0, T); }) ] ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 12, 0) [ SNew(SBox).WidthOverride(54.0f) [ SAssignNew(B[1], SEditableTextBox).HintText(LOCTEXT("AxMx", "max")).OnTextCommitted_Lambda([Commit](const FText& T, ETextCommit::Type) { Commit(1, T); }) ] ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 3, 0) [ SNew(STextBlock).Text(LOCTEXT("AxY", "y")) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 3, 0) [ SNew(SBox).WidthOverride(54.0f) [ SAssignNew(B[2], SEditableTextBox).HintText(LOCTEXT("AxMn2", "min")).OnTextCommitted_Lambda([Commit](const FText& T, ETextCommit::Type) { Commit(2, T); }) ] ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 10, 0) [ SNew(SBox).WidthOverride(54.0f) [ SAssignNew(B[3], SEditableTextBox).HintText(LOCTEXT("AxMx2", "max")).OnTextCommitted_Lambda([Commit](const FText& T, ETextCommit::Type) { Commit(3, T); }) ] ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center) [ SNew(SButton).Text(LOCTEXT("AxAuto", "Auto")).ToolTipText(LOCTEXT("AxAutoTip", "Clear these limits (auto-fit to the data)")).OnClicked_Lambda([D, A, B, bObj]() { for (int32 i = 0; i < 4; ++i) { A[i].Empty(); if (B[i].IsValid()) B[i]->SetText(FText::GetEmpty()); } FDialog::ApplyAxis(bObj ? D->ConvPlot : D->SeriesPlot, A); return FReply::Handled(); }) ];
	};

	TSharedRef<SWidget> RunTab =
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight() [ ControlsGroup ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 2, 0, 0) [ SAssignNew(D->InspectText, STextBlock).AutoWrapText(true).ColorAndOpacity(FSlateColor(FLinearColor(0.75f, 0.85f, 0.95f))).Text(LOCTEXT("InspectHint", "Click a point in a chart to inspect that evaluation (its trim, structural numbers, and why it was penalised).")) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 6, 0, 2) [ AxisRow(LOCTEXT("ObjAxes", "Objective axes   "), D->ObjAxis, D->ObjAxBox, true) ]
		+ SVerticalBox::Slot().AutoHeight() [ SNew(SBox).HeightOverride(ThirdH) [ SAssignNew(D->ConvPlot, SAerotelicLinePlot).Title(LOCTEXT("ConvTitle", "Objective")).XLabel(LOCTEXT("ConvX", "evaluation")).YLabel(LOCTEXT("ConvY", "objective J")) ] ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 6, 0, 2)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 6, 0) [ SNew(STextBlock).Text(LOCTEXT("SeriesPick", "Series:")) ]
			+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center)
			[
				SAssignNew(D->SeriesCombo, SComboBox<TSharedPtr<FString>>)
				.OptionsSource(&D->SeriesItems)
				.OnGenerateWidget_Lambda([](TSharedPtr<FString> In) { return SNew(STextBlock).Text(FText::FromString(FDialog::DisplayFor(In.IsValid() ? *In : FString()))); })
				.OnSelectionChanged_Lambda([D](TSharedPtr<FString> In, ESelectInfo::Type) { if (In.IsValid()) { D->SelectedSeries = *In; D->LastHistoryRows = -1; D->RefreshPlot(); } })
				[ SNew(STextBlock).Text_Lambda([D]() { return FText::FromString(D->SelectedSeries.IsEmpty() ? FString(TEXT("(pick a series)")) : FDialog::DisplayFor(D->SelectedSeries)); }) ]
			]
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 2) [ AxisRow(LOCTEXT("SerAxes", "Series axes   "), D->SerAxis, D->SerAxBox, false) ]
		+ SVerticalBox::Slot().FillHeight(1.0f) [ SNew(SBox).MinDesiredHeight(ThirdH) [ SAssignNew(D->SeriesPlot, SAerotelicLinePlot).Title(LOCTEXT("SerTitle", "Design variable / constraint vs its bounds")).XLabel(LOCTEXT("ConvX", "evaluation")).YLabel(LOCTEXT("SerY", "value")) ] ];

	// ---- Tab 1: Design variables (the tree + the selected-variable list) ----
	TSharedRef<SWidget> VarsTab =
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
		[ TreeGroup ]
		+ SVerticalBox::Slot().FillHeight(1.0f).Padding(0, 0, 0, 8)
		[
			MakeGroup(LOCTEXT("SelGroup", "Design variables (absolute bounds, blank = unbounded)"),
				SNew(SVerticalBox)
				+ SVerticalBox::Slot().FillHeight(1.0f)
				[ SNew(SScrollBox) + SScrollBox::Slot() [ SAssignNew(D->SelBox, SVerticalBox) ] ]
				+ SVerticalBox::Slot().AutoHeight().Padding(0, 6, 0, 0)
				[
					SNew(SButton).Text(LOCTEXT("ClearAll", "Clear all"))
					.OnClicked_Lambda([D]() { D->Sel.Reset(); D->RebuildSel(); D->Write(); return FReply::Handled(); })
				])
		]
		+ SVerticalBox::Slot().AutoHeight()
		[ SAssignNew(D->Lbl, STextBlock).AutoWrapText(true).ColorAndOpacity(FSlateColor(FLinearColor(0.85f, 0.85f, 0.85f))) ];

	// ---- Tab 4: Constraints (predefined bounded functions) ----
	TSharedRef<SVerticalBox> ConRows = SNew(SVerticalBox);
	for (int32 i = 0; i < D->ConstraintRows.Num(); ++i)
	{
		ConRows->AddSlot().AutoHeight().Padding(0, 4)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
				[ SNew(SCheckBox)
					.IsChecked_Lambda([D, i]() { return D->ConstraintRows[i].bEnabled ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
					.OnCheckStateChanged_Lambda([D, i](ECheckBoxState St) { D->ConstraintRows[i].bEnabled = (St == ECheckBoxState::Checked); D->Write(); }) ]
				+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center).Padding(6, 0, 0, 0)
				[ SNew(STextBlock).AutoWrapText(true).Text(FText::FromString(D->ConstraintRows[i].Label)) ]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(28, 2, 0, 0)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 4, 0) [ SNew(STextBlock).Text(LOCTEXT("ConMin", "min")) ]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 14, 0) [ SNew(SBox).WidthOverride(90.0f) [ SAssignNew(D->ConstraintRows[i].MinBox, SEditableTextBox).Text(FText::FromString(D->ConstraintRows[i].Min)).OnTextCommitted_Lambda([D, i](const FText& T, ETextCommit::Type) { D->ConstraintRows[i].Min = T.ToString(); D->Write(); }) ] ]
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 4, 0) [ SNew(STextBlock).Text(LOCTEXT("ConMax", "max")) ]
				+ SHorizontalBox::Slot().AutoWidth() [ SNew(SBox).WidthOverride(90.0f) [ SAssignNew(D->ConstraintRows[i].MaxBox, SEditableTextBox).Text(FText::FromString(D->ConstraintRows[i].Max)).OnTextCommitted_Lambda([D, i](const FText& T, ETextCommit::Type) { D->ConstraintRows[i].Max = T.ToString(); D->Write(); }) ] ]
			]
		];
	}
	TSharedRef<SWrapBox> CatWrap = SNew(SWrapBox).UseAllottedSize(true).InnerSlotPadding(FVector2D(4, 4));
	for (const FTailCategory& Cat : kTailCategories)
	{
		const FString Name = Cat.Name;
		const double VH = Cat.VH, VV = Cat.VV;
		CatWrap->AddSlot()
		[
			SNew(SButton)
			.Text(FText::FromString(Name))
			.ToolTipText(FText::FromString(FString::Printf(TEXT("V_H %.2f, V_V %.3f  (fills both bands at +-20%%)"), VH, VV)))
			.OnClicked_Lambda([D, VH, VV]()
			{
				for (FConstraintRow& R : D->ConstraintRows)
				{
					const double T = (R.Key == TEXT("vt_volume")) ? VV : VH;
					R.bEnabled = true;
					R.Min = FString::Printf(TEXT("%g"), T * 0.8);
					R.Max = FString::Printf(TEXT("%g"), T * 1.2);
					if (R.MinBox.IsValid()) R.MinBox->SetText(FText::FromString(R.Min));
					if (R.MaxBox.IsValid()) R.MaxBox->SetText(FText::FromString(R.Max));
				}
				D->Write();
				return FReply::Handled();
			})
		];
	}
	TSharedRef<SWidget> ConstraintsTab =
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
		[ SNew(STextBlock).AutoWrapText(true)
			.Text(LOCTEXT("ConIntro", "Hold a derived quantity inside a band. Tick a function and set an absolute minimum and maximum (either may be blank = unbounded); a design whose value leaves the band is penalised, so the optimiser is steered back. Saved to the same <project>_optimization.json.")) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
		[ MakeGroup(LOCTEXT("ConFuncs", "Constraint functions"), ConRows) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
		[ MakeGroup(LOCTEXT("ConPresets", "Typical bands by class (Raymer Table 6.4) -- click to fill both"), CatWrap) ]
		+ SVerticalBox::Slot().FillHeight(1.0f)
		[ MakeGroup(LOCTEXT("ConHelpGroup", "Help"),
			SNew(SScrollBox) + SScrollBox::Slot().Padding(2) [ SNew(STextBlock).AutoWrapText(true).Text(FText::FromString(kConstraintHelp)) ]) ];

	// ---- Tab 3: Help ----
	TSharedRef<SWidget> HelpTab =
		SNew(SScrollBox) + SScrollBox::Slot().Padding(4) [ SNew(STextBlock).AutoWrapText(true).Text(FText::FromString(kHelp)) ];

	TArray<FAerotelicTab> TabList;
	TabList.Add({ LOCTEXT("TabVars", "Design variables"), VarsTab });
	TabList.Add({ LOCTEXT("TabProcess", "Optimization process"), RunTab });
	TabList.Add({ LOCTEXT("TabHelp", "Help"), HelpTab });
	TabList.Add({ LOCTEXT("TabConstraints", "Constraints"), ConstraintsTab });

	Window->SetContent(
		SNew(SBorder).Padding(12)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().FillHeight(1.0f).Padding(0, 0, 0, 10)
			[ SAssignNew(D->Tabs, SAerotelicTabStrip, TabList) ]
			+ SVerticalBox::Slot().AutoHeight().HAlign(HAlign_Right)
			[
				SNew(SButton).Text(LOCTEXT("Close", "Close"))
				.OnClicked_Lambda([Window]() { Window->RequestDestroyWindow(); return FReply::Handled(); })
			]
		]);

	// Closing the dialog stops the live plot but LEAVES the run going (it is the
	// document's, not the dialog's); re-opening reconnects via IsOptimizationRunning.
	Window->SetOnWindowClosed(FOnWindowClosed::CreateLambda([D](const TSharedRef<SWindow>&) { D->StopTicking(); }));

	D->BuildTree();
	D->RebuildSel();        // also builds the history-plot series picker (RebuildSeriesItems)
	D->Write();
	// A click on either chart inspects the nearest evaluation.
	if (D->ConvPlot.IsValid()) D->ConvPlot->SetOnClicked(FOnAerotelicPlotClicked::CreateLambda([D](double X) { D->InspectEval(X); }));
	if (D->SeriesPlot.IsValid()) D->SeriesPlot->SetOnClicked(FOnAerotelicPlotClicked::CreateLambda([D](double X) { D->InspectEval(X); }));
	D->RefreshPlot();       // show any results already on disk
	// Poll history.csv while the dialog is open, for ANY run writing to the chosen
	// output folder -- not only app-started ones (RefreshPlot skips when unchanged).
	D->StartTicking();
	ShowAerotelicDialogWindow(Window, Size);
}

#undef LOCTEXT_NAMESPACE
