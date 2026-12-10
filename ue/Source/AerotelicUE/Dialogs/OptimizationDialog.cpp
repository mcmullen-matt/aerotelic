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
#include "Misc/ConfigCacheIni.h"
#include "Misc/SecureHash.h"
#include "HAL/PlatformProcess.h"
#include "HAL/FileManager.h"

#include "Containers/Ticker.h"
#include "DesktopPlatformModule.h"
#include "IDesktopPlatform.h"

#include <algorithm>

#include "yaml-cpp/yaml.h"
#include "aerotelic/optimization_spec.hpp"

#include "Widgets/AerotelicDialogWindow.h"
#include "AgentDialog.h"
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

DEFINE_LOG_CATEGORY_STATIC(LogAerotelicOptimization, Log, All);

// THE OPTIMISATION FILE (2026-12-07, Matt): everything one run of the range
// optimiser needs is ONE standalone YAML beside the project -- the design
// variables with bounds (thicknesses carry a sizing group), the constraints,
// which of the project's load cases run, and the run settings. Several may sit
// beside one project; none touches the project. core/optimization_spec.hpp is
// the schema (read/write/validate), range_opt.py reads the same text. This
// dialog edits one such file: every change is written straight back to it.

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

	// A design variable the user has chosen: a path, its current value, the
	// absolute min/max bounds (either may be blank = unbounded on that side),
	// whether it is active, and -- for a thickness -- its sizing group.
	struct FSelVar
	{
		FString Path;
		double Current = 0.0;
		FString Min, Max;    // as typed; blank means unbounded
		bool bActive = true;
		bool bThickness = false;   // sized by the inner TACS loop (never the simplex's)
		FString Group;             // thickness only; blank = its own group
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

	// A load case of the project, chosen or not for the run.
	struct FCaseRow
	{
		FString Name;
		bool bOn = true;
	};

	const TCHAR* kAutomatic = TEXT("(automatic)");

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

	FString FromStd(const std::string& S) { return FString(UTF8_TO_TCHAR(S.c_str())); }
	std::string ToStd(const FString& S) { return std::string(TCHAR_TO_UTF8(*S)); }

	// A bound as typed -> the spec's sentinel, and back.
	double BoundFromText(const FString& S)
	{
		const FString T = S.TrimStartAndEnd();
		return T.IsEmpty() ? aerotelic::OptimizationVariable::kUnbounded : FCString::Atod(*T);
	}
	FString BoundToText(double V)
	{
		return V == aerotelic::OptimizationVariable::kUnbounded ? FString() : FString::Printf(TEXT("%g"), V);
	}

	// The last optimisation file used with a project (per user, in the game
	// user settings ini), keyed by a hash of the project path.
	FString LastFileKey(const FString& ProjectPath)
	{
		return TEXT("OptimizationFile_") + FMD5::HashAnsiString(*ProjectPath.ToLower());
	}

	struct FDialog : public TSharedFromThis<FDialog>
	{
		TFunction<void(const FText&)> Status;
		TWeakPtr<SWindow> Window;
		FString SpecPath;            // the optimisation file this dialog edits
		FString Description;
		YAML::Node RootYaml;
		TArray<TSharedPtr<FVarNode>> Roots;
		TArray<TSharedPtr<FSelVar>> Sel;
		TSharedPtr<STreeView<TSharedPtr<FVarNode>>> Tree;
		TSharedPtr<SVerticalBox> SelBox;
		TSharedPtr<STextBlock> Lbl;
		TSharedPtr<SEditableTextBox> SpecBox, DescBox;
		bool bInternals = false;
		TSharedPtr<SAerotelicTabStrip> Tabs;

		// ---- the Constraints tab: predefined bounded functions + structural limits ----
		TArray<FConstraintRow> ConstraintRows;
		double KsLimit = 1.0, FMin = 6.0;
		bool bCmTol = false;
		double CmTol = 0.05;

		// ---- the Load cases tab ----
		TArray<FCaseRow> Cases;
		FString CruiseCase, ModesCase;   // blank = automatic
		TArray<TSharedPtr<FString>> CaseItems;   // the combo options: (automatic) + the chosen cases
		TSharedPtr<SComboBox<TSharedPtr<FString>>> CruiseCombo, ModesCombo;
		TSharedPtr<SVerticalBox> CaseBox;

		// ---- the Run section: launch range_opt.py and watch it ----
		FString OutDir;
		double MaxEvals = 60.0, BudgetHours = 10.0, Passes = 2.0, SizingMaxIter = 12.0, SizingFtol = 1.0e-4, WeightTol = 0.02;
		bool bNoSizing = false;
		TSharedPtr<SEditableTextBox> OutBox;
		TSharedPtr<class SAerotelicLinePlot> ConvPlot;
		// Live history plots: the objective, and ONE selectable series -- a
		// design variable (vs its min/max) OR a constraint function (vs its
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
		bool bWriting = false;   // Load() populates widgets whose commit handlers call Write(); hold it off
		// Per-chart user axis limits (blank = auto): [0]=x-min [1]=x-max [2]=y-min [3]=y-max.
		FString ObjAxis[4], SerAxis[4];
		TSharedPtr<SEditableTextBox> ObjAxBox[4], SerAxBox[4];

		// "Wing translation[0]" from "entities[name=Wing].placement.translation[0]".
		static FString ShortLabel(const FString& Path)
		{
			return FromStd(aerotelic::OptimizationShortLabel(ToStd(Path)));
		}

		// The merged picker's display for one column id: a readable constraint
		// name, else the short variable label.
		static FString DisplayFor(const FString& Id)
		{
			if (Id == TEXT("ht_volume")) return TEXT("V_H  (constraint)");
			if (Id == TEXT("vt_volume")) return TEXT("V_V  (constraint)");
			if (Id == TEXT("worst_ks")) return TEXT("worst failure index  (KS <= limit)");
			if (Id == TEXT("f1")) return TEXT("first mode f1  (Hz, >= f_min)");
			return ShortLabel(Id);
		}

		// Push the stored axis-limit strings for a chart onto its plot.
		static void ApplyAxis(const TSharedPtr<SAerotelicLinePlot>& Plot, const FString* A)
		{
			auto O = [](const FString& S) -> TOptional<double> { const FString T = S.TrimStartAndEnd(); return T.IsEmpty() ? TOptional<double>() : TOptional<double>(FCString::Atod(*T)); };
			if (Plot.IsValid()) Plot->SetForcedRanges(O(A[0]), O(A[1]), O(A[2]), O(A[3]));
		}

		static FString ProjectPath()
		{
			const UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			return (Doc != nullptr && Doc->HasCurrentPath()) ? FPaths::ConvertRelativePathToFull(Doc->GetCurrentPath()) : FString();
		}

		// The file to open: the one last used with this project, else
		// <project>_optimization.yaml beside it (which need not exist yet).
		static FString DefaultSpecPath()
		{
			const FString Project = ProjectPath();
			if (Project.IsEmpty()) return FPaths::Combine(FPlatformProcess::UserDir(), TEXT("aerotelic_optimization.yaml"));
			FString Last;
			if (GConfig != nullptr && GConfig->GetString(TEXT("Aerotelic"), *LastFileKey(Project), Last, GGameUserSettingsIni) && !Last.IsEmpty() && FPaths::FileExists(Last))
				return Last;
			return FPaths::Combine(FPaths::GetPath(Project), FPaths::GetBaseFilename(Project) + TEXT("_optimization.yaml"));
		}

		static void RememberSpecPath(const FString& Spec)
		{
			const FString Project = ProjectPath();
			if (Project.IsEmpty() || GConfig == nullptr) return;
			GConfig->SetString(TEXT("Aerotelic"), *LastFileKey(Project), *Spec, GGameUserSettingsIni);
			GConfig->Flush(false, GGameUserSettingsIni);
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
			V->bThickness = aerotelic::IsThicknessPath(ToStd(Path));
			if (V->bThickness)
			{
				// a thickness starts with the sizing's customary bounds, and the
				// group of the entity's other thicknesses of the same kind if any
				V->Min = TEXT("0.0003"); V->Max = TEXT("0.004");
				const FString Ent = EntityOf(Path);
				const bool bSkin = Path.EndsWith(TEXT("skin_thickness"));
				for (const TSharedPtr<FSelVar>& O : Sel)
					if (O->bThickness && !O->Group.IsEmpty() && EntityOf(O->Path) == Ent && O->Path.EndsWith(TEXT("skin_thickness")) == bSkin) { V->Group = O->Group; break; }
			}
			Sel.Add(V);
			RebuildSel();
			Write();
		}

		static FString EntityOf(const FString& Path)
		{
			const int32 NameAt = Path.Find(TEXT("[name="));
			if (NameAt == INDEX_NONE) return FString();
			const int32 Close = Path.Find(TEXT("]"), ESearchCase::IgnoreCase, ESearchDir::FromStart, NameAt);
			return Close == INDEX_NONE ? FString() : Path.Mid(NameAt + 6, Close - (NameAt + 6));
		}

		void Remove(const FString& Path)
		{
			Sel.RemoveAll([&Path](const TSharedPtr<FSelVar>& V) { return V->Path == Path; });
			RebuildSel();
			Write();
		}

		// Keep the merged history-plot picker in step with Sel: the simplex
		// variables (by path) followed by the predefined constraint functions.
		// Thicknesses are the sizing's, so history.csv has no column for them.
		void RebuildSeriesItems()
		{
			SeriesItems.Reset();
			for (const TSharedPtr<FSelVar>& V : Sel) if (!V->bThickness && V->bActive) SeriesItems.Add(MakeShared<FString>(V->Path));
			for (const FConstraintDef& Def : kConstraintDefs) SeriesItems.Add(MakeShared<FString>(FString(Def.Key)));
			// Structural constraints (populated only on a run WITH sizing): the
			// failure index (<= limit) and the first natural frequency (>= f_min).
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

		// ---- the file: UI state <-> aerotelic::OptimizationSpec ----

		// A path stored relative to the optimisation file when it lies under
		// the file's folder (so the pair moves together), absolute otherwise.
		FString Relativise(const FString& Abs) const
		{
			const FString Dir = FPaths::GetPath(FPaths::ConvertRelativePathToFull(SpecPath));
			FString Full = FPaths::ConvertRelativePathToFull(Abs);
			if (Full.StartsWith(Dir + TEXT("/"), ESearchCase::IgnoreCase) || Full.StartsWith(Dir + TEXT("\\"), ESearchCase::IgnoreCase))
				return Full.Mid(Dir.Len() + 1);
			return Full;
		}
		FString Absolutise(const FString& Stored) const
		{
			return FromStd(aerotelic::OptimizationResolvePath(ToStd(FPaths::ConvertRelativePathToFull(SpecPath)), ToStd(Stored)));
		}

		aerotelic::OptimizationSpec ToSpec() const
		{
			aerotelic::OptimizationSpec S;
			S.project = ToStd(Relativise(ProjectPath()));
			S.description = ToStd(Description);
			for (const TSharedPtr<FSelVar>& V : Sel)
			{
				aerotelic::OptimizationVariable O;
				O.path = ToStd(V->Path);
				O.min = BoundFromText(V->Min);
				O.max = BoundFromText(V->Max);
				O.active = V->bActive;
				if (V->bThickness) O.group = ToStd(V->Group.TrimStartAndEnd());
				S.variables.push_back(O);
			}
			for (const FConstraintRow& C : ConstraintRows)
			{
				if (!C.bEnabled) continue;
				aerotelic::OptimizationConstraintFunction F;
				F.function = ToStd(C.Key);
				F.min = BoundFromText(C.Min);
				F.max = BoundFromText(C.Max);
				S.functions.push_back(F);
			}
			S.ks_limit = KsLimit;
			S.f_min_hz = FMin;
			S.has_cm_tolerance = bCmTol;
			S.cm_tolerance = CmTol;
			// the case list is written only when it is a SUBSET of the project's
			// (all chosen = empty = "all", so a case added to the project later joins)
			bool bAll = true;
			for (const FCaseRow& R : Cases) if (!R.bOn) bAll = false;
			if (!bAll) for (const FCaseRow& R : Cases) if (R.bOn) S.cases.push_back(ToStd(R.Name));
			S.cruise_case = ToStd(CruiseCase);
			S.modes_case = ToStd(ModesCase);
			S.output = ToStd(Relativise(OutDir.TrimStartAndEnd()));
			S.max_evals = FMath::RoundToInt(MaxEvals);
			S.budget_hours = BudgetHours;
			S.passes = FMath::RoundToInt(Passes);
			S.weight_tolerance = WeightTol;
			S.sizing = !bNoSizing;
			S.sizing_max_iter = FMath::RoundToInt(SizingMaxIter);
			S.sizing_ftol = SizingFtol;
			return S;
		}

		void FromSpec(const aerotelic::OptimizationSpec& S)
		{
			Description = FromStd(S.description);
			Sel.Reset();
			for (const aerotelic::OptimizationVariable& O : S.variables)
			{
				const FString Path = FromStd(O.path);
				if (Path.IsEmpty() || Has(Path)) continue;
				TSharedPtr<FSelVar> V = MakeShared<FSelVar>();
				V->Path = Path;
				double Cur = 0.0;
				if (YamlPathGet(RootYaml, Path, Cur)) V->Current = Cur;
				V->Min = BoundToText(O.min);
				V->Max = BoundToText(O.max);
				V->bActive = O.active;
				V->bThickness = aerotelic::IsThicknessPath(O.path);
				V->Group = FromStd(O.group);
				Sel.Add(V);
			}
			for (FConstraintRow& R : ConstraintRows) R.bEnabled = false;
			for (const aerotelic::OptimizationConstraintFunction& F : S.functions)
			{
				const FString Key = FromStd(F.function);
				FConstraintRow* R = ConstraintRows.FindByPredicate([&Key](const FConstraintRow& C) { return C.Key == Key; });
				if (R == nullptr) continue;   // a function this build does not know
				R->bEnabled = true;
				R->Min = BoundToText(F.min);
				R->Max = BoundToText(F.max);
			}
			KsLimit = S.ks_limit;
			FMin = S.f_min_hz;
			bCmTol = S.has_cm_tolerance;
			CmTol = S.cm_tolerance;
			for (FCaseRow& R : Cases) R.bOn = S.cases.empty() || std::find(S.cases.begin(), S.cases.end(), ToStd(R.Name)) != S.cases.end();
			CruiseCase = FromStd(S.cruise_case);
			ModesCase = FromStd(S.modes_case);
			if (!S.output.empty()) OutDir = Absolutise(FromStd(S.output));
			MaxEvals = S.max_evals;
			BudgetHours = S.budget_hours;
			Passes = S.passes;
			WeightTol = S.weight_tolerance;
			bNoSizing = !S.sizing;
			SizingMaxIter = S.sizing_max_iter;
			SizingFtol = S.sizing_ftol;
		}

		// The project's aero load cases, as rows (all on until a file says otherwise).
		void InitCases()
		{
			Cases.Reset();
			const UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			if (Doc == nullptr) return;
			for (const aerotelic::AeroLoadCaseSpec& A : Doc->GetLoadCases().aero)
			{
				FCaseRow R;
				R.Name = FromStd(A.name);
				Cases.Add(R);
			}
		}

		void DefaultOutDir()
		{
			OutDir = FPaths::Combine(FPaths::GetPath(SpecPath), FPaths::GetBaseFilename(SpecPath));
		}

		void Write()
		{
			if (bWriting) return;
			const aerotelic::OptimizationSpec S = ToSpec();
			const FString Text = FromStd(aerotelic::WriteOptimizationYaml(S));
			IFileManager::Get().MakeDirectory(*FPaths::GetPath(SpecPath), true);
			const bool bOk = FFileHelper::SaveStringToFile(Text, *SpecPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
			int32 NSimplex = 0, NSizing = 0;
			for (const TSharedPtr<FSelVar>& V : Sel) if (V->bActive) { if (V->bThickness) ++NSizing; else ++NSimplex; }
			const FString Problem = FromStd(aerotelic::OptimizationProblem(S));
			const FText Msg = !bOk
				? FText::Format(LOCTEXT("SaveFail", "Could not write {0}"), FText::FromString(SpecPath))
				: FText::Format(LOCTEXT("Saved", "{0} simplex variable(s), {1} sized thickness(es), {2} constraint(s). Saved {3} to {4}{5}"),
					FText::AsNumber(NSimplex), FText::AsNumber(NSizing), FText::AsNumber((int32)S.functions.size()),
					FText::FromString(FDateTime::Now().ToString(TEXT("%H:%M:%S"))), FText::FromString(SpecPath),
					FText::FromString(Problem.IsEmpty() ? FString() : (TEXT("  --  not runnable yet: ") + Problem)));
			if (Lbl.IsValid()) Lbl->SetText(Msg);
			if (Status) Status(Msg);
			if (bOk) RememberSpecPath(SpecPath);
		}

		// Read SpecPath into the UI state (a missing file = a fresh set-up).
		// Returns the reason the file could not be read, empty on success.
		FString Load()
		{
			InitConstraints();
			InitCases();
			Sel.Reset();
			Description.Empty();
			CruiseCase.Empty(); ModesCase.Empty();
			KsLimit = 1.0; FMin = 6.0; bCmTol = false; CmTol = 0.05;
			MaxEvals = 60.0; BudgetHours = 10.0; Passes = 2.0; SizingMaxIter = 12.0; SizingFtol = 1.0e-4; WeightTol = 0.02; bNoSizing = false;
			DefaultOutDir();
			FString Text;
			if (!FPaths::FileExists(SpecPath) || !FFileHelper::LoadFileToString(Text, *SpecPath)) return FString();
			try
			{
				const aerotelic::OptimizationSpec S = aerotelic::ReadOptimizationYaml(ToStd(Text));
				FromSpec(S);
				// the file's project vs the open one: a warning, not a refusal (the
				// paths may still apply), but the Run button checks it
				const FString FileProject = Absolutise(FromStd(S.project));
				if (!S.project.empty() && !FPaths::IsSamePath(FileProject, ProjectPath()))
					return FString::Printf(TEXT("this optimisation file names the project %s, not the open one"), *FileProject);
			}
			catch (const std::exception& e)
			{
				return FString(UTF8_TO_TCHAR(e.what()));
			}
			return FString();
		}

		// Push the state onto widgets that took their text at construction.
		void SyncWidgets()
		{
			bWriting = true;
			if (SpecBox.IsValid()) SpecBox->SetText(FText::FromString(SpecPath));
			if (DescBox.IsValid()) DescBox->SetText(FText::FromString(Description));
			if (OutBox.IsValid()) OutBox->SetText(FText::FromString(OutDir));
			for (FConstraintRow& R : ConstraintRows)
			{
				if (R.MinBox.IsValid()) R.MinBox->SetText(FText::FromString(R.Min));
				if (R.MaxBox.IsValid()) R.MaxBox->SetText(FText::FromString(R.Max));
			}
			RebuildCases();
			RebuildSel();
			LastHistoryRows = -1;
			bWriting = false;
		}

		// Switch this dialog to another file: read it, refresh everything.
		void OpenSpec(const FString& Path)
		{
			SpecPath = FPaths::ConvertRelativePathToFull(Path);
			const FString Problem = Load();
			SyncWidgets();
			if (!Problem.IsEmpty())
			{
				UE_LOG(LogAerotelicOptimization, Warning, TEXT("%s: %s"), *SpecPath, *Problem);
				const FText Msg = FText::Format(LOCTEXT("OpenProblem", "{0}: {1}"), FText::FromString(SpecPath), FText::FromString(Problem));
				if (Lbl.IsValid()) Lbl->SetText(Msg);
				if (Status) Status(Msg);
			}
			else Write();
			RefreshPlot();
		}

		// ---- the Run section ----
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
		FString DriverLogPath() const { return FPaths::Combine(OutDir.TrimStartAndEnd(), TEXT("driver_log.txt")); }
		void SetRunStatus(const FString& S) { if (RunStatus.IsValid()) RunStatus->SetText(FText::FromString(S)); }

		// A launch that cannot proceed: say so where the user looks AND in the log
		// (the 2026-12-07 silent Run button: a missing groups file only reached the
		// status line).
		void Refuse(const FString& Why)
		{
			UE_LOG(LogAerotelicOptimization, Warning, TEXT("optimisation not started: %s"), *Why);
			SetRunStatus(TEXT("NOT STARTED -- ") + Why);
			if (Status) Status(FText::FromString(TEXT("Optimisation not started: ") + Why));
		}

		void Launch()
		{
			UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			if (Doc == nullptr) return;
			if (Doc->IsOptimizationRunning()) { Refuse(TEXT("an optimisation is already running; press Stop first")); return; }
			if (!Doc->HasCurrentPath()) { Refuse(TEXT("save the project first: the optimiser runs on the project file on disk")); return; }
			const FString Python = FindPythonExe();
			if (Python.IsEmpty()) { Refuse(TEXT("the WingDesigner python.exe was not found (set MAMBA_ROOT_PREFIX or AEROTELIC_MESHLIB_PYTHON)")); return; }
			const FString Tools = ToolsDir();
			const FString RangeOpt = FPaths::Combine(Tools, TEXT("range_opt.py"));
			if (!FPaths::FileExists(RangeOpt)) { Refuse(FString::Printf(TEXT("range_opt.py was not found at %s"), *RangeOpt)); return; }
			Write();   // the file this dialog authors is what runs; make sure it is current
			const aerotelic::OptimizationSpec S = ToSpec();
			const FString Problem = FromStd(aerotelic::OptimizationProblem(S));
			if (!Problem.IsEmpty()) { Refuse(Problem); return; }
			const FString Out = Absolutise(FromStd(S.output));
			// a folder already holding a run with another variable set: the driver
			// would refuse and exit at once; say it here, with the remedy
			const FString StatePath = FPaths::Combine(Out, TEXT("state.json"));
			if (FPaths::FileExists(StatePath))
			{
				FString StateText;
				if (FFileHelper::LoadFileToString(StateText, *StatePath))
				{
					int32 Listed = 0;
					for (const TSharedPtr<FSelVar>& V : Sel) if (V->bActive && !V->bThickness && StateText.Contains(TEXT("\"") + V->Path + TEXT("\""))) ++Listed;
					int32 Active = 0;
					for (const TSharedPtr<FSelVar>& V : Sel) if (V->bActive && !V->bThickness) ++Active;
					if (Listed != Active || !StateText.Contains(TEXT("variable_names")))
					{
						Refuse(FString::Printf(TEXT("%s already holds a run with a different set of design variables; choose a fresh output folder (a run can only be resumed with the variables it started with)"), *Out));
						return;
					}
				}
			}
			IFileManager::Get().MakeDirectory(*Out, true);
			const FString LogFile = FPaths::Combine(Out, TEXT("driver_log.txt"));
			// cmd /c "<command> > log 2>&1": the shell redirect gives a diagnosable
			// console log, and a tree-kill on Stop reaches python's UnrealEditor-Cmd
			// and wsl grandchildren.
			const FString Inner = FString::Printf(TEXT("\"%s\" -u \"%s\" \"%s\" --out \"%s\" > \"%s\" 2>&1"), *Python, *RangeOpt, *SpecPath, *Out, *LogFile);
			FString ComSpec = FPlatformMisc::GetEnvironmentVariable(TEXT("ComSpec"));
			if (ComSpec.IsEmpty()) ComSpec = TEXT("cmd.exe");
			const FString Params = FString::Printf(TEXT("/c \"%s\""), *Inner);
			FString Err;
			if (!Doc->StartOptimization(ComSpec, Params, Tools, Out, Err)) { Refuse(TEXT("could not start: ") + Err); return; }
			UE_LOG(LogAerotelicOptimization, Display, TEXT("optimisation started: %s %s"), *ComSpec, *Params);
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

		// The driver's last words: the final non-empty line of driver_log.txt,
		// shown when a run stops before its first evaluation (a refused resume, a
		// bad path, ...), so the reason is in the dialog and not only on disk.
		FString DriverLastLine() const
		{
			TArray<FString> Lines;
			if (!FFileHelper::LoadFileToStringArray(Lines, *DriverLogPath())) return FString();
			for (int32 i = Lines.Num() - 1; i >= 0; --i) { const FString T = Lines[i].TrimStartAndEnd(); if (!T.IsEmpty()) return T.Left(300); }
			return FString();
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
				FString S = bRunning ? TEXT("running -- waiting for the first evaluation...")
					: (bDir ? TEXT("no history.csv in the output folder yet") : TEXT("set an output folder to watch a run"));
				if (!bRunning && bDir && FPaths::FileExists(DriverLogPath()))
				{
					const FString Last = DriverLastLine();
					if (!Last.IsEmpty()) S = TEXT("the driver stopped before its first evaluation -- driver_log.txt ends: ") + Last;
				}
				SetRunStatus(S);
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
					if (bStruct) { bFound = true; if (SelectedSeries == TEXT("worst_ks")) Mx = FString::SanitizeFloat(KsLimit); else Mn = FString::SanitizeFloat(FMin); }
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
		// defaults (disabled until the user ticks one or a file enables it).
		void InitConstraints()
		{
			for (FConstraintRow& R : ConstraintRows) R.bEnabled = false;
			if (ConstraintRows.Num() > 0) return;   // keep the widgets' pointers; only the state resets
			double DefVH = 0.45, DefVV = 0.03;   // Small UAV (Raymer-adjacent); overridden by a file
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

		// ---- the Load cases tab's rows and combos ----
		void RebuildCaseItems()
		{
			CaseItems.Reset();
			CaseItems.Add(MakeShared<FString>(FString(kAutomatic)));
			for (const FCaseRow& R : Cases) if (R.bOn) CaseItems.Add(MakeShared<FString>(R.Name));
			auto Valid = [this](const FString& Name) { for (const FCaseRow& R : Cases) if (R.bOn && R.Name == Name) return true; return false; };
			if (!CruiseCase.IsEmpty() && !Valid(CruiseCase)) CruiseCase.Empty();
			if (!ModesCase.IsEmpty() && !Valid(ModesCase)) ModesCase.Empty();
			if (CruiseCombo.IsValid()) CruiseCombo->RefreshOptions();
			if (ModesCombo.IsValid()) ModesCombo->RefreshOptions();
		}

		void RebuildCases()
		{
			RebuildCaseItems();
			if (!CaseBox.IsValid()) return;
			CaseBox->ClearChildren();
			if (Cases.Num() == 0)
			{
				CaseBox->AddSlot().AutoHeight().Padding(2)
				[ SNew(STextBlock).AutoWrapText(true).Text(LOCTEXT("NoCases", "The project has no aero load cases (Model > Load Cases). The optimiser then runs the commandlet's default set: four V-n corners and a cruise, all following the weight.")).ColorAndOpacity(FSlateColor(FLinearColor(0.75f, 0.75f, 0.6f))) ];
				return;
			}
			TSharedRef<FDialog> Self = SharedThis(this);
			for (int32 i = 0; i < Cases.Num(); ++i)
			{
				CaseBox->AddSlot().AutoHeight().Padding(0, 2)
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
					[ SNew(SCheckBox)
						.IsChecked_Lambda([Self, i]() { return (i < Self->Cases.Num() && Self->Cases[i].bOn) ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
						.OnCheckStateChanged_Lambda([Self, i](ECheckBoxState St) { if (i < Self->Cases.Num()) { Self->Cases[i].bOn = (St == ECheckBoxState::Checked); Self->RebuildCaseItems(); Self->Write(); } }) ]
					+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center).Padding(6, 0, 0, 0)
					[ SNew(STextBlock).Text(FText::FromString(Cases[i].Name)) ]
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
					[ SNew(STextBlock).ColorAndOpacity(FSlateColor(FLinearColor(0.7f, 0.8f, 0.95f)))
						.Text_Lambda([Self, i]() -> FText {
							if (i >= Self->Cases.Num()) return FText::GetEmpty();
							const FString& N = Self->Cases[i].Name;
							if (N == Self->CruiseCase && N == Self->ModesCase) return LOCTEXT("RoleBoth", "cruise + modes");
							if (N == Self->CruiseCase) return LOCTEXT("RoleCruise", "cruise (range operating point)");
							if (N == Self->ModesCase) return LOCTEXT("RoleModes", "carries the modes");
							return FText::GetEmpty(); }) ]
				];
			}
		}

		TSharedRef<SWidget> CaseCombo(bool bCruise)
		{
			TSharedRef<FDialog> Self = SharedThis(this);
			TSharedPtr<SComboBox<TSharedPtr<FString>>>& Slot = bCruise ? CruiseCombo : ModesCombo;
			return SAssignNew(Slot, SComboBox<TSharedPtr<FString>>)
				.OptionsSource(&CaseItems)
				.OnGenerateWidget_Lambda([](TSharedPtr<FString> In) { return SNew(STextBlock).Text(FText::FromString(In.IsValid() ? *In : FString())); })
				.OnSelectionChanged_Lambda([Self, bCruise](TSharedPtr<FString> In, ESelectInfo::Type)
				{
					if (!In.IsValid()) return;
					FString& Target = bCruise ? Self->CruiseCase : Self->ModesCase;
					Target = (*In == kAutomatic) ? FString() : *In;
					Self->Write();
				})
				[ SNew(STextBlock).Text_Lambda([Self, bCruise]() { const FString& V = bCruise ? Self->CruiseCase : Self->ModesCase; return FText::FromString(V.IsEmpty() ? FString(kAutomatic) : V); }) ];
		}

		void RebuildSel()
		{
			RebuildSeriesItems();   // keep the history-plot series picker in sync with Sel
			if (!SelBox.IsValid()) return;
			SelBox->ClearChildren();
			const FSlateColor Head(FLinearColor(0.7f, 0.8f, 0.95f));
			SelBox->AddSlot().AutoHeight().Padding(0, 0, 0, 4)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 6, 0) [ SNew(SBox).WidthOverride(40.0f) [ SNew(STextBlock).Text(LOCTEXT("ColOn", "on")).ColorAndOpacity(Head) ] ]
				+ SHorizontalBox::Slot().FillWidth(1.0f) [ SNew(STextBlock).Text(LOCTEXT("ColPath", "Variable (project path)")).ColorAndOpacity(Head) ]
				+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0) [ SNew(SBox).WidthOverride(64.0f) [ SNew(STextBlock).Text(LOCTEXT("ColLoop", "loop")).ColorAndOpacity(Head) ] ]
				+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0) [ SNew(SBox).WidthOverride(80.0f) [ SNew(STextBlock).Text(LOCTEXT("ColCur", "current")).ColorAndOpacity(Head) ] ]
				+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0) [ SNew(SBox).WidthOverride(80.0f) [ SNew(STextBlock).Text(LOCTEXT("ColMin2", "min")).ColorAndOpacity(Head) ] ]
				+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0) [ SNew(SBox).WidthOverride(80.0f) [ SNew(STextBlock).Text(LOCTEXT("ColMax2", "max")).ColorAndOpacity(Head) ] ]
				+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0) [ SNew(SBox).WidthOverride(110.0f) [ SNew(STextBlock).Text(LOCTEXT("ColGroup", "sizing group")).ColorAndOpacity(Head) ] ]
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
				const FLinearColor LoopColor = V->bThickness ? FLinearColor(0.88f, 0.60f, 0.25f) : FLinearColor(0.45f, 0.70f, 1.0f);
				SelBox->AddSlot().AutoHeight().Padding(0, 0, 0, 2)
				[
					SNew(SBorder).Padding(4)
					[
						SNew(SHorizontalBox)
						+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 6, 0).VAlign(VAlign_Center)
						[ SNew(SBox).WidthOverride(40.0f) [ SNew(SCheckBox)
							.ToolTipText(LOCTEXT("ActiveTip", "Off: held at the project's value (frozen), not varied"))
							.IsChecked_Lambda([V]() { return V->bActive ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
							.OnCheckStateChanged_Lambda([Self, V](ECheckBoxState St) { V->bActive = (St == ECheckBoxState::Checked); Self->RebuildSeriesItems(); Self->Write(); }) ] ]
						+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center)
						[ SNew(STextBlock).Text(FText::FromString(V->Path)).ToolTipText(FText::FromString(V->Path)) ]
						+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0).VAlign(VAlign_Center)
						[ SNew(SBox).WidthOverride(64.0f) [ SNew(STextBlock).Text(V->bThickness ? LOCTEXT("LoopSizing", "sizing") : LOCTEXT("LoopSimplex", "simplex")).ColorAndOpacity(FSlateColor(LoopColor))
							.ToolTipText(V->bThickness ? LOCTEXT("SizingTip", "A shell thickness: sized by the inner TACS adjoint loop inside every evaluation (its group shares one value). Never the simplex's.") : LOCTEXT("SimplexTip", "Varied by the outer Nelder-Mead simplex.")) ] ]
						+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0).VAlign(VAlign_Center)
						[ SNew(SBox).WidthOverride(80.0f) [ SNew(STextBlock).Text(FText::FromString(FString::Printf(TEXT("%g"), V->Current))) ] ]
						+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0).VAlign(VAlign_Center)
						[ SNew(SBox).WidthOverride(80.0f) [ SNew(SEditableTextBox).Text(FText::FromString(V->Min)).HintText(LOCTEXT("Blank", "(none)"))
							.OnTextCommitted_Lambda([Self, V](const FText& T, ETextCommit::Type) { V->Min = T.ToString(); Self->Write(); }) ] ]
						+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0).VAlign(VAlign_Center)
						[ SNew(SBox).WidthOverride(80.0f) [ SNew(SEditableTextBox).Text(FText::FromString(V->Max)).HintText(LOCTEXT("Blank2", "(none)"))
							.OnTextCommitted_Lambda([Self, V](const FText& T, ETextCommit::Type) { V->Max = T.ToString(); Self->Write(); }) ] ]
						+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0).VAlign(VAlign_Center)
						[ SNew(SBox).WidthOverride(110.0f) [ SNew(SEditableTextBox).Text(FText::FromString(V->Group)).IsEnabled(V->bThickness)
							.HintText(V->bThickness ? LOCTEXT("GroupHint", "(its own)") : FText::GetEmpty())
							.ToolTipText(LOCTEXT("GroupTip", "Thicknesses with the same group name share ONE sized value (e.g. a wing's main and flap skins)."))
							.OnTextCommitted_Lambda([Self, V](const FText& T, ETextCommit::Type) { V->Group = T.ToString().TrimStartAndEnd(); Self->Write(); }) ] ]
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
				if (aerotelic::IsThicknessPath(ToStd(Node->Path)))
					Box->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(8, 0, 0, 0)
					[ SNew(STextBlock).Text(LOCTEXT("LeafSizing", "(thickness: sized)")).ColorAndOpacity(FSlateColor(FLinearColor(0.88f, 0.60f, 0.25f))) ];
				Box->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(10, 0, 0, 0)
				[ SNew(SButton).Text(LOCTEXT("Add", "Add")).ContentPadding(FMargin(6, 0))
					.IsEnabled_Lambda([Self, Path = Node->Path]() { return !Self->Has(Path); })
					.OnClicked_Lambda([Self, Node]() { Self->AddPath(Node->Path, Node->Value); return FReply::Handled(); }) ];
			}
			return SNew(STableRow<TSharedPtr<FVarNode>>, Owner)[ Box ];
		}
	};

	// A titled group that takes its body's natural height (for fixed-size
	// content), and one whose body FILLS the height the group is given (for a
	// scrolling list: an SScrollBox in an auto-height slot would report its whole
	// content as its desired height and spill past the window -- the 2026-12-07
	// design-variable list ran over the Close button).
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

	TSharedRef<SWidget> MakeFillGroup(const FText& Title, TSharedRef<SWidget> Body)
	{
		return SNew(SBorder).Padding(8)
			[
				SNew(SVerticalBox)
				+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
				[ SNew(STextBlock).Text(Title).ColorAndOpacity(FSlateColor(FLinearColor(0.8f, 0.85f, 1.0f))) ]
				+ SVerticalBox::Slot().FillHeight(1.0f) [ Body ]
			];
	}

	const TCHAR* kHelp = TEXT(
		"THE OPTIMISATION FILE\n\n"
		"Everything one run of the range optimiser (ue/tools/range_opt.py) needs is ONE standalone YAML file beside the project -- by default <project>_optimization.yaml. It names the project, lists the design variables with their bounds, the constraints, which of the project's load cases run, and the run settings. "
		"Several such files may sit beside one project (Save as... / New...), each a different optimisation process; none of them changes the project itself. Every edit in this dialog is written to the file at once; Run passes the file to the driver, which copies it into the output folder as optimization.yaml so a run records its own set-up.\n\n"
		"DESIGN VARIABLES\n\n"
		"Pick the numeric fields of the project the optimiser may change. The tree is the project's own hierarchy (entities, their planforms and structure, the load cases); expand it and press Add on a value. "
		"Each variable gets a minimum and a maximum -- ABSOLUTE constants in the field's own units (metres, degrees, dimensionless), not multipliers; either may be blank for unbounded. The search starts from the value currently in the project. Untick 'on' to hold a variable at that value without removing it.\n\n"
		"WHICH LOOP. A variable's loop is not a choice. A shell THICKNESS (a body's skin_thickness, or the thickness of a structure's ribs, spars, frames or stringers) is sized by the inner loop: SLSQP on TACS's adjoint gradients, inside every evaluation, to the load cases' failure index and the first-mode floor. The adjoint has sensitivities for thicknesses and for nothing else, and a thickness left to the simplex would be overwritten by the sizing in the same evaluation. "
		"Every other field (planform poles, spans, placements, lengths, the cruise ratio) is the outer Nelder-Mead simplex's. Thicknesses with the same SIZING GROUP name share one sized value (a wing's main and flap skins, the two spar webs); a thickness with no group is its own. With 'No sizing' ticked the thicknesses stay at the project's values.\n\n"
		"Spline weights and knots are hidden by default (they are rarely design variables); tick the box to show them. For a NURBS-planform wing, 'chord' is not a single field; it lives in the leading/trailing-edge curve poles. A changed set of simplex variables needs a FRESH output folder (the evaluation cache is keyed on the design vector); the driver refuses to resume otherwise.\n\n"
		"LOAD CASES\n\n"
		"The cases are defined in Model > Load Cases and saved with the project; this file only says which of them run (all, unless some are unticked), which one is the CRUISE -- the range operating point whose span loading gives the induced drag -- and which structural case carries the MODAL analysis for the first-mode floor. Left automatic, the cruise is the V_C-anchored case (or one named Cruise) and the modes go on the first other case. Every case's anchor re-resolves against each design's V-n diagram, so the loads follow the weight.");

	const TCHAR* kConstraintHelp = TEXT(
		"CONSTRAINTS\n\n"
		"A constraint holds a DERIVED quantity (not a design variable) inside a band. Tick a function and give it a minimum and a maximum -- absolute values of the coefficient, either may be blank for unbounded. A design whose value leaves [min, max] is penalised in proportion to how far it strays, so it is never chosen as the feasible best and the simplex is steered back.\n\n"
		"TAIL VOLUME COEFFICIENTS. These size the tail against the wing. The moment arm is measured from the aircraft centre of gravity to the tail's aerodynamic centre (the quarter-chord of its mean aerodynamic chord) -- the stability convention (Etkin, Roskam):\n"
		"    horizontal:  V_H = (x_HT - x_cg) * S_HT / (mac_wing * S_wing)\n"
		"    vertical:    V_V = (x_VT - x_cg) * S_VT / (b_wing  * S_wing)\n"
		"The horizontal coefficient is normalised by the wing mean aerodynamic chord, the vertical by the wing span (the pitch vs. yaw length scales). The tail aerodynamic centre, wing MAC/area/span and the CG are all taken from the built geometry and the mass model (point masses included). A single centreline fin's area is counted once.\n\n"
		"Typical values (Raymer, Table 6.4): V_H about 0.5-0.8 and V_V about 0.02-0.07 for light aircraft; small UAVs run a little lower (V_H ~0.45, V_V ~0.03). The preset buttons fill both bands at a class's historical value +-20%; edit freely afterwards. The tails are found by name (Wing / HT / VT) with a geometric fallback (a vertical surface is the fin; an aft horizontal surface is the tailplane).\n\n"
		"STRUCTURE. The inner sizing holds every shell component's discrete-KS von Mises failure index at or below the limit (1 = the allowable stress), over every chosen load case, and the first elastic mode (free-free, point masses on) at or above the floor. A design the sizing cannot bring inside these is penalised.\n\n"
		"TRIM. Each load case is trimmed in angle of attack and one control to its load factor with |C_m| below the tolerance. Unticked, the project's own trim settings (Model > Load Cases) apply.");
}

void ShowAerotelicOptimizationDialog(TFunction<void(const FText&)> Status)
{
	UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
	if (Doc == nullptr || Doc->GetEntities().Num() == 0)
	{
		if (Status) Status(LOCTEXT("NoProject", "Open or build a project first: the optimization variables are its fields."));
		return;
	}
	if (!Doc->HasCurrentPath())
	{
		if (Status) Status(LOCTEXT("NoPath", "Save the project first: the optimisation file lives beside it and the optimiser runs on the file on disk."));
		return;
	}

	const FVector2D Size(1040, 1180);   // taller: two 1/3-height charts + the controls fit
	TSharedRef<SWindow> Window = SNew(SWindow)
		.Title(LOCTEXT("Title", "Optimization"))
		.ClientSize(Size)
		.SupportsMaximize(true)
		.SupportsMinimize(true);

	TSharedRef<FDialog> D = MakeShared<FDialog>();
	D->Status = Status;
	D->Window = Window;
	if (!D->LoadProjectTree())
	{
		if (Status) Status(LOCTEXT("NoTree", "Could not read the project's variables."));
		return;
	}
	D->SpecPath = FDialog::DefaultSpecPath();
	const FString LoadProblem = D->Load();
	if (!LoadProblem.IsEmpty()) UE_LOG(LogAerotelicOptimization, Warning, TEXT("%s: %s"), *D->SpecPath, *LoadProblem);

	auto PickParent = [D]() -> const void*
	{
		TSharedPtr<SWindow> Win = D->Window.Pin();
		return Win.IsValid() ? FSlateApplication::Get().FindBestParentWindowHandleForDialogs(Win.ToSharedRef()) : nullptr;
	};
	auto BrowseDir = [PickParent](TSharedPtr<SEditableTextBox> Box, FString* Target, FString Title)
	{
		IDesktopPlatform* Desktop = FDesktopPlatformModule::Get();
		if (Desktop == nullptr || !Box.IsValid()) return;
		FString Picked;
		if (Desktop->OpenDirectoryDialog(PickParent(), Title, Box->GetText().ToString(), Picked)) { *Target = FPaths::ConvertRelativePathToFull(Picked); Box->SetText(FText::FromString(*Target)); }
	};
	const FString YamlFilter = TEXT("Optimisation files (*.yaml)|*.yaml|All Files (*.*)|*.*");
	auto OpenFile = [D, PickParent, YamlFilter]()
	{
		IDesktopPlatform* Desktop = FDesktopPlatformModule::Get();
		if (Desktop == nullptr) return;
		TArray<FString> Files;
		if (Desktop->OpenFileDialog(PickParent(), TEXT("Open optimisation file"), FPaths::GetPath(D->SpecPath), FPaths::GetCleanFilename(D->SpecPath), YamlFilter, EFileDialogFlags::None, Files) && Files.Num() > 0)
			D->OpenSpec(Files[0]);
	};
	// Save as: the same set-up under a new name (a second process beside the
	// project). New: a fresh set-up under a new name.
	auto SaveAs = [D, PickParent, YamlFilter](bool bFresh)
	{
		IDesktopPlatform* Desktop = FDesktopPlatformModule::Get();
		if (Desktop == nullptr) return;
		TArray<FString> Files;
		const FString Suggest = bFresh ? (FPaths::GetBaseFilename(FDialog::ProjectPath()) + TEXT("_opt.yaml")) : FPaths::GetCleanFilename(D->SpecPath);
		if (!Desktop->SaveFileDialog(PickParent(), bFresh ? TEXT("New optimisation file") : TEXT("Save optimisation file as"), FPaths::GetPath(D->SpecPath), Suggest, YamlFilter, EFileDialogFlags::None, Files) || Files.Num() == 0) return;
		FString Path = FPaths::ConvertRelativePathToFull(Files[0]);
		if (FPaths::GetExtension(Path).IsEmpty()) Path += TEXT(".yaml");
		if (bFresh)
		{
			IFileManager::Get().Delete(*Path, false, true, true);   // a chosen existing file is replaced by the fresh set-up
			D->OpenSpec(Path);
		}
		else
		{
			// keep the state, retarget the file; the output folder follows the new name
			D->SpecPath = Path;
			D->DefaultOutDir();
			D->SyncWidgets();
			D->Write();
			D->RefreshPlot();
		}
	};

	TSharedRef<SWidget> FileBar =
		SNew(SHorizontalBox)
		+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0) [ SNew(STextBlock).Text(LOCTEXT("FileLbl", "Optimisation file:")).ColorAndOpacity(FSlateColor(FLinearColor(0.8f, 0.85f, 1.0f))) ]
		+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center)
		[ SAssignNew(D->SpecBox, SEditableTextBox).Text(FText::FromString(D->SpecPath))
			.OnTextCommitted_Lambda([D](const FText& T, ETextCommit::Type C) { if (C == ETextCommit::OnEnter) { const FString P = T.ToString().TrimStartAndEnd(); if (!P.IsEmpty() && P != D->SpecPath) D->OpenSpec(P); } }) ]
		+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0, 0, 0).VAlign(VAlign_Center) [ SNew(SButton).Text(LOCTEXT("SaveFile", "Save")).ToolTipText(LOCTEXT("SaveTip", "Write the set-up to this file now (every edit is also written as it is made)")).OnClicked_Lambda([D]() { D->Write(); return FReply::Handled(); }) ]
		+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0, 0, 0).VAlign(VAlign_Center) [ SNew(SButton).Text(LOCTEXT("OpenFile", "Open...")).OnClicked_Lambda([OpenFile]() { OpenFile(); return FReply::Handled(); }) ]
		+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0, 0, 0).VAlign(VAlign_Center) [ SNew(SButton).Text(LOCTEXT("SaveAsFile", "Save as...")).ToolTipText(LOCTEXT("SaveAsTip", "Copy this set-up to another file (a second optimisation process beside the project)")).OnClicked_Lambda([SaveAs]() { SaveAs(false); return FReply::Handled(); }) ]
		+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0, 0, 0).VAlign(VAlign_Center) [ SNew(SButton).Text(LOCTEXT("NewFile", "New...")).ToolTipText(LOCTEXT("NewTip", "Start a fresh set-up in a new file")).OnClicked_Lambda([SaveAs]() { SaveAs(true); return FReply::Handled(); }) ];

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

	auto Num = [D](const FText& Label, TFunction<double()> Get, TFunction<void(double)> Set, double Min, double Max, double Delta)
	{
		return SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 4, 0) [ SNew(STextBlock).Text(Label) ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 14, 0)
			[ SNew(SBox).WidthOverride(78.0f) [ SNew(SAerotelicNumericEntry).Value_Lambda([Get]() { return Get(); }).MinValue(Min).MaxValue(Max).Delta(Delta).LiveUpdate(false).OnValueCommitted_Lambda([D, Set](double V, ETextCommit::Type) { Set(V); D->Write(); }) ] ];
	};

	TSharedRef<SWidget> ControlsGroup = MakeGroup(LOCTEXT("RunGroup", "Run the optimiser (settings are saved in the optimisation file)"),
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0) [ SNew(SBox).WidthOverride(92.0f) [ SNew(STextBlock).Text(LOCTEXT("OutLbl", "Output folder:")) ] ]
			+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center) [ SAssignNew(D->OutBox, SEditableTextBox).Text(FText::FromString(D->OutDir)).OnTextCommitted_Lambda([D](const FText& T, ETextCommit::Type) { D->OutDir = T.ToString(); D->LastHistoryRows = -1; D->Write(); D->RefreshPlot(); }) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(6, 0, 0, 0).VAlign(VAlign_Center) [ SNew(SButton).Text(LOCTEXT("BrowseOut", "Browse...")).OnClicked_Lambda([D, BrowseDir]() { BrowseDir(D->OutBox, &D->OutDir, TEXT("Output folder")); D->LastHistoryRows = -1; D->Write(); D->RefreshPlot(); return FReply::Handled(); }) ]
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 6)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth() [ Num(LOCTEXT("MaxEvals", "Max evals:"), [D]() { return D->MaxEvals; }, [D](double V) { D->MaxEvals = V; }, 1, 100000, 1) ]
			+ SHorizontalBox::Slot().AutoWidth() [ Num(LOCTEXT("Budget", "Budget h:"), [D]() { return D->BudgetHours; }, [D](double V) { D->BudgetHours = V; }, 0.1, 1000, 0.5) ]
			+ SHorizontalBox::Slot().AutoWidth() [ Num(LOCTEXT("Passes", "Passes:"), [D]() { return D->Passes; }, [D](double V) { D->Passes = V; }, 1, 5, 1) ]
			+ SHorizontalBox::Slot().AutoWidth() [ Num(LOCTEXT("WeightTol", "Weight tol:"), [D]() { return D->WeightTol; }, [D](double V) { D->WeightTol = V; }, 0.001, 0.5, 0.005) ]
			+ SHorizontalBox::Slot().AutoWidth() [ Num(LOCTEXT("SizeIter", "Sizing iters:"), [D]() { return D->SizingMaxIter; }, [D](double V) { D->SizingMaxIter = V; }, 1, 100, 1) ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
			  [ SNew(SCheckBox).IsChecked_Lambda([D]() { return D->bNoSizing ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; }).OnCheckStateChanged_Lambda([D](ECheckBoxState St) { D->bNoSizing = (St == ECheckBoxState::Checked); D->Write(); }) [ SNew(STextBlock).Text(LOCTEXT("NoSizing", "No sizing (geometry only, faster; thicknesses stay as in the project)")) ] ]
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 4)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 8, 0) [ SNew(SButton).Text(LOCTEXT("Run", "Run")).OnClicked_Lambda([D]() { D->Launch(); return FReply::Handled(); }) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 8, 0) [ SNew(SButton).Text(LOCTEXT("StopBtn", "Stop")).OnClicked_Lambda([D]() { D->Stop(); return FReply::Handled(); }) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 8, 0) [ SNew(SButton).Text(LOCTEXT("RefreshBtn", "Refresh")).ToolTipText(LOCTEXT("RefreshTip", "Re-read the output folder's history.csv now")).OnClicked_Lambda([D]() { D->LastHistoryRows = -1; D->RefreshPlot(); return FReply::Handled(); }) ]
			+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 8, 0) [ SNew(SButton).Text(LOCTEXT("DiagnoseBtn", "Diagnose...")).ToolTipText(LOCTEXT("DiagnoseTip", "Open the Agent window on this run's output folder: ask the diagnostician what is limiting the run")).OnClicked_Lambda([D]() { ShowAerotelicAgentDialog(D->Status, FString::Printf(TEXT("Diagnose the optimisation run at %s: what is limiting its progress, and what would change that?"), *D->Absolutise(FromStd(D->ToSpec().output)))); return FReply::Handled(); }) ]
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
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0) [ SNew(STextBlock).Text(LOCTEXT("DescLbl", "Description:")) ]
			+ SHorizontalBox::Slot().FillWidth(1.0f) [ SAssignNew(D->DescBox, SEditableTextBox).Text(FText::FromString(D->Description)).HintText(LOCTEXT("DescHint", "(what this optimisation process is for)")).OnTextCommitted_Lambda([D](const FText& T, ETextCommit::Type) { D->Description = T.ToString(); D->Write(); }) ]
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
		[ TreeGroup ]
		+ SVerticalBox::Slot().FillHeight(1.0f).Padding(0, 0, 0, 8)
		[
			MakeFillGroup(LOCTEXT("SelGroup", "Design variables (absolute bounds, blank = unbounded; thicknesses are the sizing's)"),
				SNew(SVerticalBox)
				+ SVerticalBox::Slot().FillHeight(1.0f)
				[ SNew(SBox).MinDesiredHeight(120.0f) [ SNew(SScrollBox).ScrollBarAlwaysVisible(true) + SScrollBox::Slot() [ SAssignNew(D->SelBox, SVerticalBox) ] ] ]
				+ SVerticalBox::Slot().AutoHeight().Padding(0, 6, 0, 0)
				[
					SNew(SButton).Text(LOCTEXT("ClearAll", "Clear all"))
					.OnClicked_Lambda([D]() { D->Sel.Reset(); D->RebuildSel(); D->Write(); return FReply::Handled(); })
				])
		]
		+ SVerticalBox::Slot().AutoHeight()
		[ SAssignNew(D->Lbl, STextBlock).AutoWrapText(true).ColorAndOpacity(FSlateColor(FLinearColor(0.85f, 0.85f, 0.85f))) ];

	// ---- Tab: Constraints (predefined bounded functions + the structural limits) ----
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
	TSharedRef<SWidget> StructureRows =
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth() [ Num(LOCTEXT("KsLimit", "Failure index (KS) <="), [D]() { return D->KsLimit; }, [D](double V) { D->KsLimit = V; }, 0.05, 10.0, 0.05) ]
			+ SHorizontalBox::Slot().AutoWidth() [ Num(LOCTEXT("FMin", "First mode f1 >=  Hz"), [D]() { return D->FMin; }, [D](double V) { D->FMin = V; }, 0.0, 1000.0, 0.5) ]
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 6, 0, 2)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 6, 0)
			[ SNew(SCheckBox).IsChecked_Lambda([D]() { return D->bCmTol ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; }).OnCheckStateChanged_Lambda([D](ECheckBoxState St) { D->bCmTol = (St == ECheckBoxState::Checked); D->Write(); })
				[ SNew(STextBlock).Text(LOCTEXT("CmTolOn", "Trim tolerance for this run:  |C_m| <=")) ] ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
			[ SNew(SBox).WidthOverride(78.0f) [ SNew(SAerotelicNumericEntry).Value_Lambda([D]() { return D->CmTol; }).MinValue(0.0001).MaxValue(1.0).Delta(0.005).LiveUpdate(false).IsEnabled_Lambda([D]() { return D->bCmTol; }).OnValueCommitted_Lambda([D](double V, ETextCommit::Type) { D->CmTol = V; D->Write(); }) ] ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(8, 0, 0, 0) [ SNew(STextBlock).Text(LOCTEXT("CmTolOff", "(unticked: the project's own trim settings)")).ColorAndOpacity(FSlateColor(FLinearColor(0.6f, 0.6f, 0.6f))) ]
		];
	TSharedRef<SWidget> ConstraintsTab =
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
		[ SNew(STextBlock).AutoWrapText(true)
			.Text(LOCTEXT("ConIntro", "Hold a derived quantity inside a band. Tick a function and set an absolute minimum and maximum (either may be blank = unbounded); a design whose value leaves the band is penalised, so the optimiser is steered back. The structural limits bound the inner sizing. All saved in the optimisation file.")) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
		[ MakeGroup(LOCTEXT("ConFuncs", "Constraint functions"), ConRows) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
		[ MakeGroup(LOCTEXT("ConPresets", "Typical bands by class (Raymer Table 6.4) -- click to fill both"), CatWrap) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
		[ MakeGroup(LOCTEXT("ConStructure", "Structure and trim (the inner sizing's limits)"), StructureRows) ]
		+ SVerticalBox::Slot().FillHeight(1.0f)
		[ MakeFillGroup(LOCTEXT("ConHelpGroup", "Help"),
			SNew(SScrollBox) + SScrollBox::Slot().Padding(2) [ SNew(STextBlock).AutoWrapText(true).Text(FText::FromString(kConstraintHelp)) ]) ];

	// ---- Tab: Load cases (which of the project's run; the cruise; the modes) ----
	TSharedRef<SWidget> CasesTab =
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
		[ SNew(STextBlock).AutoWrapText(true)
			.Text(LOCTEXT("CasesIntro", "The load cases are defined in Model > Load Cases and saved with the project. Tick the ones this optimisation runs (every evaluation trims each one and sizes the structure to all of them), name the CRUISE (the range operating point: its span loading gives the induced drag, and it is a sizing case too) and the structural case that carries the MODAL analysis for the first-mode floor. Left automatic, the cruise is the V_C-anchored case or one named Cruise, and the modes go on the first other case.")) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
		[ MakeGroup(LOCTEXT("CasesGroup", "Cases of the project (ticked = run)"), SAssignNew(D->CaseBox, SVerticalBox)) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
		[ MakeGroup(LOCTEXT("RolesGroup", "Roles"),
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0) [ SNew(SBox).WidthOverride(200.0f) [ SNew(STextBlock).Text(LOCTEXT("CruiseLbl", "Cruise (range operating point):")) ] ]
				+ SHorizontalBox::Slot().AutoWidth() [ SNew(SBox).WidthOverride(260.0f) [ D->CaseCombo(true) ] ]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0) [ SNew(SBox).WidthOverride(200.0f) [ SNew(STextBlock).Text(LOCTEXT("ModesLbl", "Carries the modal analysis:")) ] ]
				+ SHorizontalBox::Slot().AutoWidth() [ SNew(SBox).WidthOverride(260.0f) [ D->CaseCombo(false) ] ]
			]) ];

	// ---- Tab: Help ----
	TSharedRef<SWidget> HelpTab =
		SNew(SScrollBox) + SScrollBox::Slot().Padding(4) [ SNew(STextBlock).AutoWrapText(true).Text(FText::FromString(kHelp)) ];

	TArray<FAerotelicTab> TabList;
	TabList.Add({ LOCTEXT("TabVars", "Design variables"), VarsTab });
	TabList.Add({ LOCTEXT("TabConstraints", "Constraints"), ConstraintsTab });
	TabList.Add({ LOCTEXT("TabCases", "Load cases"), CasesTab });
	TabList.Add({ LOCTEXT("TabProcess", "Optimization process"), RunTab });
	TabList.Add({ LOCTEXT("TabHelp", "Help"), HelpTab });

	Window->SetContent(
		SNew(SBorder).Padding(12)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8) [ FileBar ]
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
	D->SyncWidgets();        // rows, cases, boxes from the loaded state (also builds the series picker)
	if (LoadProblem.IsEmpty()) D->Write();
	else
	{
		const FText Msg = FText::Format(LOCTEXT("OpenProblem2", "{0}: {1}"), FText::FromString(D->SpecPath), FText::FromString(LoadProblem));
		if (D->Lbl.IsValid()) D->Lbl->SetText(Msg);
		if (Status) Status(Msg);
	}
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
