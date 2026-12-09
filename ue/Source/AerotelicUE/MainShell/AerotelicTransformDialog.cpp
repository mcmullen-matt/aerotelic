#include "AerotelicTransformDialog.h"

#include "Widgets/SWindow.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Input/SComboBox.h"
#include "Framework/Application/SlateApplication.h"
#include "Styling/CoreStyle.h"

#include "Widgets/NumericEntry.h"
#include "Widgets/TabStrip.h"
#include "Widgets/CurveTabControls.h"
#include "Widgets/AerotelicDialogWindow.h"
#include "Widgets/MessageBox.h"
#include "Widgets/SceneView.h"

// Last: OCCT's Handle() macro vs engine headers.
#include "Entity/AerotelicEntityActor.h"
#include "Entity/AerotelicDocumentSubsystem.h"

#define LOCTEXT_NAMESPACE "AerotelicTransformDialog"

using aerotelic::EulerOrder;
using aerotelic::Placement;

namespace
{
	TMap<TWeakObjectPtr<AAerotelicEntityActor>, TWeakPtr<SWindow>> GOpenTransformDialogs;

	// What the dialog edits: a DRAFT of the entity's placement. Every field
	// reads and writes this, never the entity; Apply hands it over
	// (ApplyPlacement, which is when the entity moves, the booleans over
	// it rebuild and the lattices over it regenerate) and Revert re-reads
	// the entity's. The dialog is modeless, so this lives in a shared
	// object the widgets' lambdas own, not on the stack of the function
	// that opened the window.
	struct FTransformDraft
	{
		Placement P;
		bool bDirty = false;
		// A surface anchor (2026-12-03): each checked component of the
		// translation is derived from the point at (U, V) on AnchorEntity's body
		// AnchorBody; the rest stay typed. Edited here; Apply stores it on the
		// actor and the document resolves it (on reload and each optimiser pass).
		bool bAnchor[3] = { false, false, false };   // X, Y, Z
		FString AnchorEntity;
		FString AnchorBody;
		double U = 0.0, V = 0.0;
		FString AnchorNote;      // the last resolve's words, for the read-out
		TSharedPtr<class SAerotelicSceneView> View;   // the pick view (anchoring)

		bool AnyAnchored() const { return bAnchor[0] || bAnchor[1] || bAnchor[2]; }
	};

	// After any edit: keep the axis and angle the geometry would use in
	// step with the Euler triple (when that is the authored form), exactly
	// as ApplyPlacement does on the entity, so the "Composes to" read-out
	// and a later switch of approach see what Apply will see.
	void Touched(FTransformDraft& D)
	{
		aerotelic::SyncPlacementRotation(D.P);
		D.bDirty = true;
	}

	enum EPlacementField : int32 { TX = 0, TY, TZ, AX, AY, AZ, Angle };

	// Yaw-pitch-roll first: the order an aircraft is actually described in.
	const EulerOrder kOrders[6] = { EulerOrder::ZYX, EulerOrder::XYZ, EulerOrder::XZY,
		EulerOrder::YXZ, EulerOrder::YZX, EulerOrder::ZXY };

	FText OrderLabel(EulerOrder Order)
	{
		switch (Order)
		{
		case EulerOrder::ZYX: return LOCTEXT("OrderZYX", "Z, Y, X  (yaw, pitch, roll)");
		case EulerOrder::XYZ: return LOCTEXT("OrderXYZ", "X, Y, Z");
		case EulerOrder::XZY: return LOCTEXT("OrderXZY", "X, Z, Y");
		case EulerOrder::YXZ: return LOCTEXT("OrderYXZ", "Y, X, Z");
		case EulerOrder::YZX: return LOCTEXT("OrderYZX", "Y, Z, X");
		case EulerOrder::ZXY: return LOCTEXT("OrderZXY", "Z, X, Y");
		}
		return FText::GetEmpty();
	}

	// "1st (Z):" and so on: which axis a given angle turns about depends on
	// the chosen order, so the row labels follow it.
	FText AngleRowLabel(EulerOrder Order, int32 Index)
	{
		static const FText kOrdinals[3] = { LOCTEXT("First", "1st"), LOCTEXT("Second", "2nd"), LOCTEXT("Third", "3rd") };
		static const FText kAxes[3] = { LOCTEXT("AxisNameX", "X"), LOCTEXT("AxisNameY", "Y"), LOCTEXT("AxisNameZ", "Z") };
		const int32 AxisIndex = aerotelic::EulerOrderAxes(Order)[Index];
		return FText::Format(LOCTEXT("AngleRow", "{0} ({1}):"), kOrdinals[Index], kAxes[AxisIndex]);
	}

	// Which approach the Rotation tab is showing. Not a separate dialog
	// setting: it is the placement's own record of how its rotation was
	// authored (applied with the rest, saved with the project), so
	// re-opening the dialog comes back to the same tab.
	bool UsingEuler(const Placement& P)
	{
		return P.euler.used;
	}

	double GetPlacementValue(const Placement& P, int32 Field)
	{
		switch (Field)
		{
		case TX: return P.translation[0];
		case TY: return P.translation[1];
		case TZ: return P.translation[2];
		case AX: return P.rotation_axis[0];
		case AY: return P.rotation_axis[1];
		case AZ: return P.rotation_axis[2];
		case Angle: return P.rotation_deg;
		}
		return 0.0;
	}

	void SetPlacementValue(FTransformDraft& D, int32 Field, double Value)
	{
		// Belt and braces: under the Euler approach the axis and angle are
		// derived, so a write here would be overwritten by the next sync.
		// The fields are not on screen in that mode, so this cannot fire.
		if (Field >= AX && D.P.euler.used) return;
		switch (Field)
		{
		case TX: D.P.translation[0] = Value; break;
		case TY: D.P.translation[1] = Value; break;
		case TZ: D.P.translation[2] = Value; break;
		case AX: D.P.rotation_axis[0] = Value; break;
		case AY: D.P.rotation_axis[1] = Value; break;
		case AZ: D.P.rotation_axis[2] = Value; break;
		case Angle: D.P.rotation_deg = Value; break;
		}
		Touched(D);
	}

	// What the Euler rows show. Once the triple is the authored rotation it
	// is simply those three numbers; before that it is the rotation
	// actually in effect, decomposed into the chosen order -- switching
	// approach and finding three zeros beside a live rotation would be the
	// same kind of lie the axis fields used to tell.
	std::array<double, 3> DisplayedEulerAngles(const Placement& P)
	{
		if (P.euler.used) return P.euler.angles_deg;
		return aerotelic::EulerAnglesFromMatrix(
			aerotelic::RotationMatrix(P.rotation_axis, P.rotation_deg), P.euler.order, P.euler.intrinsic);
	}

	void SetEulerAngle(FTransformDraft& D, int32 Index, double Value)
	{
		D.P.euler.angles_deg = DisplayedEulerAngles(D.P);
		D.P.euler.angles_deg[Index] = Value;
		Touched(D);
	}

	// Changing the order or the frame keeps the three angles and turns the
	// entity differently: the user is declaring which convention their
	// numbers are in, not re-reading the same orientation. (Under the
	// axis/angle approach there is nothing to keep -- the rotation stays
	// put and the Euler rows, if the user switches, re-derive.)
	void SetEulerConvention(FTransformDraft& D, EulerOrder Order, bool bIntrinsic)
	{
		D.P.euler.order = Order;
		D.P.euler.intrinsic = bIntrinsic;
		Touched(D);
	}

	// Switching approach never moves the entity. To Euler: adopt the three
	// angles the rows are already showing. To axis/angle: keep the axis and
	// angle those composed to, which the placement already holds.
	void SetApproach(FTransformDraft& D, bool bEuler)
	{
		if (D.P.euler.used == bEuler) return;
		if (bEuler) D.P.euler.angles_deg = DisplayedEulerAngles(D.P);
		D.P.euler.used = bEuler;
		Touched(D);
	}

	TSharedRef<SWidget> Heading(const FText& Label)
	{
		return SNew(STextBlock).Text(Label).Font(FCoreStyle::GetDefaultFontStyle("Bold", 10));
	}

	TSharedRef<SWidget> OnlyWhen(TAttribute<EVisibility> Vis, TSharedRef<SWidget> Content)
	{
		return SNew(SBox).Visibility(Vis) [ Content ];
	}

	// "Label:" on the left, the control filling the rest -- every row in
	// this dialog, whether it holds a number or a combo.
	TSharedRef<SWidget> FormRow(TAttribute<FText> Label, TSharedRef<SWidget> Control)
	{
		return SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 2, 8, 2)
			[ SNew(SBox).WidthOverride(62) [ SNew(STextBlock).Text(Label) ] ]
			+ SHorizontalBox::Slot().FillWidth(1).Padding(1) [ Control ];
	}

	// A combo over a fixed list of labels whose selection lives in the
	// draft, not in the widget: the displayed text is read back every
	// frame, so nothing can drift out of step with the placement.
	//
	// The options array is owned HERE and captured into the lambdas the
	// widget owns, so it lives exactly as long as the combo. SComboBox
	// keeps only a raw pointer to it and the text below indexes it on
	// every paint, so an array living in the caller's stack frame is a
	// use-after-free the moment the dialog function returns.
	TSharedRef<SWidget> ChoiceCombo(const TArray<FText>& Labels,
		TFunction<int32()> GetIndex, TFunction<void(int32)> SetIndex)
	{
		TSharedRef<TArray<TSharedPtr<FString>>> Options = MakeShared<TArray<TSharedPtr<FString>>>();
		for (const FText& Label : Labels)
		{
			Options->Add(MakeShared<FString>(Label.ToString()));
		}
		auto At = [Options](int32 Index) { return (*Options)[FMath::Clamp(Index, 0, Options->Num() - 1)]; };

		return SNew(SComboBox<TSharedPtr<FString>>)
			.OptionsSource(&Options.Get())
			.InitiallySelectedItem(At(GetIndex()))
			.OnGenerateWidget_Lambda([](TSharedPtr<FString> S) { return SNew(STextBlock).Text(FText::FromString(*S)); })
			.OnSelectionChanged_Lambda([Options, SetIndex](TSharedPtr<FString> S, ESelectInfo::Type)
			{
				if (!S.IsValid()) return;
				const int32 Index = Options->IndexOfByKey(S);
				if (Index != INDEX_NONE) SetIndex(Index);
			})
			[
				SNew(STextBlock).Text_Lambda([At, GetIndex]() { return FText::FromString(*At(GetIndex())); })
			];
	}

	const FText kHelp = LOCTEXT("Help",
		"WHERE THE ENTITY SITS\n"
		"Translation is where the entity's origin goes. The rotation is applied first, about the origin, and the translation after it, so an entity turns in place and then moves. The two have a tab each.\n\n"
		"APPLY AND REVERT\n"
		"The fields edit a copy of the placement held by this dialog: nothing moves until Apply, which hands the copy to the entity -- the entity moves, every boolean over it rebuilds and every lattice over it regenerates. Revert puts the fields back to the placement the entity has. Closing the dialog with edits unapplied discards them.\n\n"
		"APPROACH\n"
		"The Rotation tab offers two ways to say the same thing, and the entity remembers which one you used -- the project file stores it, so the tab comes back the way you left it. Switching approach never moves the entity: each one opens on the rotation already in effect, expressed its way.\n\n"
		"AXIS AND ANGLE\n"
		"One turn of so many degrees about one axis. This is what the project file stores and what the geometry uses under either approach. The axis is a direction, not a unit vector: (0, 2, 1) and (0, 0.894, 0.447) are the same axis, and it is kept exactly as typed, so a 1 you type stays a 1. It is also kept while the angle is still zero, so you can set the axis first and wind the angle on afterwards.\n\n"
		"EULER ANGLES\n"
		"The same rotation as three turns in sequence, for an aircraft usually yaw then pitch then roll. Order lists the axes in the order the turns happen and the three angles run with it: the 1st row is the first turn. Axes chooses whether each turn is about the axes the earlier turns already moved (moving, the aircraft convention) or about the fixed world axes. Those are the same rotations read in opposite order, so moving Z,Y,X equals fixed X,Y,Z with the angles reversed. Changing Order or Axes keeps your three numbers and turns the entity differently -- you are declaring which convention they are in.\n"
		"\"Composes to\" is the single axis and angle the three turns amount to, which is what gets stored beside them.\n\n"
		"WHY BOTH ARE KEPT\n"
		"Three angles cannot be recovered from an axis and an angle uniquely, and at gimbal lock (middle angle at plus or minus 90 degrees) not at all: the first and third turns are then about the same axis and only their sum means anything, so a decomposition there puts the whole sum on the first row and leaves the third at zero. That is why the three angles are stored as well as the axis and angle they compose to -- and why, under the axis/angle approach, the Euler rows show only one of the decompositions that would do.");
}

void OpenAerotelicTransformDialog(AAerotelicEntityActor* Entity)
{
	if (Entity == nullptr)
	{
		return;
	}
	if (TWeakPtr<SWindow>* Existing = GOpenTransformDialogs.Find(Entity))
	{
		if (TSharedPtr<SWindow> Win = Existing->Pin())
		{
			Win->BringToFront();
			FSlateApplication::Get().SetKeyboardFocus(Win);
			return;
		}
	}

	TWeakObjectPtr<AAerotelicEntityActor> Weak = Entity;
	TSharedRef<FTransformDraft> Draft = MakeShared<FTransformDraft>();
	Draft->P = Entity->GetPlacement();
	if (const TOptional<FAerotelicPlacementAnchor>& Existing = Entity->GetPlacementAnchor(); Existing.IsSet())
	{
		Draft->bAnchor[0] = Existing->Axis[0];
		Draft->bAnchor[1] = Existing->Axis[1];
		Draft->bAnchor[2] = Existing->Axis[2];
		Draft->AnchorEntity = Existing->Entity;
		Draft->AnchorBody = Existing->Body;
		Draft->U = Existing->U;
		Draft->V = Existing->V;
	}

	// The entities this one can anchor TO: every built body whose mesh carries
	// the per-vertex (u, v) the resolve and pick need -- wings, fuselages,
	// nacelles, primitives (CanAnchorToSource) -- not itself.
	TArray<FText> SourceLabels;
	TArray<FString> SourceNames;
	if (UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get())
	{
		for (const TWeakObjectPtr<AAerotelicEntityActor>& W : Doc->GetEntities())
		{
			if (W.IsValid() && W.Get() != Entity && UAerotelicDocumentSubsystem::CanAnchorToSource(W.Get()))
			{
				SourceNames.Add(W->EntityName);
				SourceLabels.Add(FText::FromString(W->EntityName));
			}
		}
	}
	if (Draft->AnchorEntity.IsEmpty() && SourceNames.Num() > 0) Draft->AnchorEntity = SourceNames[0];

	auto FindSource = [](const FString& Name) -> AAerotelicEntityActor*
	{
		UAerotelicDocumentSubsystem* D = UAerotelicDocumentSubsystem::Get();
		if (D == nullptr) return nullptr;
		for (const TWeakObjectPtr<AAerotelicEntityActor>& W : D->GetEntities())
			if (W.IsValid() && W->EntityName == Name) return W.Get();
		return nullptr;
	};
	// Resolve (u, v) on the chosen source to a point and preview it as the
	// translation (so the entity moves on Apply and the fields show where).
	auto ResolvePreview = [Draft, FindSource]()
	{
		UAerotelicDocumentSubsystem* D = UAerotelicDocumentSubsystem::Get();
		AAerotelicEntityActor* Src = FindSource(Draft->AnchorEntity);
		if (D == nullptr || Src == nullptr) { Draft->AnchorNote = TEXT("choose a source body"); return; }
		FVector Pt;
		if (D->SurfaceAnchorPoint(Src, Draft->AnchorBody, Draft->U, Draft->V, Pt))
		{
			// Only the checked components follow the surface point.
			if (Draft->bAnchor[0]) Draft->P.translation[0] = Pt.X;
			if (Draft->bAnchor[1]) Draft->P.translation[1] = Pt.Y;
			if (Draft->bAnchor[2]) Draft->P.translation[2] = Pt.Z;
			Touched(*Draft);
			Draft->AnchorNote = FString::Printf(TEXT("surface point (%.4g, %.4g, %.4g)"), Pt.X, Pt.Y, Pt.Z);
		}
		else { Draft->AnchorNote = TEXT("could not resolve (u, v) there"); }
	};

	const TArray<FText> ApproachLabels = {
		LOCTEXT("ApproachAxis", "Axis and angle"), LOCTEXT("ApproachEuler", "Euler angles") };
	const TArray<FText> FrameLabels = {
		LOCTEXT("FrameMoving", "Moving (intrinsic)"), LOCTEXT("FrameFixed", "Fixed world axes") };
	TArray<FText> OrderLabels;
	for (EulerOrder Order : kOrders)
	{
		OrderLabels.Add(OrderLabel(Order));
	}

	// A placement field. Wide bounds throughout: an axis is a direction, so
	// the old -1..1 clamp only stopped honest ones being typed.
	auto Field = [Draft](int32 Index, double Delta, double Min, double Max)
	{
		return SNew(SAerotelicNumericEntry)
			.Value_Lambda([Draft, Index]() { return GetPlacementValue(Draft->P, Index); })
			.MinValue(Min).MaxValue(Max).Delta(Delta)
			.LiveUpdate(false)
			.OnValueCommitted_Lambda([Draft, Index](double V, ETextCommit::Type) { SetPlacementValue(*Draft, Index, V); });
	};

	// A UV field (0..1 round the section; the span fraction may be +/- on a
	// symmetric wing). Disabled unless anchoring; a commit re-resolves.
	auto UvField = [ResolvePreview](TFunction<double()> Get, TFunction<void(double)> Set, double Min, double Max)
	{
		return SNew(SAerotelicNumericEntry)
			.Value_Lambda([Get]() { return Get(); })
			.MinValue(Min).MaxValue(Max).Delta(0.02)
			.LiveUpdate(false)
			.OnValueCommitted_Lambda([Set, ResolvePreview](double V, ETextCommit::Type) { Set(V); ResolvePreview(); });
	};
	auto UpdateSourceView = [Draft, FindSource]()
	{
		if (!Draft->View.IsValid()) return;
		if (AAerotelicEntityActor* Src = FindSource(Draft->AnchorEntity))
		{
			Draft->View->SetShownActors(TArray<AActor*>{ Src });
			Draft->View->FrameShown();
			Draft->View->RequestRedraw();
		}
		else { Draft->View->SetShownActors(TArray<AActor*>{}); }
	};

	const bool bHasSources = SourceNames.Num() > 0;
	// One X / Y / Z anchor checkbox: ticking it makes that translation
	// component follow the picked surface point.
	auto AxisCheck = [Draft, bHasSources, UpdateSourceView, ResolvePreview](int32 i, const FText& Label)
	{
		return SNew(SCheckBox)
			.IsEnabled(bHasSources)
			.IsChecked_Lambda([Draft, i]() { return Draft->bAnchor[i] ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
			.OnCheckStateChanged_Lambda([Draft, i, UpdateSourceView, ResolvePreview](ECheckBoxState St)
			{
				Draft->bAnchor[i] = (St == ECheckBoxState::Checked);
				Touched(*Draft);
				if (Draft->AnyAnchored()) { UpdateSourceView(); ResolvePreview(); }
			})
			[ SNew(STextBlock).Text(Label) ];
	};

	TSharedRef<SWidget> AnchorPanel =
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight()
		[
			FormRow(LOCTEXT("AnchorSource", "On body:"), ChoiceCombo(SourceLabels,
				[Draft, SourceNames]()
				{
					const int32 I = SourceNames.IndexOfByKey(Draft->AnchorEntity);
					return I == INDEX_NONE ? 0 : I;
				},
				[Draft, SourceNames, UpdateSourceView, ResolvePreview](int32 Index)
				{
					if (SourceNames.IsValidIndex(Index)) Draft->AnchorEntity = SourceNames[Index];
					UpdateSourceView();
					ResolvePreview();
				}))
		]
		+ SVerticalBox::Slot().AutoHeight()
		[
			FormRow(LOCTEXT("AnchorBody", "Part:"),
				SNew(SEditableTextBox)
				.Text_Lambda([Draft]() { return FText::FromString(Draft->AnchorBody); })
				.HintText(LOCTEXT("BodyHint", "(first body)"))
				.OnTextCommitted_Lambda([Draft, ResolvePreview](const FText& T, ETextCommit::Type) { Draft->AnchorBody = T.ToString().TrimStartAndEnd(); ResolvePreview(); }))
		]
		+ SVerticalBox::Slot().AutoHeight() [ FormRow(LOCTEXT("AnchorU", "u:"), UvField([Draft]() { return Draft->U; }, [Draft](double V) { Draft->U = V; }, -1.0, 1.0)) ]
		+ SVerticalBox::Slot().AutoHeight() [ FormRow(LOCTEXT("AnchorV", "v:"), UvField([Draft]() { return Draft->V; }, [Draft](double V) { Draft->V = V; }, 0.0, 1.0)) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 4, 0, 0)
		[
			SNew(STextBlock).AutoWrapText(true).ColorAndOpacity(FSlateColor(FLinearColor(0.7f, 0.9f, 0.7f)))
			.Text_Lambda([Draft]() { return FText::FromString(Draft->AnchorNote.IsEmpty() ? TEXT("click the body below to pick, or type (u, v)") : Draft->AnchorNote); })
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 6, 0, 4)
		[ MakeInfoLabel(LOCTEXT("PickHint", "Click the body in the view to pick a surface point; drag empty space to orbit. u runs along the body (a wing's span, negative on the port half; a fuselage's length), v runs round the section.")) ]
		+ SVerticalBox::Slot().AutoHeight()
		[ SNew(SBox).HeightOverride(240.0f) [ SAssignNew(Draft->View, SAerotelicSceneView) ] ];

	// A typed X/Y/Z field, disabled while that component is anchored.
	auto XyzRow = [Draft, Field](int32 Index, const FText& Label)
	{
		return SNew(SBox).IsEnabled_Lambda([Draft, Index]() { return !Draft->bAnchor[Index]; })
			[ FormRow(Label, Field(Index, 0.1, -1.0e9, 1.0e9)) ];
	};

	// --------------------------------------------------------- translation
	TSharedRef<SWidget> TranslationTab =
		SNew(SScrollBox)
		+ SScrollBox::Slot()
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 4) [ Heading(LOCTEXT("Position", "Position of the entity's origin")) ]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 2)
			[
				SNew(STextBlock).ColorAndOpacity(FSlateColor(FLinearColor(0.8f, 0.8f, 0.8f)))
				.Text(bHasSources
					? LOCTEXT("AnchorAxesLabel", "Anchor a component to a body's surface:")
					: LOCTEXT("NoSources", "Anchor to a surface point (no built wing or fuselage to anchor to)"))
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 20, 0) [ AxisCheck(TX, LOCTEXT("AnchorXChk", "X")) ]
				+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 20, 0) [ AxisCheck(TY, LOCTEXT("AnchorYChk", "Y")) ]
				+ SHorizontalBox::Slot().AutoWidth() [ AxisCheck(TZ, LOCTEXT("AnchorZChk", "Z")) ]
			]
			+ SVerticalBox::Slot().AutoHeight() [ XyzRow(TX, LOCTEXT("X", "X:")) ]
			+ SVerticalBox::Slot().AutoHeight() [ XyzRow(TY, LOCTEXT("Y", "Y:")) ]
			+ SVerticalBox::Slot().AutoHeight() [ XyzRow(TZ, LOCTEXT("Z", "Z:")) ]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)
			[ OnlyWhen(TAttribute<EVisibility>::CreateLambda([Draft]() { return Draft->AnyAnchored() ? EVisibility::Visible : EVisibility::Collapsed; }), AnchorPanel) ]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 12, 0, 0)
			[
				MakeInfoLabel(LOCTEXT("TranslationHint",
					"X is the fuselage axis, Y lateral, Z vertical. Tick X, Y or Z to have that component follow the chosen surface point; the others stay as typed. An anchored component follows the surface as the body reshapes and on every optimiser pass."))
			]
		];
	// The pick: a click on the body in the view sets (u, v); a miss orbits.
	if (Draft->View.IsValid())
	{
		Draft->View->OnPickDown = [Draft, FindSource, ResolvePreview](const FVector2D&, const FVector& O, const FVector& Dir) -> bool
		{
			UAerotelicDocumentSubsystem* D = UAerotelicDocumentSubsystem::Get();
			AAerotelicEntityActor* Src = FindSource(Draft->AnchorEntity);
			if (D == nullptr || Src == nullptr) return false;
			FString Body; double u = 0.0, v = 0.0;
			if (!D->PickSurfaceUV(Src, O, Dir, Body, u, v)) return false;
			Draft->AnchorBody = Body;
			Draft->U = u;
			Draft->V = v;
			ResolvePreview();
			return true;
		};
		Draft->View->OnPickMove = [](const FVector2D&, const FVector&, const FVector&) { return true; };
		Draft->View->OnPickUp = [](const FVector2D&, const FVector&, const FVector&) { return true; };
		if (Draft->AnyAnchored()) UpdateSourceView();
	}

	// ---------------------------------------------- rotation: axis + angle
	TSharedRef<SWidget> AxisAnglePanel =
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 4) [ Heading(LOCTEXT("Axis", "Axis to turn about")) ]
		+ SVerticalBox::Slot().AutoHeight() [ FormRow(LOCTEXT("AxisX", "X:"), Field(AX, 0.01, -1.0e9, 1.0e9)) ]
		+ SVerticalBox::Slot().AutoHeight() [ FormRow(LOCTEXT("AxisY", "Y:"), Field(AY, 0.01, -1.0e9, 1.0e9)) ]
		+ SVerticalBox::Slot().AutoHeight() [ FormRow(LOCTEXT("AxisZ", "Z:"), Field(AZ, 0.01, -1.0e9, 1.0e9)) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 12, 0, 4) [ Heading(LOCTEXT("AngleHeading", "Angle")) ]
		+ SVerticalBox::Slot().AutoHeight() [ FormRow(LOCTEXT("Angle", "Degrees:"), Field(Angle, 1.0, -360.0, 360.0)) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 12, 0, 0)
		[
			MakeInfoLabel(LOCTEXT("AxisHint",
				"The axis is a direction, not a unit vector: it is kept exactly as typed, and kept while the angle is still zero, so you can set it first and wind the angle on afterwards."))
		];

	// --------------------------------------------------- rotation: euler
	auto CurrentOrder = [Draft]()
	{
		return Draft->P.euler.order;
	};
	auto AngleRow = [Draft, CurrentOrder](int32 Index)
	{
		return FormRow(TAttribute<FText>::CreateLambda([CurrentOrder, Index]() { return AngleRowLabel(CurrentOrder(), Index); }),
			SNew(SAerotelicNumericEntry)
			.Value_Lambda([Draft, Index]() { return DisplayedEulerAngles(Draft->P)[Index]; })
			.MinValue(-360.0).MaxValue(360.0).Delta(1.0)
			.LiveUpdate(false)
			.OnValueCommitted_Lambda([Draft, Index](double V, ETextCommit::Type) { SetEulerAngle(*Draft, Index, V); }));
	};

	TSharedRef<SWidget> EulerPanel =
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 4) [ Heading(LOCTEXT("Sequence", "Sequence of turns")) ]
		+ SVerticalBox::Slot().AutoHeight()
		[
			FormRow(LOCTEXT("Order", "Order:"), ChoiceCombo(OrderLabels,
				[CurrentOrder]()
				{
					for (int32 i = 0; i < 6; ++i) { if (kOrders[i] == CurrentOrder()) return i; }
					return 0;
				},
				[Draft](int32 Index)
				{
					SetEulerConvention(*Draft, kOrders[Index], Draft->P.euler.intrinsic);
				}))
		]
		+ SVerticalBox::Slot().AutoHeight()
		[
			FormRow(LOCTEXT("Frame", "Axes:"), ChoiceCombo(FrameLabels,
				[Draft]() { return Draft->P.euler.intrinsic ? 0 : 1; },
				[Draft, CurrentOrder](int32 Index) { SetEulerConvention(*Draft, CurrentOrder(), Index == 0); }))
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 12, 0, 4) [ Heading(LOCTEXT("Angles", "Angles (degrees)")) ]
		+ SVerticalBox::Slot().AutoHeight() [ AngleRow(0) ]
		+ SVerticalBox::Slot().AutoHeight() [ AngleRow(1) ]
		+ SVerticalBox::Slot().AutoHeight() [ AngleRow(2) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 12, 0, 0)
		[
			MakeMetricRow(LOCTEXT("Equivalent", "Composes to:"), TAttribute<FText>::CreateLambda([Draft]()
			{
				const Placement& P = Draft->P;
				aerotelic::EulerRotation E;
				E.used = true;
				E.intrinsic = P.euler.intrinsic;
				E.order = P.euler.order;
				E.angles_deg = DisplayedEulerAngles(P);
				const std::pair<std::array<double, 3>, double> AxisAngle = aerotelic::AxisAngleFromEuler(E);
				return FText::Format(LOCTEXT("EquivalentValue", "{0}° about ({1}, {2}, {3})"),
					FormatG(AxisAngle.second, 5), FormatG(AxisAngle.first[0], 4),
					FormatG(AxisAngle.first[1], 4), FormatG(AxisAngle.first[2], 4));
			}))
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 10, 0, 0)
		[
			MakeInfoLabel(LOCTEXT("EulerHint",
				"The 1st row is the first turn. Moving axes means each turn is about the axes the earlier turns already moved -- the aircraft convention. Changing Order or Axes keeps these numbers and turns the entity differently."))
		];

	// ------------------------------------------------------ rotation tab
	TSharedRef<SWidget> RotationTab =
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight()
		[
			FormRow(LOCTEXT("Approach", "Approach:"), ChoiceCombo(ApproachLabels,
				[Draft]() { return UsingEuler(Draft->P) ? 1 : 0; },
				[Draft](int32 Index) { SetApproach(*Draft, Index == 1); }))
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 4, 0, 0)
		[
			MakeInfoLabel(LOCTEXT("ApproachHint",
				"Both describe the same rotation and switching does not move the entity: each opens on the rotation already in effect, expressed its way."))
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 12, 0, 0)
		[
			OnlyWhen(TAttribute<EVisibility>::CreateLambda([Draft]()
				{ return UsingEuler(Draft->P) ? EVisibility::Collapsed : EVisibility::Visible; }), AxisAnglePanel)
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 12, 0, 0)
		[
			OnlyWhen(TAttribute<EVisibility>::CreateLambda([Draft]()
				{ return UsingEuler(Draft->P) ? EVisibility::Visible : EVisibility::Collapsed; }), EulerPanel)
		];

	TArray<FAerotelicTab> Tabs;
	Tabs.Add({ LOCTEXT("TranslationTab", "Translation"), TranslationTab });
	Tabs.Add({ LOCTEXT("RotationTab", "Rotation"), RotationTab });
	Tabs.Add({ LOCTEXT("HelpTab", "Help"), MakeHelpTab(kHelp) });

	// ------------------------------------------------- Apply / Revert
	// The only way the draft reaches the entity. Apply re-reads the
	// placement afterwards: ApplyPlacement stores it as given, so this is
	// a no-op today, but the dialog must show what the entity holds.
	auto IsDirty = [Draft]() { return Draft->bDirty; };
	TSharedRef<SWidget> Footer =
		SNew(SHorizontalBox)
		+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center).Padding(0, 0, 8, 0)
		[
			SNew(STextBlock)
			.AutoWrapText(true)
			.ColorAndOpacity(FSlateColor(FLinearColor(0.6f, 0.6f, 0.6f)))
			.Text_Lambda([IsDirty, Weak]()
			{
				if (!Weak.IsValid()) return LOCTEXT("Gone", "The entity is no longer in the scene.");
				return IsDirty()
					? LOCTEXT("Edited", "Edited here only -- press Apply to move the entity.")
					: LOCTEXT("Clean", "As the entity is placed.");
			})
		]
		+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 6, 0)
		[
			SNew(SButton)
			.Text(LOCTEXT("Revert", "Revert"))
			.ToolTipText(LOCTEXT("RevertTip", "Put the fields back to the placement the entity has."))
			.IsEnabled_Lambda([IsDirty, Weak]() { return IsDirty() && Weak.IsValid(); })
			.OnClicked_Lambda([Draft, Weak]()
			{
				if (Weak.IsValid()) Draft->P = Weak->GetPlacement();
				Draft->bDirty = false;
				return FReply::Handled();
			})
		]
		+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
		[
			SNew(SButton)
			.Text(LOCTEXT("Apply", "Apply"))
			.ToolTipText(LOCTEXT("ApplyTip", "Move the entity to this placement: every boolean over it rebuilds and every lattice over it regenerates."))
			.IsEnabled_Lambda([IsDirty, Weak]() { return IsDirty() && Weak.IsValid(); })
			.OnClicked_Lambda([Draft, Weak]()
			{
				if (!Weak.IsValid()) return FReply::Handled();
				if (Draft->AnyAnchored() && !Draft->AnchorEntity.IsEmpty())
				{
					// Store the anchor on the actor and let the document resolve
					// it (so it round-trips and re-resolves on reload / each pass).
					FAerotelicPlacementAnchor A;
					A.Entity = Draft->AnchorEntity;
					A.Body = Draft->AnchorBody;
					A.U = Draft->U;
					A.V = Draft->V;
					A.Axis[0] = Draft->bAnchor[0];
					A.Axis[1] = Draft->bAnchor[1];
					A.Axis[2] = Draft->bAnchor[2];
					// Apply the typed placement first, so the NON-anchored
					// components (which the user may have just edited, e.g. Y to
					// zero) take; then store the anchor and resolve, which
					// overwrites ONLY the anchored components over that. Without
					// this first apply the resolve reads the actor's old
					// placement for the free axes and the edit is lost.
					Weak->ApplyPlacement(Draft->P);
					if (UAerotelicDocumentSubsystem* DG = UAerotelicDocumentSubsystem::Get())
						{
							// Refuse an anchor that would make a loop: the chosen source is
							// this entity, or is itself built on it.
							AAerotelicEntityActor* Src = nullptr;
							for (const TWeakObjectPtr<AAerotelicEntityActor>& W : DG->GetEntities())
								if (W.IsValid() && W->EntityName == Draft->AnchorEntity) { Src = W.Get(); break; }
							if (Src == Weak.Get() || (Src != nullptr && DG->DependsOn(Src, Weak.Get())))
							{
								AerotelicMessageBox(EAppMsgType::Ok, LOCTEXT("AnchorLoop", "That anchor would make a loop: the chosen source is built on this entity. Pick a different source."), LOCTEXT("AnchorLoopTitle", "Transform"));
								return FReply::Handled();
							}
						}
						Weak->SetPlacementAnchor(TOptional<FAerotelicPlacementAnchor>(A));
					if (UAerotelicDocumentSubsystem* D = UAerotelicDocumentSubsystem::Get())
					{
						FString Err;
						D->ResolveSurfaceAnchor(Weak.Get(), Err);
					}
				}
				else
				{
					// A plain translation: clear any anchor and apply.
					Weak->SetPlacementAnchor(TOptional<FAerotelicPlacementAnchor>());
					Weak->ApplyPlacement(Draft->P);
				}
				Draft->P = Weak->GetPlacement();
				Draft->bDirty = false;
				return FReply::Handled();
			})
		];

	const FVector2D Size(470, 760);
	TSharedRef<SWindow> Window = SNew(SWindow)
		.Title(FText::Format(LOCTEXT("Title", "Transform -- {0}"), FText::FromString(Entity->EntityName)))
		.ClientSize(Size)
		.SupportsMaximize(true)
		[
			SNew(SBorder).Padding(12)
			[
				SNew(SVerticalBox)
				+ SVerticalBox::Slot().FillHeight(1.0f)
				[
					SNew(SAerotelicTabStrip, Tabs)
				]
				+ SVerticalBox::Slot().AutoHeight().Padding(0, 10, 0, 0)
				[
					Footer
				]
			]
		];

	GOpenTransformDialogs.Add(Entity, Window);
	ShowAerotelicDialogWindow(Window, Size);
}

#undef LOCTEXT_NAMESPACE
