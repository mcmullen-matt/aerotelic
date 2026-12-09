#include "AerotelicMainShell.h"
#include "Widgets/MessageBox.h"
#include "AerotelicCommands.h"
#include "AerotelicSceneTree.h"
#include "AerotelicDesignDock.h"
#include "AerotelicSurfaceDialog.h"
#include "AerotelicShadowDialog.h"
#include "AerotelicWelcomeScreen.h"
#include "AerotelicTutorialDialog.h"
#include "AerotelicTitleBar.h"
#include "Branding/AerotelicBranding.h"
#include "Dialogs/AirfoilLibraryDialog.h"
#include "Dialogs/BooleanOperationDialog.h"
#include "Dialogs/ExportDialogs.h"
#include "Dialogs/PotentialFlowDialog.h"
#include "Dialogs/HighOrderPanelDialog.h"
#include "Dialogs/SectionAeroDialog.h"
#include "Dialogs/MassPropertiesDialog.h"
#include "Dialogs/MaterialLibraryDialog.h"
#include "Dialogs/LoadCasesDialog.h"
#include "Dialogs/OptimizationDialog.h"
#include "Dialogs/AgentDialog.h"
#include "Dialogs/StructuralFeaDialog.h"
#include "Dialogs/TacsCheckDialog.h"
#include "Dialogs/DustDialog.h"
#include "Dialogs/ThemeDialog.h"
#include "Branding/AerotelicTheme.h"

#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "EngineUtils.h"

#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SSpacer.h"
#include "Widgets/Layout/SSeparator.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SComboButton.h"
#include "Widgets/Notifications/SProgressBar.h"
#include "Widgets/SBoxPanel.h"
#include "Framework/Commands/UICommandList.h"
#include "Framework/MultiBox/MultiBoxBuilder.h"
#include "Framework/Application/SlateApplication.h"
#include "Styling/CoreStyle.h"
#include "Misc/MessageDialog.h"
#include "HAL/PlatformMisc.h"

#include "Entity/AerotelicDocumentSubsystem.h"
#include "Entity/AerotelicEntityActor.h"
#include "Standalone/AerotelicCameraPawn.h"
#include "Standalone/AerotelicGridGround.h"
#include "Widgets/AerotelicDialogWindow.h"
#include "Widgets/InputSink.h"
#include "Widgets/NavCube.h"
#include "Widgets/PromptDialogs.h"
#include "Widgets/SOverlay.h"

#define LOCTEXT_NAMESPACE "AerotelicMainShell"

namespace
{
	// The ground lattice the game mode spawned (null in the Editor host).
	AAerotelicGridGround* FindGround()
	{
		UWorld* World = (GEngine != nullptr && GEngine->GameViewport != nullptr) ? GEngine->GameViewport->GetWorld() : nullptr;
		if (World == nullptr)
		{
			return nullptr;
		}
		for (TActorIterator<AAerotelicGridGround> It(World); It; ++It)
		{
			return *It;
		}
		return nullptr;
	}

	// Widths of the frame's columns. The Qt window (1600 wide by default)
	// gives the scene tree ~200 px and the design dock column a quarter of
	// the window. Keep kViewToolbarWidth + kSceneTreeWidth in sync with
	// kLeftColumnWidth in Widgets/AerotelicDialogWindow.cpp.
	constexpr float kViewToolbarWidth = 40.0f;
	// 280 (the Qt tree's maximum) rather than ~200: body and mirror rows
	// carry "<entity>-<n>-mirror" names plus a role annotation.
	constexpr float kSceneTreeWidth = 280.0f;
	constexpr float kIconSize = 30.0f;

	// The chrome's colours come from the current theme (themes.py's
	// panel_bg for the bars and panels, win_bg behind them, status_bg).
	FSlateColor PanelBg() { return FSlateColor(AerotelicTheme::Current().PanelBg); }
	FSlateColor BarBg() { return FSlateColor(AerotelicTheme::Current().PanelBg); }
	FSlateColor StatusBg() { return FSlateColor(AerotelicTheme::Current().StatusBg); }
	FSlateColor TextColor() { return FSlateColor(AerotelicTheme::Current().Text); }
	FSlateColor MutedText() { return FSlateColor(AerotelicTheme::Current().TextMuted); }

	FLinearColor Hex(const TCHAR* HexCode)
	{
		return FLinearColor(FColor::FromHex(HexCode));
	}

	FCanExecuteAction Never()
	{
		return FCanExecuteAction::CreateLambda([]() { return false; });
	}

	// A thin vertical grip on the dock column's left edge: dragging it
	// resizes the column (QDockWidget's separator). Dragging left widens.
	class SDockResizeHandle : public SCompoundWidget
	{
	public:
		SLATE_BEGIN_ARGS(SDockResizeHandle) {}
			SLATE_ARGUMENT(float*, Width)
		SLATE_END_ARGS()

		void Construct(const FArguments& InArgs)
		{
			Width = InArgs._Width;
			SetCursor(EMouseCursor::ResizeLeftRight);
			ChildSlot
			[
				SNew(SBox).WidthOverride(6)
				[
					SNew(SBorder)
					.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
					.BorderBackgroundColor_Lambda([this]() { return bDragging || IsHovered() ? FLinearColor(0.23f, 0.48f, 0.84f) : FLinearColor(0.12f, 0.13f, 0.16f); })
				]
			];
		}

		virtual FReply OnMouseButtonDown(const FGeometry& Geo, const FPointerEvent& Event) override
		{
			if (Event.GetEffectingButton() != EKeys::LeftMouseButton) return FReply::Unhandled();
			bDragging = true;
			DragStartX = Event.GetScreenSpacePosition().X;
			DragStartWidth = *Width;
			return FReply::Handled().CaptureMouse(SharedThis(this));
		}
		virtual FReply OnMouseMove(const FGeometry& Geo, const FPointerEvent& Event) override
		{
			if (!bDragging) return FReply::Unhandled();
			*Width = FMath::Clamp(DragStartWidth - (Event.GetScreenSpacePosition().X - DragStartX), 300.0f, 1000.0f);
			return FReply::Handled();
		}
		virtual FReply OnMouseButtonUp(const FGeometry& Geo, const FPointerEvent& Event) override
		{
			if (!bDragging) return FReply::Unhandled();
			bDragging = false;
			return FReply::Handled().ReleaseMouseCapture();
		}

	private:
		float* Width = nullptr;
		bool bDragging = false;
		float DragStartX = 0.f, DragStartWidth = 0.f;
	};
}

UAerotelicDocumentSubsystem* SAerotelicMainShell::GetDocument() const
{
	return UAerotelicDocumentSubsystem::Get();
}

// ------------------------------------------------------------ construction

void SAerotelicMainShell::Construct(const FArguments& InArgs)
{
	StatusText = LOCTEXT("StatusReady", "Ready");
	BindCommands();

	ChildSlot
	[
		// The theme's text colour reaches every label that uses the
		// inherited foreground (the Slate default) through this border.
		SNew(SBorder)
		.BorderImage(FCoreStyle::Get().GetBrush("NoBorder"))
		.Padding(0)
		.Visibility(EVisibility::SelfHitTestInvisible)
		.ForegroundColor_Static(&TextColor)
		[
		SNew(SVerticalBox)
		.Visibility(EVisibility::SelfHitTestInvisible)

		// The frameless window's own title bar (outside the input sink:
		// the OS handles its drags through the window zone).
		+ SVerticalBox::Slot().AutoHeight()
		[
			MakeAerotelicTitleBar()
		]

		// Menu bar + horizontal toolbar.
		+ SVerticalBox::Slot().AutoHeight()
		[
			SNew(SAerotelicInputSink)
			[
				SNew(SBorder)
				.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
				.BorderBackgroundColor_Static(&BarBg)
				.Padding(0)
				[
					SNew(SVerticalBox)
					+ SVerticalBox::Slot().AutoHeight() [ BuildMenuBar() ]
					+ SVerticalBox::Slot().AutoHeight() [ BuildEntityToolbar() ]
				]
			]
		]

		// Body: vertical toolbar | scene tree | 3D view hole | design dock.
		+ SVerticalBox::Slot().FillHeight(1.0f)
		[
			SNew(SHorizontalBox)
			.Visibility(EVisibility::SelfHitTestInvisible)

			+ SHorizontalBox::Slot().AutoWidth()
			[
				SNew(SAerotelicInputSink)
				[
					SNew(SBox).WidthOverride(kViewToolbarWidth)
					[
						SNew(SBorder)
						.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
						.BorderBackgroundColor_Static(&BarBg)
						.Padding(FMargin(4, 6))
						[ BuildViewToolbar() ]
					]
				]
			]

			+ SHorizontalBox::Slot().AutoWidth()
			[
				SNew(SAerotelicInputSink)
				[
					SNew(SBox).WidthOverride(kSceneTreeWidth)
					[
						SNew(SBorder)
						.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
						.BorderBackgroundColor_Static(&PanelBg)
						.Padding(FMargin(2))
						[
							SNew(SAerotelicSceneTree)
							.OnStatus(FOnAerotelicStatus::CreateSP(this, &SAerotelicMainShell::SetStatus))
						]
					]
				]
			]

			+ SHorizontalBox::Slot().FillWidth(1.0f)
			[
				// The 3D view: the hole the viewport shows through, with the
				// navigation cube laid over its top-right corner.
				SNew(SOverlay)
				.Visibility(EVisibility::SelfHitTestInvisible)
				+ SOverlay::Slot()
				[
					SAssignNew(ViewHole, SSpacer)
					.Visibility(EVisibility::HitTestInvisible)
				]
				+ SOverlay::Slot().HAlign(HAlign_Right).VAlign(VAlign_Top).Padding(FMargin(0, 10, 10, 0))
				[
					SNew(SAerotelicNavCube)
					.Visibility_Lambda([this]() { return bNavCubeVisible ? EVisibility::Visible : EVisibility::Collapsed; })
				]
			]

			+ SHorizontalBox::Slot().AutoWidth()
			[
				SNew(SAerotelicInputSink)
				// The column takes no space while the Design tab is torn off
				// into its own window, so the 3D view spans to the right edge.
				// It reappears for the duration of any drag so a tab can be
				// dropped back into it.
				.Visibility_Lambda([]()
				{
					return IsAerotelicDesignTabDocked() || FSlateApplication::Get().IsDragDropping()
						? EVisibility::Visible : EVisibility::Collapsed;
				})
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().AutoWidth()
					[ SNew(SDockResizeHandle).Width(&DockColumnWidth) ]
					+ SHorizontalBox::Slot().AutoWidth()
					[
						SNew(SBox).WidthOverride_Lambda([this]() { return FOptionalSize(DockColumnWidth); })
						[
							SNew(SBorder)
							.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
							.BorderBackgroundColor_Static(&PanelBg)
							.Padding(FMargin(2))
							[
								BuildAerotelicDesignDock(FindAerotelicMainWindow())
							]
						]
					]
				]
			]
		]

		// Status bar.
		+ SVerticalBox::Slot().AutoHeight()
		[
			SNew(SAerotelicInputSink)
			[ BuildStatusBar() ]
		]
		]
	];

#if WITH_EDITOR
	KeyListenerHandle = FSlateApplication::Get().OnApplicationPreInputKeyDownListener().AddSP(this, &SAerotelicMainShell::OnPreKeyDown);
#endif
}

SAerotelicMainShell::~SAerotelicMainShell()
{
#if WITH_EDITOR
	if (FSlateApplication::IsInitialized())
	{
		FSlateApplication::Get().OnApplicationPreInputKeyDownListener().Remove(KeyListenerHandle);
	}
#endif
}

bool SAerotelicMainShell::AlreadyHandledThisFrame(const FKey& Key)
{
	if (LastShortcutKey == Key && LastShortcutFrame == GFrameCounter)
	{
		return true;
	}
	LastShortcutKey = Key;
	LastShortcutFrame = GFrameCounter;
	return false;
}

bool SAerotelicMainShell::ProcessShortcut(const FKey& Key, const FModifierKeysState& Modifiers, bool bRepeat)
{
	if (!Commands.IsValid())
	{
		return false;
	}
	// Swallowed rather than passed on: the other path has already run it.
	if (AlreadyHandledThisFrame(Key))
	{
		return true;
	}
	return Commands->ProcessCommandBindings(Key, Modifiers, bRepeat);
}

bool SAerotelicMainShell::GetViewHoleRect(FVector2D& OutAbsPos, FVector2D& OutAbsSize) const
{
	if (!ViewHole.IsValid())
	{
		return false;
	}
	const FGeometry& G = ViewHole->GetCachedGeometry();
	OutAbsPos = FVector2D(G.GetAbsolutePosition());
	OutAbsSize = FVector2D(G.GetAbsoluteSize());
	return OutAbsSize.X > 1.0 && OutAbsSize.Y > 1.0;
}

void SAerotelicMainShell::SetStatus(const FText& Text)
{
	StatusText = Text;
}

#if WITH_EDITOR
namespace
{
	// Whether a text field currently holds the keyboard.
	bool TextEntryHasKeyboardFocus()
	{
		if (!FSlateApplication::IsInitialized())
		{
			return false;
		}
		for (TSharedPtr<SWidget> W = FSlateApplication::Get().GetKeyboardFocusedWidget(); W.IsValid(); W = W->GetParentWidget())
		{
			const FName Type = W->GetType();
			if (Type == TEXT("SEditableText") || Type == TEXT("SMultiLineEditableText") ||
				Type == TEXT("SEditableTextBox") || Type == TEXT("SMultiLineEditableTextBox") ||
				Type == TEXT("SSearchBox") || Type == TEXT("SSpinBox<double>") || Type == TEXT("SSpinBox<int32>"))
			{
				return true;
			}
		}
		return false;
	}
}

void SAerotelicMainShell::OnPreKeyDown(const FKeyEvent& KeyEvent)
{
	if (!Commands.IsValid())
	{
		return;
	}
	// This listener is handed keys BEFORE the focused widget sees them, so
	// the clipboard chords have to be left alone while a text field is
	// being typed in -- otherwise Ctrl+C in a numeric entry would copy the
	// selected entity instead of the number the user meant. The rest
	// (Ctrl+N, Ctrl+S, Ctrl+O, Ctrl+G) are not keys a text field wants, so
	// they keep working as they always have.
	const bool bClipboardChord = KeyEvent.IsControlDown() && !KeyEvent.IsAltDown() && !KeyEvent.IsShiftDown() &&
		(KeyEvent.GetKey() == EKeys::C || KeyEvent.GetKey() == EKeys::V);
	if (bClipboardChord && TextEntryHasKeyboardFocus())
	{
		return;
	}
	if (AlreadyHandledThisFrame(KeyEvent.GetKey()))
	{
		return;
	}
	Commands->ProcessCommandBindings(KeyEvent);
}
#endif

// ---------------------------------------------------------------- commands

void SAerotelicMainShell::BindCommands()
{
	const FAerotelicCommands& C = FAerotelicCommands::Get();
	Commands = MakeShared<FUICommandList>();

	// File
	Commands->MapAction(C.NewProject, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnNew));
	Commands->MapAction(C.Save, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnSave));
	Commands->MapAction(C.SaveAs, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnSaveAs));
	Commands->MapAction(C.OpenProject, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnOpen));
	Commands->MapAction(C.ExportStep, FExecuteAction::CreateLambda([this]() { ShowAerotelicExportStepDialog([this](const FText& T) { SetStatus(T); }); }));
	Commands->MapAction(C.ExportStl, FExecuteAction::CreateLambda([this]() { ShowAerotelicExportStlDialog([this](const FText& T) { SetStatus(T); }); }));
	Commands->MapAction(C.Export3DPdf, FExecuteAction::CreateLambda([this]() { ShowAerotelicExport3DPdfDialog([this](const FText& T) { SetStatus(T); }); }));
	Commands->MapAction(C.Quit, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnQuit));

	// Edit
	Commands->MapAction(C.CopyEntity, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnCopyEntity),
		FCanExecuteAction::CreateLambda([]()
		{
			// Live whenever something is selected, even when that something
			// cannot be copied: Ctrl+C then saying why beats Ctrl+C doing
			// nothing at all with no word as to the reason.
			UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			return Doc != nullptr && Doc->GetSelectedEntity() != nullptr;
		}));
	Commands->MapAction(C.PasteEntity, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnPasteEntity),
		FCanExecuteAction::CreateLambda([]()
		{
			UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
			return Doc != nullptr && Doc->HasClipboardEntity();
		}));
	Commands->MapAction(C.ColorTheme, FExecuteAction::CreateLambda([]() { ShowAerotelicThemeDialog(); }));

	// Model
	Commands->MapAction(C.Airfoils, FExecuteAction::CreateLambda([]() { OpenAerotelicAirfoilLibrary(); }));
	Commands->MapAction(C.BooleanOperation, FExecuteAction::CreateLambda([this]()
	{
		const FText Result = ShowAerotelicBooleanOperationDialog();
		if (!Result.IsEmpty()) StatusText = Result;
	}));
	Commands->MapAction(C.MaterialLibrary, FExecuteAction::CreateLambda([this]() { ShowAerotelicMaterialLibraryDialog([this](const FText& T) { SetStatus(T); }); }));
	Commands->MapAction(C.LoadCases, FExecuteAction::CreateLambda([this]() { ShowAerotelicLoadCasesDialog([this](const FText& T) { SetStatus(T); }); }));
	Commands->MapAction(C.Optimization, FExecuteAction::CreateLambda([this]() { ShowAerotelicOptimizationDialog([this](const FText& T) { SetStatus(T); }); }));
	Commands->MapAction(C.Agent, FExecuteAction::CreateLambda([this]() { ShowAerotelicAgentDialog([this](const FText& T) { SetStatus(T); }, TEXT("general")); }));

	// Analysis
	Commands->MapAction(C.MassProperties, FExecuteAction::CreateLambda([this]() { ShowAerotelicMassPropertiesDialog([this](const FText& T) { SetStatus(T); }); }));
	Commands->MapAction(C.StructuralFea, FExecuteAction::CreateLambda([this]() { ShowAerotelicStructuralFeaDialog([this](const FText& T) { SetStatus(T); }); }));
	Commands->MapAction(C.StructuralTacs, FExecuteAction::CreateLambda([this]() { ShowAerotelicStructuralFeaDialog([this](const FText& T) { SetStatus(T); }, AerotelicStructuralFea::EBackend::Tacs); }));
	Commands->MapAction(C.TacsCheck, FExecuteAction::CreateLambda([this]() { ShowAerotelicTacsCheckDialog([this](const FText& T) { SetStatus(T); }); }));
	Commands->MapAction(C.PotentialFlow, FExecuteAction::CreateLambda([this]() { ShowAerotelicPotentialFlowDialog([this](const FText& T) { SetStatus(T); }); }));
	Commands->MapAction(C.HighOrderPanel, FExecuteAction::CreateLambda([this]() { ShowAerotelicHighOrderPanelDialog([this](const FText& T) { SetStatus(T); }); }));
	Commands->MapAction(C.DustVpm, FExecuteAction::CreateLambda([this]() { ShowAerotelicDustDialog([this](const FText& T) { SetStatus(T); }); }));
	Commands->MapAction(C.SectionAero, FExecuteAction::CreateLambda([this]() { ShowAerotelicSectionAeroDialog([this](const FText& T) { SetStatus(T); }); }));

	// View
	Commands->MapAction(C.ViewIsometric, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnViewPreset, EAerotelicViewPreset::Isometric));
	Commands->MapAction(C.ViewTop, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnViewPreset, EAerotelicViewPreset::Top));
	Commands->MapAction(C.ViewFront, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnViewPreset, EAerotelicViewPreset::Front));
	Commands->MapAction(C.ViewSide, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnViewPreset, EAerotelicViewPreset::Side));
	Commands->MapAction(C.GroundGrid,
		FExecuteAction::CreateLambda([]() { if (AAerotelicGridGround* G = FindGround()) G->SetActorHiddenInGame(!G->IsHidden()); }),
		FCanExecuteAction::CreateLambda([]() { return FindGround() != nullptr; }),
		FIsActionChecked::CreateLambda([]() { AAerotelicGridGround* G = FindGround(); return G != nullptr && !G->IsHidden(); }));
	Commands->MapAction(C.NavigationCube,
		FExecuteAction::CreateLambda([this]() { bNavCubeVisible = !bNavCubeVisible; }),
		FCanExecuteAction(),
		FIsActionChecked::CreateLambda([this]() { return bNavCubeVisible; }));
	Commands->MapAction(C.ShowIntermediateFeatures, FExecuteAction(), Never(), FIsActionChecked::CreateLambda([]() { return false; }));
	Commands->MapAction(C.SurfaceStyle, FExecuteAction::CreateLambda([]() { OpenAerotelicSurfaceDialog(); }));
	Commands->MapAction(C.ShadowStyle, FExecuteAction::CreateLambda([]() { OpenAerotelicShadowDialog(); }));
	Commands->MapAction(C.Rebuild, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnRebuild));

	// Style / Section dropdowns (occ_viewer.py set_render_style /
	// view_gizmo.py SectionPlane), radio groups ticked from the document.
	auto StyleAction = [this](TSharedPtr<FUICommandInfo> Cmd, EAerotelicRenderStyle Style)
	{
		Commands->MapAction(Cmd,
			FExecuteAction::CreateLambda([Style]() { if (UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get()) Doc->SetRenderStyle(Style); }),
			FCanExecuteAction(),
			FIsActionChecked::CreateLambda([Style]() { UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get(); return Doc != nullptr && Doc->GetRenderStyle() == Style; }));
	};
	StyleAction(C.StyleShaded, EAerotelicRenderStyle::Shaded);
	StyleAction(C.StyleShadedEdges, EAerotelicRenderStyle::ShadedEdges);
	StyleAction(C.StyleWireframe, EAerotelicRenderStyle::Wireframe);
	auto SectionAction = [this](TSharedPtr<FUICommandInfo> Cmd, EAerotelicSectionAxis Axis)
	{
		Commands->MapAction(Cmd,
			FExecuteAction::CreateLambda([Axis]() { if (UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get()) Doc->SetSectionAxis(Axis); }),
			FCanExecuteAction(),
			FIsActionChecked::CreateLambda([Axis]() { UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get(); return Doc != nullptr && Doc->GetSectionPlane().Axis == Axis; }));
	};
	SectionAction(C.SectionNone, EAerotelicSectionAxis::None);
	SectionAction(C.SectionX, EAerotelicSectionAxis::X);
	SectionAction(C.SectionY, EAerotelicSectionAxis::Y);
	SectionAction(C.SectionZ, EAerotelicSectionAxis::Z);
	Commands->MapAction(C.SectionFlip,
		FExecuteAction::CreateLambda([]() { if (UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get()) Doc->SetSectionFlipped(!Doc->GetSectionPlane().bFlipped); }),
		FCanExecuteAction(),
		FIsActionChecked::CreateLambda([]() { UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get(); return Doc != nullptr && Doc->GetSectionPlane().bFlipped; }));

	// Help
	// Forced: Help -> Welcome Screen shows it even when ticked off at
	// start-up (the Qt app's own menu item lost that argument).
	Commands->MapAction(C.WelcomeScreen, FExecuteAction::CreateLambda([]() { ShowAerotelicWelcomeScreen(/*bForce*/ true); }));
	Commands->MapAction(C.TutorialProjects, FExecuteAction::CreateLambda([]() { ShowAerotelicTutorialDialog(); }));
	Commands->MapAction(C.About, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnAbout));

	// Add entity
	Commands->MapAction(C.AddWingTrapezoid, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnAddWing, FString(TEXT("standard"))));
	Commands->MapAction(C.AddWingCranked, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnAddWing, FString(TEXT("double_trap"))));
	Commands->MapAction(C.AddWingNurbs, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnAddWing, FString(TEXT("nurbs"))));
	Commands->MapAction(C.AddFuselage, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnAddFuselage));
	Commands->MapAction(C.AddNacelleRevolved, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnAddNacelle));
	Commands->MapAction(C.AddNacelleLofted, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnAddLoftedNacelle));
	Commands->MapAction(C.AddPropeller, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnAddPropeller));
	Commands->MapAction(C.AddSphere, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnAddPrimitive, FString(TEXT("Sphere"))));
	Commands->MapAction(C.AddBox, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnAddPrimitive, FString(TEXT("Box"))));
	Commands->MapAction(C.AddCylinder, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnAddPrimitive, FString(TEXT("Cylinder"))));
	Commands->MapAction(C.AddRevolution, FExecuteAction::CreateSP(this, &SAerotelicMainShell::OnAddPrimitive, FString(TEXT("Body of Revolution"))));
}

// ---------------------------------------------------------------- menu bar

TSharedRef<SWidget> SAerotelicMainShell::BuildMenuBar()
{
	// Each pull-down builds its own FMenuBuilder with searching off: the
	// Qt menus have no search box, and these are short.
	auto PullDown = [this](void (SAerotelicMainShell::*Fill)(FMenuBuilder&))
	{
		return FOnGetContent::CreateLambda([this, Fill]()
		{
			FMenuBuilder Menu(true, Commands, nullptr, false, &FCoreStyle::Get(), /*bSearchable*/ false);
			(this->*Fill)(Menu);
			return Menu.MakeWidget();
		});
	};

	FMenuBarBuilder Bar(Commands);
	Bar.AddPullDownMenu(LOCTEXT("FileMenu", "File"), LOCTEXT("FileMenuTip", "Project files"), PullDown(&SAerotelicMainShell::FillFileMenu));
	Bar.AddPullDownMenu(LOCTEXT("EditMenu", "Edit"), LOCTEXT("EditMenuTip", "Preferences"), PullDown(&SAerotelicMainShell::FillEditMenu));
	Bar.AddPullDownMenu(LOCTEXT("ModelMenu", "Model"), LOCTEXT("ModelMenuTip", "The model: airfoils, boolean operations, the materials, the project's units and the model scale"), PullDown(&SAerotelicMainShell::FillModelMenu));
	Bar.AddPullDownMenu(LOCTEXT("AnalysisMenu", "Analysis"), LOCTEXT("AnalysisMenuTip", "Flow analysis of the scene's geometry"), PullDown(&SAerotelicMainShell::FillAnalysisMenu));
	Bar.AddPullDownMenu(LOCTEXT("ViewMenu", "View"), LOCTEXT("ViewMenuTip", "3D view"), PullDown(&SAerotelicMainShell::FillViewMenu));
	Bar.AddPullDownMenu(LOCTEXT("HelpMenu", "Help"), LOCTEXT("HelpMenuTip", "Help"), PullDown(&SAerotelicMainShell::FillHelpMenu));
	return Bar.MakeWidget();
}

void SAerotelicMainShell::FillFileMenu(FMenuBuilder& Menu)
{
	const FAerotelicCommands& C = FAerotelicCommands::Get();
	Menu.AddMenuEntry(C.NewProject);
	Menu.AddMenuSeparator();
	Menu.AddMenuEntry(C.Save);
	Menu.AddMenuEntry(C.SaveAs);
	Menu.AddMenuEntry(C.OpenProject);
	Menu.AddMenuSeparator();
	Menu.AddMenuEntry(C.ExportStep);
	Menu.AddMenuEntry(C.ExportStl);
	Menu.AddMenuEntry(C.Export3DPdf);
	Menu.AddMenuSeparator();
	Menu.AddMenuEntry(C.Quit, NAME_None, TAttribute<FText>(), TAttribute<FText>(), FSlateIcon(), NAME_None);
}

void SAerotelicMainShell::FillEditMenu(FMenuBuilder& Menu)
{
	const FAerotelicCommands& C = FAerotelicCommands::Get();
	Menu.AddMenuEntry(C.CopyEntity);
	// Named after what is on the clipboard, so it is plain what will land.
	UAerotelicDocumentSubsystem* Doc = UAerotelicDocumentSubsystem::Get();
	const FString Held = Doc != nullptr ? Doc->GetClipboardEntityName() : FString();
	Menu.AddMenuEntry(C.PasteEntity, NAME_None,
		Held.IsEmpty() ? TAttribute<FText>() : TAttribute<FText>(FText::Format(LOCTEXT("PasteNamed", "Paste Copy of {0}"), FText::FromString(Held))));
	Menu.AddMenuSeparator();
	Menu.AddSubMenu(LOCTEXT("Preferences", "Preferences"), LOCTEXT("PreferencesTip", "Application preferences"),
		FNewMenuDelegate::CreateLambda([](FMenuBuilder& Sub)
		{
			// No search box on a one-entry submenu (the Qt menus have none).
			Sub.SetSearchable(false);
			Sub.AddMenuEntry(FAerotelicCommands::Get().ColorTheme);
		}));
}

void SAerotelicMainShell::FillModelMenu(FMenuBuilder& Menu)
{
	const FAerotelicCommands& C = FAerotelicCommands::Get();
	Menu.AddMenuEntry(C.Airfoils);
	Menu.AddMenuSeparator();
	Menu.AddMenuEntry(C.BooleanOperation);
	Menu.AddMenuSeparator();
	// Model > Material Properties: the library (presets and the user's
	// own) as a sortable table, a tab to define materials, and the
	// citations. A body is given one from its Scene tree row.
	Menu.AddMenuEntry(C.MaterialLibrary);
	Menu.AddMenuSeparator();
	// Model > Load Cases (2026-11-15): the V-n diagram's aero cases and the
	// structural cases the Kratos analysis is run for, saved with the project.
	Menu.AddMenuEntry(C.LoadCases);
	Menu.AddMenuSeparator();
	// Model > Optimization (2026-12-03): the design variables the range
	// optimiser may change, with each one's min/max/baseline, saved as a
	// sidecar JSON the driver reads with --config.
	Menu.AddMenuEntry(C.Optimization);
	// Model > Agent (2026-12-08): the wing author and the diagnostician in a
	// chat window (Dialogs/AgentDialog.h).
	Menu.AddMenuEntry(C.Agent);
	Menu.AddMenuSeparator();
	// Model > Units: length and mass chosen separately, time fixed. A
	// radio per unit, reading the document each time the menu opens.
	Menu.AddSubMenu(LOCTEXT("UnitsMenu", "Units"),
		LOCTEXT("UnitsMenuTip", "What the project's lengths and masses mean. Changing a unit converts nothing: every number already typed keeps its value and means the new unit from then on. Analysis codes are handed SI."),
		FNewMenuDelegate::CreateLambda([this](FMenuBuilder& Sub)
		{
			Sub.SetSearchable(false);
			auto Current = [this]() { UAerotelicDocumentSubsystem* Doc = GetDocument(); return Doc != nullptr ? Doc->GetUnits() : aerotelic::UnitSystem{}; };
			auto LengthEntry = [this, &Sub, Current](const FText& Label, const FText& Tip, aerotelic::LengthUnit Unit)
			{
				Sub.AddMenuEntry(Label, Tip, FSlateIcon(),
					FUIAction(
						FExecuteAction::CreateLambda([this, Current, Unit]() { aerotelic::UnitSystem U = Current(); U.length = Unit; SetUnits(U); }),
						FCanExecuteAction(),
						FIsActionChecked::CreateLambda([Current, Unit]() { return Current().length == Unit; })),
					NAME_None, EUserInterfaceActionType::RadioButton);
			};
			auto MassEntry = [this, &Sub, Current](const FText& Label, const FText& Tip, aerotelic::MassUnit Unit)
			{
				Sub.AddMenuEntry(Label, Tip, FSlateIcon(),
					FUIAction(
						FExecuteAction::CreateLambda([this, Current, Unit]() { aerotelic::UnitSystem U = Current(); U.mass = Unit; SetUnits(U); }),
						FCanExecuteAction(),
						FIsActionChecked::CreateLambda([Current, Unit]() { return Current().mass == Unit; })),
					NAME_None, EUserInterfaceActionType::RadioButton);
			};
			Sub.BeginSection("Length", LOCTEXT("LengthSection", "Length"));
			LengthEntry(LOCTEXT("Metres", "Metres (m)"), LOCTEXT("MetresTip", "Every length in the project is in metres (the default)"), aerotelic::LengthUnit::Metre);
			LengthEntry(LOCTEXT("Millimetres", "Millimetres (mm)"), LOCTEXT("MillimetresTip", "Every length in the project is in millimetres"), aerotelic::LengthUnit::Millimetre);
			LengthEntry(LOCTEXT("Feet", "Feet (ft)"), LOCTEXT("FeetTip", "Every length in the project is in feet"), aerotelic::LengthUnit::Foot);
			Sub.EndSection();
			Sub.BeginSection("Mass", LOCTEXT("MassSection", "Mass"));
			MassEntry(LOCTEXT("Kilograms", "Kilograms (kg)"), LOCTEXT("KilogramsTip", "Every mass and density in the project is in kilograms (the default)"), aerotelic::MassUnit::Kilogram);
			MassEntry(LOCTEXT("Pounds", "Pounds, mass (lbm)"), LOCTEXT("PoundsTip", "Every mass and density in the project is in pounds-mass: densities in lbm/ft^3 (or per the length unit). The analysis codes are handed kilograms, so no slugs are ever needed."), aerotelic::MassUnit::PoundMass);
			Sub.EndSection();
			auto StressEntry = [this, &Sub, Current](const FText& Label, const FText& Tip, aerotelic::StressUnit Unit)
			{
				Sub.AddMenuEntry(Label, Tip, FSlateIcon(),
					FUIAction(
						FExecuteAction::CreateLambda([this, Current, Unit]() { aerotelic::UnitSystem U = Current(); U.stress = Unit; SetUnits(U); }),
						FCanExecuteAction(),
						FIsActionChecked::CreateLambda([Current, Unit]() { return Current().stress == Unit; })),
					NAME_None, EUserInterfaceActionType::RadioButton);
			};
			Sub.BeginSection("Stress", LOCTEXT("StressSection", "Stress (Young's modulus, allowables, results)"));
			StressEntry(LOCTEXT("Pascals", "Pascals (Pa)"), LOCTEXT("PascalsTip", "Stresses and moduli in pascals (the default)"), aerotelic::StressUnit::Pascal);
			StressEntry(LOCTEXT("Megapascals", "Megapascals (MPa)"), LOCTEXT("MegapascalsTip", "Stresses and moduli in megapascals"), aerotelic::StressUnit::Megapascal);
			StressEntry(LOCTEXT("Psi", "Pounds per square inch (psi)"), LOCTEXT("PsiTip", "Stresses and moduli in psi. A force per area is its own unit, not derivable from the length and mass: lbm/(ft s^2) would be poundals per square foot, which no materials table lists"), aerotelic::StressUnit::Psi);
			StressEntry(LOCTEXT("Ksi", "Thousands of psi (ksi)"), LOCTEXT("KsiTip", "Stresses and moduli in ksi"), aerotelic::StressUnit::Ksi);
			Sub.EndSection();
			Sub.BeginSection("Time", LOCTEXT("TimeSection", "Time"));
			Sub.AddMenuEntry(LOCTEXT("Seconds", "Seconds (s) -- fixed"),
				LOCTEXT("SecondsTip", "Time is always in seconds: speeds are per second, time steps are seconds. A rotational speed given in rev/min is its own unit and is converted where it is used."),
				FSlateIcon(), FUIAction(FExecuteAction(), FCanExecuteAction::CreateLambda([]() { return false; })));
			Sub.EndSection();
		}));
	// Model > Scale: the model scale the vehicle is built at. The
	// parameterisations are always the full-scale aircraft; a replica is
	// built from them at this fraction of the size. A radio per common
	// model scale, reading the document each time the menu opens, and a
	// prompt for any other number.
	Menu.AddSubMenu(LOCTEXT("ScaleMenu", "Scale"),
		LOCTEXT("ScaleMenuTip", "The model scale: the size the vehicle is built at as a fraction of the size it is drawn at. The parameterisations stay the full-scale aircraft; the scene, the booleans, the lattices, every export and every analysis are the replica. Material properties (skin thickness) and lattice parameters are not scaled -- they are what the replica is built from -- so the stresses the FEA reports and every flow quantity with a length scale are the replica's."),
		FNewMenuDelegate::CreateLambda([this](FMenuBuilder& Sub)
		{
			Sub.SetSearchable(false);
			auto Current = [this]() { UAerotelicDocumentSubsystem* Doc = GetDocument(); return Doc != nullptr ? Doc->GetModelScale() : 1.0; };
			auto IsCurrent = [Current](double Scale) { return FMath::IsNearlyEqual(Current(), Scale, 1e-9 * Scale); };
			auto Entry = [this, &Sub, IsCurrent](const FText& Label, const FText& Tip, double Scale)
			{
				Sub.AddMenuEntry(Label, Tip, FSlateIcon(),
					FUIAction(
						FExecuteAction::CreateLambda([this, Scale]() { SetModelScale(Scale); }),
						FCanExecuteAction(),
						FIsActionChecked::CreateLambda([IsCurrent, Scale]() { return IsCurrent(Scale); })),
					NAME_None, EUserInterfaceActionType::RadioButton);
			};
			Sub.BeginSection("FullSize", LOCTEXT("FullSizeSection", "Model scale"));
			Entry(LOCTEXT("ScaleFull", "Full size (1:1)"), LOCTEXT("ScaleFullTip", "The vehicle built at the size it is drawn"), 1.0);
			Sub.EndSection();
			Sub.BeginSection("Replicas", LOCTEXT("ReplicasSection", "Replica"));
			const int32 Denominators[] = { 2, 3, 4, 5, 6, 8, 10, 12, 16, 20, 24, 32, 48, 72 };
			for (int32 D : Denominators)
			{
				Entry(FText::FromString(FString::Printf(TEXT("1:%d"), D)),
					FText::FromString(FString::Printf(TEXT("A 1:%d replica: every length %s of the full-scale vehicle's"), D, D == 2 ? TEXT("half") : *FString::Printf(TEXT("one %s"), D == 3 ? TEXT("third") : D == 4 ? TEXT("quarter") : *FString::Printf(TEXT("%dth"), D)))),
					1.0 / D);
			}
			Sub.EndSection();
			Sub.BeginSection("CustomScale", LOCTEXT("CustomScaleSection", "Any other"));
			const bool bCustom = ![Current, IsCurrent]() { if (IsCurrent(1.0)) return true; for (int32 D : { 2, 3, 4, 5, 6, 8, 10, 12, 16, 20, 24, 32, 48, 72 }) if (IsCurrent(1.0 / D)) return true; return false; }();
			Sub.AddMenuEntry(
				bCustom ? FText::Format(LOCTEXT("ScaleCustomCurrent", "Custom ({0})..."), FText::FromString(DescribeModelScale(Current()))) : LOCTEXT("ScaleCustom", "Custom..."),
				LOCTEXT("ScaleCustomTip", "Type the model scale as a fraction of full size: 0.25 for a 1:4 replica, 0.0139 for 1:72, 2 for a double-size model"),
				FSlateIcon(),
				FUIAction(
					FExecuteAction::CreateLambda([this]() { OnCustomModelScale(); }),
					FCanExecuteAction(),
					FIsActionChecked::CreateLambda([bCustom]() { return bCustom; })),
				NAME_None, EUserInterfaceActionType::RadioButton);
			Sub.EndSection();
		}));
}

FString SAerotelicMainShell::DescribeModelScale(double Scale)
{
	if (FMath::IsNearlyEqual(Scale, 1.0, 1e-9))
	{
		return FString();
	}
	if (Scale < 1.0)
	{
		const double Inverse = 1.0 / Scale;
		if (FMath::IsNearlyEqual(Inverse, FMath::RoundToDouble(Inverse), 1e-6 * Inverse))
		{
			return FString::Printf(TEXT("1:%d"), FMath::RoundToInt(Inverse));
		}
		return FString::Printf(TEXT("1:%.4g"), Inverse);
	}
	return FString::Printf(TEXT("x %.4g"), Scale);
}

void SAerotelicMainShell::OnCustomModelScale()
{
	UAerotelicDocumentSubsystem* Doc = GetDocument();
	const TOptional<double> Scale = PromptForDouble(
		LOCTEXT("ScaleTitle", "Model Scale"),
		LOCTEXT("ScaleLabel", "Build the vehicle at this fraction of full size"),
		Doc != nullptr ? Doc->GetModelScale() : 1.0, 1e-6, 1e6, 0.05);
	if (Scale.IsSet())
	{
		SetModelScale(Scale.GetValue());
	}
}

void SAerotelicMainShell::SetModelScale(double Scale)
{
	UAerotelicDocumentSubsystem* Doc = GetDocument();
	if (Doc == nullptr)
	{
		return;
	}
	if (!Doc->SetModelScale(Scale))
	{
		AerotelicMessageBox(EAppMsgType::Ok,
			LOCTEXT("ScaleRefused", "The model scale must be a positive number: 1 for full size, 0.25 for a 1:4 replica."),
			LOCTEXT("ScaleTitle", "Model Scale"));
		return;
	}
	// The vehicle is a different size: the view that framed it does not
	// any more.
	if (AAerotelicCameraPawn* Camera = AAerotelicCameraPawn::FindInGameWorld())
	{
		Camera->FrameAll();
	}
	const FString Described = DescribeModelScale(Scale);
	SetStatus(Described.IsEmpty()
		? LOCTEXT("ScaleFullSet", "Model scale: full size. The vehicle is built at the size it is drawn.")
		: FText::Format(LOCTEXT("ScaleSet", "Model scale {0}: the vehicle is built at {1} of the size it is drawn. The parameterisations are unchanged; booleans rebuild and lattices regenerate over the replica. Skin thicknesses and lattice parameters are as typed."),
			FText::FromString(Described), FText::AsNumber(Scale)));
}

FText SAerotelicMainShell::GetUnitsText() const
{
	UAerotelicDocumentSubsystem* Doc = GetDocument();
	const aerotelic::UnitSystem Units = Doc != nullptr ? Doc->GetUnits() : aerotelic::UnitSystem{};
	FString Text = UTF8_TO_TCHAR(Units.Describe().c_str());
	// "..., 1:4 scale" when the vehicle is not built full size.
	const FString Scale = DescribeModelScale(Doc != nullptr ? Doc->GetModelScale() : 1.0);
	if (!Scale.IsEmpty())
	{
		Text += FString::Printf(TEXT(", %s scale"), *Scale);
	}
	return FText::FromString(Text);
}

void SAerotelicMainShell::SetUnits(const aerotelic::UnitSystem& Units)
{
	UAerotelicDocumentSubsystem* Doc = GetDocument();
	if (Doc == nullptr || Doc->GetUnits() == Units)
	{
		return;
	}
	Doc->SetUnits(Units);
	const FText Described = FText::FromString(UTF8_TO_TCHAR(Units.Describe().c_str()));
	SetStatus(FText::Format(LOCTEXT("UnitsSet", "Project units: {0}. Nothing was converted -- every number keeps its value and means these units from now on."), Described));
	// Said once, out loud, when there is something in the scene to be
	// re-read: a wing 12 long is now 12 feet, and its density 2700 is now
	// 2700 pounds per cubic foot.
	if (Doc->GetEntities().Num() > 0)
	{
		AerotelicMessageBox(EAppMsgType::Ok,
			FText::Format(LOCTEXT("UnitsChanged",
				"The project's units are now {0}.\n\nNothing was converted: every number already typed -- every length, mass, pressure and stress -- keeps its value and is read in these units from now on. Materials are the exception: a material is SI underneath and is only displayed in these units, so a preset's figures stay right. Everything handed to an analysis code or written to a STEP file is converted to SI."),
				Described),
			LOCTEXT("UnitsTitle", "Units"));
	}
}

void SAerotelicMainShell::FillAnalysisMenu(FMenuBuilder& Menu)
{
	Menu.AddMenuEntry(FAerotelicCommands::Get().MassProperties);
	Menu.AddMenuEntry(FAerotelicCommands::Get().StructuralFea);
	// Analysis > TACS (FEA) (2026-11-17): the second structural solver, in
	// a submenu of its own -- the analysis (the shared dialog on the TACS
	// backend) and the installation check. The Kratos entry above stays as
	// it is.
	Menu.AddSubMenu(LOCTEXT("TacsMenu", "TACS (FEA)"),
		LOCTEXT("TacsMenuTip", "The structural analysis on TACS, the Toolkit for the Analysis of Composite Structures: the same load cases and model as the Kratos solver, a different shell element, and the adjoint's gradients. Runs inside the Windows Subsystem for Linux."),
		FNewMenuDelegate::CreateLambda([](FMenuBuilder& Sub)
		{
			Sub.SetSearchable(false);
			Sub.AddMenuEntry(FAerotelicCommands::Get().StructuralTacs);
			Sub.AddMenuEntry(FAerotelicCommands::Get().TacsCheck);
		}));
	Menu.AddMenuEntry(FAerotelicCommands::Get().PotentialFlow);
	Menu.AddMenuEntry(FAerotelicCommands::Get().HighOrderPanel);
	Menu.AddMenuEntry(FAerotelicCommands::Get().DustVpm);
	Menu.AddMenuSeparator();
	Menu.AddMenuEntry(FAerotelicCommands::Get().SectionAero);
}

void SAerotelicMainShell::FillViewMenu(FMenuBuilder& Menu)
{
	const FAerotelicCommands& C = FAerotelicCommands::Get();
	Menu.AddMenuEntry(C.ViewIsometric);
	Menu.AddMenuEntry(C.ViewTop);
	Menu.AddMenuEntry(C.ViewFront);
	Menu.AddMenuEntry(C.ViewSide);
	Menu.AddMenuSeparator();
	Menu.AddMenuEntry(C.GroundGrid);
	Menu.AddMenuEntry(C.NavigationCube);
	Menu.AddMenuSeparator();
	Menu.AddMenuEntry(C.ShowIntermediateFeatures);
	Menu.AddMenuSeparator();
	Menu.AddMenuEntry(C.SurfaceStyle);
	Menu.AddMenuEntry(C.ShadowStyle);
	Menu.AddMenuSeparator();
	Menu.AddMenuEntry(C.Rebuild);
}

void SAerotelicMainShell::FillHelpMenu(FMenuBuilder& Menu)
{
	const FAerotelicCommands& C = FAerotelicCommands::Get();
	Menu.AddMenuEntry(C.WelcomeScreen);
	Menu.AddMenuEntry(C.TutorialProjects);
	Menu.AddMenuSeparator();
	Menu.AddMenuEntry(C.About);
}

// ---------------------------------------------------------------- toolbars

TSharedRef<SWidget> SAerotelicMainShell::MakeIcon(const TCHAR* Abbrev, const TCHAR* FgHex, const TCHAR* BgHex, const TCHAR* BorderHex)
{
	return SNew(SBox).WidthOverride(kIconSize).HeightOverride(kIconSize)
	[
		SNew(SBorder)
		.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
		.BorderBackgroundColor(Hex(BorderHex))
		.Padding(FMargin(1))
		[
			SNew(SBorder)
			.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
			.BorderBackgroundColor(Hex(BgHex))
			.HAlign(HAlign_Center).VAlign(VAlign_Center)
			.Padding(0)
			[
				SNew(STextBlock)
				.Text(FText::FromString(Abbrev))
				.Font(FCoreStyle::GetDefaultFontStyle("Bold", 8))
				.ColorAndOpacity(FSlateColor(Hex(FgHex)))
			]
		]
	];
}

TSharedRef<SWidget> SAerotelicMainShell::MakeIconButton(TSharedPtr<FUICommandInfo> Command, const TCHAR* Abbrev,
	const TCHAR* FgHex, const TCHAR* BgHex, const TCHAR* BorderHex)
{
	TSharedRef<const FUICommandInfo> Cmd = Command.ToSharedRef();
	TSharedPtr<FUICommandList> List = Commands;
	return SNew(SButton)
		.ButtonStyle(FCoreStyle::Get(), "NoBorder")
		.ContentPadding(FMargin(2))
		.ToolTipText(Command->GetDescription())
		.IsEnabled_Lambda([List, Cmd]() { return List->CanExecuteAction(Cmd); })
		.OnClicked_Lambda([List, Cmd]() { List->TryExecuteAction(Cmd); return FReply::Handled(); })
		[
			MakeIcon(Abbrev, FgHex, BgHex, BorderHex)
		];
}

TSharedRef<SWidget> SAerotelicMainShell::MakeGroupLabel(const TCHAR* Text, const TCHAR* ColorHex)
{
	return SNew(SBox).VAlign(VAlign_Center).Padding(FMargin(8, 0, 6, 0))
	[
		SNew(STextBlock)
		.Text(FText::FromString(Text))
		.Font(FCoreStyle::GetDefaultFontStyle("Bold", 7))
		.ColorAndOpacity(FSlateColor(Hex(ColorHex)))
	];
}

TSharedRef<SWidget> SAerotelicMainShell::BuildEntityToolbar()
{
	const FAerotelicCommands& C = FAerotelicCommands::Get();
	auto Sep = []() { return SNew(SBox).WidthOverride(1).Padding(FMargin(4, 4)) [ SNew(SBorder).BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush")).BorderBackgroundColor(Hex(TEXT("#30363d"))) ]; };

	return SNew(SHorizontalBox)
		+ SHorizontalBox::Slot().AutoWidth() [ MakeGroupLabel(TEXT("WING"), TEXT("#4a90d9")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeIconButton(C.AddWingTrapezoid, TEXT("TRAP"), TEXT("#7cc0ff"), TEXT("#0d1a2a"), TEXT("#4a7aa0")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeIconButton(C.AddWingCranked, TEXT("2TRP"), TEXT("#40d8d8"), TEXT("#001a1a"), TEXT("#208888")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeIconButton(C.AddWingNurbs, TEXT("NRB"), TEXT("#c080ff"), TEXT("#100820"), TEXT("#7040b0")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ Sep() ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeGroupLabel(TEXT("FUSELAGE"), TEXT("#50a050")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeIconButton(C.AddFuselage, TEXT("CON"), TEXT("#90d878"), TEXT("#071a07"), TEXT("#407030")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ Sep() ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeGroupLabel(TEXT("NACELLE"), TEXT("#c89a48")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeIconButton(C.AddNacelleRevolved, TEXT("NAC"), TEXT("#f0c878"), TEXT("#1a1206"), TEXT("#8a6428")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeIconButton(C.AddNacelleLofted, TEXT("LFT"), TEXT("#f0a0b8"), TEXT("#1a0610"), TEXT("#8a2848")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ Sep() ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeGroupLabel(TEXT("PROPELLER"), TEXT("#a8b0c0")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeIconButton(C.AddPropeller, TEXT("PRP"), TEXT("#dde4f0"), TEXT("#10141c"), TEXT("#6a7488")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ Sep() ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeGroupLabel(TEXT("PRIMITIVE"), TEXT("#c8b848")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeIconButton(C.AddSphere, TEXT("SPH"), TEXT("#f0e088"), TEXT("#1a1806"), TEXT("#8a7c28")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeIconButton(C.AddBox, TEXT("BOX"), TEXT("#f0e088"), TEXT("#1a1806"), TEXT("#8a7c28")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeIconButton(C.AddCylinder, TEXT("CYL"), TEXT("#f0e088"), TEXT("#1a1806"), TEXT("#8a7c28")) ]
		+ SHorizontalBox::Slot().AutoWidth() [ MakeIconButton(C.AddRevolution, TEXT("REV"), TEXT("#f0e088"), TEXT("#1a1806"), TEXT("#8a7c28")) ];
}

TSharedRef<SWidget> SAerotelicMainShell::MakeDropdown(const TCHAR* Abbrev, const FText& ToolTip, TSharedRef<SWidget> (SAerotelicMainShell::*MakeMenu)())
{
	return SNew(SComboButton)
		.ButtonStyle(FCoreStyle::Get(), "NoBorder")
		.ContentPadding(FMargin(0))
		.HasDownArrow(false)
		.ToolTipText(ToolTip)
		.OnGetMenuContent(FOnGetContent::CreateSP(this, MakeMenu))
		.ButtonContent()
		[
			MakeIcon(Abbrev, TEXT("#c8ccd4"), TEXT("#14161a"), TEXT("#30363d"))
		];
}

TSharedRef<SWidget> SAerotelicMainShell::MakeStyleMenu()
{
	const FAerotelicCommands& C = FAerotelicCommands::Get();
	FMenuBuilder Menu(true, Commands, nullptr, false, &FCoreStyle::Get(), false);
	Menu.AddMenuEntry(C.StyleShaded);
	Menu.AddMenuEntry(C.StyleShadedEdges);
	Menu.AddMenuEntry(C.StyleWireframe);
	return Menu.MakeWidget();
}

TSharedRef<SWidget> SAerotelicMainShell::MakeOrientationMenu()
{
	const FAerotelicCommands& C = FAerotelicCommands::Get();
	FMenuBuilder Menu(true, Commands, nullptr, false, &FCoreStyle::Get(), false);
	Menu.AddMenuEntry(C.ViewTop);
	Menu.AddMenuEntry(C.ViewSide);
	Menu.AddMenuEntry(C.ViewFront);
	Menu.AddMenuEntry(C.ViewIsometric);
	return Menu.MakeWidget();
}

TSharedRef<SWidget> SAerotelicMainShell::MakeSectionMenu()
{
	const FAerotelicCommands& C = FAerotelicCommands::Get();
	FMenuBuilder Menu(true, Commands, nullptr, false, &FCoreStyle::Get(), false);
	Menu.AddMenuEntry(C.SectionNone);
	Menu.AddMenuEntry(C.SectionX);
	Menu.AddMenuEntry(C.SectionY);
	Menu.AddMenuEntry(C.SectionZ);
	Menu.AddMenuSeparator();
	Menu.AddMenuEntry(C.SectionFlip);
	return Menu.MakeWidget();
}

TSharedRef<SWidget> SAerotelicMainShell::BuildViewToolbar()
{
	const FAerotelicCommands& C = FAerotelicCommands::Get();
	return SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
		[ MakeDropdown(TEXT("STY"), LOCTEXT("StyleTip", "Style: how the bodies are drawn"), &SAerotelicMainShell::MakeStyleMenu) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
		[ MakeDropdown(TEXT("ORI"), LOCTEXT("OrientationTip", "Orientation: look from a preset direction"), &SAerotelicMainShell::MakeOrientationMenu) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
		[ MakeDropdown(TEXT("SEC"), LOCTEXT("SectionTip", "Section: cut the bodies with a plane"), &SAerotelicMainShell::MakeSectionMenu) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 6)
		[ SNew(SSeparator) ]
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
		[ MakeIconButton(C.Rebuild, TEXT("RBLD"), TEXT("#ffd080"), TEXT("#1a1406"), TEXT("#8a6c28")) ];
}

TSharedRef<SWidget> SAerotelicMainShell::BuildStatusBar()
{
	return SNew(SBorder)
		.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
		.BorderBackgroundColor_Static(&StatusBg)
		.Padding(FMargin(8, 3))
		[
			SNew(SHorizontalBox)
			// The rebuild bar sits directly under the scene tree: past the
			// view toolbar's column (less this border's own padding) and as
			// wide as the tree. Full while nothing is waiting; after an
			// Apply it drops to the share of the queued parameterisations
			// rebuilt so far and fills back as the document's queue drains,
			// one per frame (UAerotelicDocumentSubsystem::GetRebuildProgress).
			// A count, not a timing: every parameterisation is one step.
			+ SHorizontalBox::Slot().AutoWidth()
			[
				SNew(SBox).WidthOverride(kViewToolbarWidth - 8.0f)
			]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 16, 0)
			[
				SNew(SBox).WidthOverride(kSceneTreeWidth).HeightOverride(8)
				.ToolTipText(LOCTEXT("RebuildBarTip", "Parameterisations rebuilt since the last Apply: the entity applied, then every boolean and lattice over it, one per frame. Full when nothing is waiting."))
				[
					SNew(SProgressBar)
					.Percent_Lambda([this]()
					{
						UAerotelicDocumentSubsystem* Doc = GetDocument();
						return TOptional<float>(Doc != nullptr ? Doc->GetRebuildProgress() : 1.0f);
					})
					.FillColorAndOpacity_Lambda([]() { return FSlateColor(AerotelicTheme::Current().Accent); })
				]
			]
			+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center)
			[
				SNew(STextBlock).Text(this, &SAerotelicMainShell::GetStatusText)
			]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 16, 0)
			[
				SNew(STextBlock)
				.Text(this, &SAerotelicMainShell::GetUnitsText)
				.ToolTipText(LOCTEXT("UnitsReadoutTip", "The project's units: length, mass, time, stress (Model > Units); and the model scale when the vehicle is not built full size (Model > Scale)"))
				.ColorAndOpacity_Static(&MutedText)
			]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
			[
				SNew(STextBlock)
				.Text(this, &SAerotelicMainShell::GetProjectPathText)
				.ColorAndOpacity_Static(&MutedText)
			]
		];
}

FText SAerotelicMainShell::GetProjectPathText() const
{
	UAerotelicDocumentSubsystem* Doc = GetDocument();
	if (Doc != nullptr && Doc->HasCurrentPath())
	{
		return FText::FromString(Doc->GetCurrentPath());
	}
	return LOCTEXT("Untitled", "(untitled project)");
}

// ----------------------------------------------------------------- actions

void SAerotelicMainShell::OnNew()
{
	if (UAerotelicDocumentSubsystem* Doc = GetDocument())
	{
		if (Doc->NewProject())
		{
			StatusText = LOCTEXT("StatusNew", "New project -- empty scene");
		}
	}
}

void SAerotelicMainShell::OnOpen()
{
	if (UAerotelicDocumentSubsystem* Doc = GetDocument())
	{
		if (Doc->OpenProjectWithDialog())
		{
			StatusText = FText::Format(LOCTEXT("StatusOpened", "Opened {0}"), FText::FromString(Doc->GetCurrentPath()));
		}
	}
}

void SAerotelicMainShell::OnSave()
{
	if (UAerotelicDocumentSubsystem* Doc = GetDocument())
	{
		if (Doc->SaveProject())
		{
			StatusText = FText::Format(LOCTEXT("StatusSaved", "Saved {0}"), FText::FromString(Doc->GetCurrentPath()));
		}
	}
}

void SAerotelicMainShell::OnSaveAs()
{
	if (UAerotelicDocumentSubsystem* Doc = GetDocument())
	{
		if (Doc->SaveProjectAsWithDialog())
		{
			StatusText = FText::Format(LOCTEXT("StatusSaved", "Saved {0}"), FText::FromString(Doc->GetCurrentPath()));
		}
	}
}

void SAerotelicMainShell::OnQuit()
{
	FPlatformMisc::RequestExit(false);
}

void SAerotelicMainShell::OnAbout()
{
	// The same identity and legal text as the welcome screen (branding.py's
	// about_html), so the two cannot drift apart.
	AerotelicMessageBox(EAppMsgType::Ok, FText::FromString(AerotelicBranding::AboutText()),
		FText::FromString(FString::Printf(TEXT("About %s"), AerotelicBranding::Product)));
}

void SAerotelicMainShell::OnRebuild()
{
	if (AAerotelicCameraPawn::RebuildSelectedEntity())
	{
		AAerotelicEntityActor* Entity = GetDocument() ? GetDocument()->GetSelectedEntity() : nullptr;
		StatusText = FText::Format(LOCTEXT("StatusRebuilt", "Rebuilt {0}"), FText::FromString(Entity ? Entity->EntityName : FString()));
	}
	else
	{
		StatusText = LOCTEXT("StatusNoSelection", "Select an entity first (click it in the view or in the Scene tree).");
	}
}

void SAerotelicMainShell::OnViewPreset(EAerotelicViewPreset Preset)
{
	if (AAerotelicCameraPawn* Camera = AAerotelicCameraPawn::FindInGameWorld())
	{
		Camera->SetPresetView(Preset);
	}
}

void SAerotelicMainShell::AfterAdd(AAerotelicEntityActor* Entity)
{
	if (Entity == nullptr)
	{
		return;
	}
	StatusText = FText::Format(LOCTEXT("StatusAdded", "Added {0}"), FText::FromString(Entity->EntityName));
	// Select the new entity and show its design panel, as "Add Wing" opens
	// the planform dock in the Qt version.
	SAerotelicSceneTree::EditEntity(Entity);
}

void SAerotelicMainShell::OnAddWing(FString PlanformMode)
{
	if (UAerotelicDocumentSubsystem* Doc = GetDocument()) AfterAdd(Doc->AddWing(PlanformMode));
}

void SAerotelicMainShell::OnAddFuselage()
{
	if (UAerotelicDocumentSubsystem* Doc = GetDocument()) AfterAdd(Doc->AddFuselage());
}

void SAerotelicMainShell::OnAddNacelle()
{
	if (UAerotelicDocumentSubsystem* Doc = GetDocument()) AfterAdd(Doc->AddNacelle());
}

void SAerotelicMainShell::OnAddLoftedNacelle()
{
	if (UAerotelicDocumentSubsystem* Doc = GetDocument()) AfterAdd(Doc->AddLoftedNacelle());
}

void SAerotelicMainShell::OnAddPropeller()
{
	if (UAerotelicDocumentSubsystem* Doc = GetDocument()) AfterAdd(Doc->AddPropeller());
}

void SAerotelicMainShell::OnAddPrimitive(FString Shape)
{
	if (UAerotelicDocumentSubsystem* Doc = GetDocument()) AfterAdd(Doc->AddPrimitive(Shape));
}

void SAerotelicMainShell::OnCopyEntity()
{
	UAerotelicDocumentSubsystem* Doc = GetDocument();
	if (Doc == nullptr)
	{
		return;
	}
	AAerotelicEntityActor* Selected = Doc->GetSelectedEntity();
	if (Selected == nullptr)
	{
		SetStatus(LOCTEXT("CopyNothing", "Select an entity in the scene tree to copy."));
		return;
	}
	// Said rather than silently ignored: the command stays enabled for
	// these so the reason reaches the user.
	if (!UAerotelicDocumentSubsystem::CanCopyEntity(Selected))
	{
		SetStatus(FText::Format(LOCTEXT("CopyDerived", "{0} cannot be copied: a boolean result is a solid built from other entities, not a parameterisation of its own. Copy the entities it is built from instead."),
			FText::FromString(Selected->EntityName)));
		return;
	}
	if (!Doc->CopyEntityToClipboard(Selected))
	{
		SetStatus(FText::Format(LOCTEXT("CopyFailed", "Could not copy {0}."), FText::FromString(Selected->EntityName)));
		return;
	}
	SetStatus(FText::Format(LOCTEXT("Copied", "Copied {0} -- Edit > Paste (Ctrl+V) adds an independent copy"), FText::FromString(Selected->EntityName)));
}

void SAerotelicMainShell::OnPasteEntity()
{
	UAerotelicDocumentSubsystem* Doc = GetDocument();
	if (Doc == nullptr)
	{
		return;
	}
	const FString Source = Doc->GetClipboardEntityName();
	FString Error;
	AAerotelicEntityActor* Pasted = Doc->PasteEntity(Error);
	if (Pasted == nullptr)
	{
		SetStatus(FText::FromString(Error));
		return;
	}
	// Opens the copy's own design panel, as adding an entity does: the
	// point of a copy is to go on and edit or move it.
	SAerotelicSceneTree::EditEntity(Pasted);
	SetStatus(FText::Format(LOCTEXT("Pasted", "Pasted {0} as {1}, where the original sits -- Transform moves it"),
		FText::FromString(Source), FText::FromString(Pasted->EntityName)));
}

#undef LOCTEXT_NAMESPACE
