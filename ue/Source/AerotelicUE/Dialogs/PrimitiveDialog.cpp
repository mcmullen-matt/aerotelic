#include "PrimitiveDialog.h"

#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Input/SComboBox.h"

#include "Entity/AerotelicEntityActor.h"
#include "Widgets/NumericEntry.h"
#include "Widgets/TabStrip.h"
#include "Widgets/CurveEditor.h"
#include "Widgets/CurveTabControls.h"
#include "EntityDesignContent.h"
#include "MeshTab.h"

#include "aerotelic/primitive_model.hpp"

#define LOCTEXT_NAMESPACE "PrimitiveDialog"

using aerotelic::PrimitiveModel;
using aerotelic::PrimitiveShape;

namespace
{
	const FText kHelp = LOCTEXT("Help",
		"WHAT A PRIMITIVE IS FOR\n"
		"A canonical solid — a sphere, a box, a cylinder or a body of revolution — sized by a few numbers (the body of revolution by a profile curve as well), for marking reserved interior regions (payload bays, equipment volumes), simple fairings, tanks and pods. "
		"It has no aerodynamic meaning of its own; the panel method panels it as a closed non-lifting body.\n\n"
		"SHAPE\n"
		"Sphere: a Radius about the centre plus a Stretch along each of X, Y and Z scaling the radius that way (all three at 1 is a true sphere, anything else an ellipsoid). "
		"Box: Length along X (the fuselage axis), Width along Y (lateral), Height along Z (vertical); equal sides make the default cube. "
		"Cylinder: Radius and Length, with its axis along X. "
		"Body of revolution: a Length L along the axis of rotation (X) and the profile on the Profile tab. Changing the shape keeps the other shapes' numbers.\n\n"
		"PROFILE (body of revolution)\n"
		"The same curve editor as the fuselage's profiles, in dimensionless space: x/L across (the nose at 0, the tail at 1) and r/L up, equal aspect. The first pole is held at x/L = 0 and the last at x/L = 1; every pole's radius is free (never below the axis). "
		"An end radius of zero makes a pointed end, a radius above zero a flat end face, as a cylinder's. Length L on the Shape tab (or below the picture) scales the whole body; the picture itself does not change with it. "
		"Drag poles, add or remove them, set the degree, reset the knots, or reset to the default -- the spinner's ogive at a fineness ratio of 4 (largest radius L/8), both ends on the axis. "
		"The profile must stay above the axis between its ends.\n\n"
		"PUTTING IT IN PLACE\n"
		"Every primitive is built centred on the origin (the body of revolution from x = -L/2 to +L/2). To move it, right-click its row in the Scene tree and choose Transform: the translation there is the centre's position and the rotation turns it about that centre.\n\n"
		"READOUTS\n"
		"Volume is exact for the sphere, box and cylinder and integrated along the profile for the body of revolution (pi times the integral of r squared). Surface area is exact too except for an ellipsoid and a body of revolution, which are integrated numerically well beyond the digits shown. Extents are the overall size along X, Y and Z before any rotation.");
}

void SPrimitiveDialog::Construct(const FArguments& InArgs, PrimitiveModel* InModel)
{
	DraftModel = InModel;
	OnChangedDelegate = InArgs._OnChanged;
	PrimitiveModel* Model = InModel; // captured by the rows below

	ShapeOptions.Add(MakeShared<FString>(TEXT("Sphere")));
	ShapeOptions.Add(MakeShared<FString>(TEXT("Box")));
	ShapeOptions.Add(MakeShared<FString>(TEXT("Cylinder")));
	ShapeOptions.Add(MakeShared<FString>(TEXT("Body of revolution")));
	const int32 NShapes = ShapeOptions.Num();

	// ---- the revolution profile's editor: the fuselage curves' convention ----
	// Dimensionless: x/L across, r/L up, equal aspect; the first pole held
	// at x/L = 0 and the last at x/L = 1 by the editor's end-pole rule
	// (ConstrainPole), their radii free; r never below the axis. Length L
	// is a plain number, as the fuselage's: the picture does not rescale.
	FCurveEditorSlot ProfileSlot;
	ProfileSlot.Curve = &Model->rev_curve_mut();
	ProfileSlot.Color = FLinearColor(0.75f, 0.78f, 0.85f);
	ProfileSlot.Label = LOCTEXT("ProfileLabel", "profile");
	ProfileSlot.YClampLo = 0.0;
	ProfileSlot.Basis = ECurveBasisPlacement::Below;
	TSharedRef<SCurveEditor> ProfileEditor = SNew(SCurveEditor)
		.XLabel(LOCTEXT("XAxial", "Axial fraction (x/L)"))
		.YLabel(LOCTEXT("YRadius", "Radius (r/L)"))
		.Title(LOCTEXT("ProfileTitle", "Radius profile  ·  revolved about the X axis  ·  nose at x/L = 0, tail at x/L = 1"))
		.DefaultYMax(0.25)
		.XScale(1.0).YScale(1.0).EqualAspect(true)
		.LeadingName(LOCTEXT("Nose", "nose")).TrailingName(LOCTEXT("Tail", "tail"));
	ProfileEditor->SetSlots({ ProfileSlot });
	FSimpleDelegate OnProfileChanged = FSimpleDelegate::CreateLambda([this]() { Changed(); });
	ProfileEditor->SetOnChanged(OnProfileChanged);
	auto SetLength = [Model](double V) { Model->rev_length = V; };

	auto Row = [](const FText& Label, TSharedRef<SWidget> Field, TAttribute<EVisibility> Vis, const FText& Tip)
	{
		return SNew(SHorizontalBox)
			.Visibility(Vis)
			.ToolTipText(Tip)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 2, 8, 2)
			[ SNew(SBox).MinDesiredWidth(90) [ SNew(STextBlock).Text(Label) ] ]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 2)
			[ Field ];
	};
	// Every dimension: 1e-9..1e9, step 0.1, committed on Enter/focus-out.
	auto NumRow = [this, Model, Row](const FText& Label, int32 Shape, TFunction<double()> Get, TFunction<void(double)> Set, const FText& Tip)
	{
		return Row(Label,
			SNew(SAerotelicNumericEntry)
			.Value_Lambda([Get]() { return Get(); })
			.MinValue(1.0e-9).MaxValue(1.0e9).Delta(0.1).LiveUpdate(false)
			.OnValueCommitted_Lambda([this, Get, Set](double V, ETextCommit::Type) { if (!FMath::IsNearlyEqual(V, Get())) { Set(V); Changed(); } }),
			TAttribute<EVisibility>::CreateLambda([this, Shape]() { return ShapeRowVisibility(Shape); }), Tip);
	};

	TSharedRef<SWidget> ShapeGroup = MakeGroup(LOCTEXT("ShapeGroup", "Shape"),
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight()
		[ Row(LOCTEXT("Shape", "Shape:"),
			SNew(SBox).MinDesiredWidth(160)
			[
				SNew(SComboBox<TSharedPtr<FString>>)
				.OptionsSource(&ShapeOptions)
				.InitiallySelectedItem(ShapeOptions[FMath::Clamp(static_cast<int32>(Model->shape), 0, NShapes - 1)])
				.OnGenerateWidget_Lambda([](TSharedPtr<FString> S) { return SNew(STextBlock).Text(FText::FromString(*S)); })
				.OnSelectionChanged_Lambda([this, Model](TSharedPtr<FString> S, ESelectInfo::Type)
				{
					if (!S.IsValid()) return;
					const int32 Index = ShapeOptions.IndexOfByKey(S);
					if (Index != INDEX_NONE && Index != static_cast<int32>(Model->shape))
					{
						Model->SetShape(static_cast<PrimitiveShape>(Index));
						Changed();
					}
				})
				[ SNew(STextBlock).Text_Lambda([this, Model, NShapes]() { return FText::FromString(*ShapeOptions[FMath::Clamp(static_cast<int32>(Model->shape), 0, NShapes - 1)]); }) ]
			],
			EVisibility::Visible, LOCTEXT("ShapeTip", "Which canonical solid this primitive is.")) ]

		// ---- Sphere rows ----
		+ SVerticalBox::Slot().AutoHeight()
		[ NumRow(LOCTEXT("Radius", "Radius:"), 0, [Model]() { return Model->radius; }, [Model](double V) { Model->radius = V; }, LOCTEXT("SphereRadiusTip", "Radius of the sphere about its centre.")) ]
		+ SVerticalBox::Slot().AutoHeight()
		[ NumRow(LOCTEXT("StretchX", "Stretch X:"), 0, [Model]() { return Model->stretch[0]; }, [Model](double V) { Model->stretch[0] = V; }, LOCTEXT("StretchXTip", "Stretch of the sphere along X: its semi-axis that way is the radius times this. 1 on all three is a true sphere.")) ]
		+ SVerticalBox::Slot().AutoHeight()
		[ NumRow(LOCTEXT("StretchY", "Stretch Y:"), 0, [Model]() { return Model->stretch[1]; }, [Model](double V) { Model->stretch[1] = V; }, LOCTEXT("StretchYTip", "Stretch of the sphere along Y: its semi-axis that way is the radius times this. 1 on all three is a true sphere.")) ]
		+ SVerticalBox::Slot().AutoHeight()
		[ NumRow(LOCTEXT("StretchZ", "Stretch Z:"), 0, [Model]() { return Model->stretch[2]; }, [Model](double V) { Model->stretch[2] = V; }, LOCTEXT("StretchZTip", "Stretch of the sphere along Z: its semi-axis that way is the radius times this. 1 on all three is a true sphere.")) ]

		// ---- Box rows ----
		+ SVerticalBox::Slot().AutoHeight()
		[ NumRow(LOCTEXT("LengthX", "Length (X):"), 1, [Model]() { return Model->size[0]; }, [Model](double V) { Model->size[0] = V; }, LOCTEXT("BoxLengthTip", "Size of the box along X, the fuselage axis.")) ]
		+ SVerticalBox::Slot().AutoHeight()
		[ NumRow(LOCTEXT("WidthY", "Width (Y):"), 1, [Model]() { return Model->size[1]; }, [Model](double V) { Model->size[1] = V; }, LOCTEXT("BoxWidthTip", "Size of the box along Y, lateral.")) ]
		+ SVerticalBox::Slot().AutoHeight()
		[ NumRow(LOCTEXT("HeightZ", "Height (Z):"), 1, [Model]() { return Model->size[2]; }, [Model](double V) { Model->size[2] = V; }, LOCTEXT("BoxHeightTip", "Size of the box along Z, vertical.")) ]

		// ---- Cylinder rows ----
		+ SVerticalBox::Slot().AutoHeight()
		[ NumRow(LOCTEXT("Radius", "Radius:"), 2, [Model]() { return Model->cyl_radius; }, [Model](double V) { Model->cyl_radius = V; }, LOCTEXT("CylRadiusTip", "Radius of the cylinder about its axis.")) ]
		+ SVerticalBox::Slot().AutoHeight()
		[ NumRow(LOCTEXT("LengthX", "Length (X):"), 2, [Model]() { return Model->cyl_length; }, [Model](double V) { Model->cyl_length = V; }, LOCTEXT("CylLengthTip", "Length of the cylinder along its axis, which lies along X.")) ]

		// ---- Body of revolution rows ----
		+ SVerticalBox::Slot().AutoHeight()
		[ NumRow(LOCTEXT("RevLength", "Length L (X):"), 3, [Model]() { return Model->rev_length; }, SetLength, LOCTEXT("RevLengthTip", "Length of the body along its axis of rotation, which lies along X: the one scale of the dimensionless profile on the Profile tab (x/L across, r/L up).")) ]
		+ SVerticalBox::Slot().AutoHeight()
		[
			SNew(SBox).Visibility_Lambda([this]() { return ShapeRowVisibility(3); }).Padding(0, 2)
			[ MakeInfoLabel(LOCTEXT("RevHint", "The radius along the length is the dimensionless curve on the Profile tab (x/L, r/L), revolved about X; its first pole sits at x/L = 0 and its last at x/L = 1. Length scales the whole body; an end radius above zero gives a flat end face.")) ]
		]

		// ---- Read-outs ----
		+ SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)
		[ MakeMetricRow(LOCTEXT("Volume", "Volume:"), TAttribute<FText>::CreateLambda([this]() { return VolumeLabel.IsValid() ? VolumeLabel->GetText() : DashText(); })) ]
		+ SVerticalBox::Slot().AutoHeight()
		[ MakeMetricRow(LOCTEXT("SurfaceArea", "Surface area:"), TAttribute<FText>::CreateLambda([this]() { return AreaLabel.IsValid() ? AreaLabel->GetText() : DashText(); })) ]
		+ SVerticalBox::Slot().AutoHeight()
		[ MakeMetricRow(LOCTEXT("Extents", "Extents (X × Y × Z):"), TAttribute<FText>::CreateLambda([this]() { return ExtentsLabel.IsValid() ? ExtentsLabel->GetText() : DashText(); })) ]);

	VolumeLabel = SNew(STextBlock);
	AreaLabel = SNew(STextBlock);
	ExtentsLabel = SNew(STextBlock);

	TSharedRef<SWidget> ShapeTab = SNew(SScrollBox)
		+ SScrollBox::Slot().Padding(8)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight() [ ShapeGroup ]
			// (Placement is described in the Help tab's PUTTING IT IN PLACE.)
		];

	// ---- Profile tab: the Spinner tab's layout (PropellerDialog), L for R, no reference image ----
	TSharedRef<SWidget> ProfileTab = SNew(SVerticalBox)
		+ SVerticalBox::Slot().FillHeight(1.0f).Padding(4, 2) [ ProfileEditor ]
		+ SVerticalBox::Slot().AutoHeight().Padding(8, 2)
		[
			MakeControlsRow(
				{
					Row(LOCTEXT("ProfileLengthLabel", "Length L:"),
						SNew(SAerotelicNumericEntry).Value_Lambda([Model]() { return Model->rev_length; })
							.MinValue(1e-9).MaxValue(1e9).Delta(0.1).LiveUpdate(false)
							.OnValueCommitted_Lambda([this, Model, SetLength](double V, ETextCommit::Type)
							{
								if (FMath::IsNearlyEqual(V, Model->rev_length)) return;
								SetLength(V);
								Changed();
							}),
						EVisibility::Visible, LOCTEXT("ProfileLengthTip", "The body's length along its axis of rotation; the profile is in fractions of it and does not change.")),
					MakeDegreeSpin(LOCTEXT("Degree", "Degree:"), [Model]() { return &Model->rev_curve_mut(); }, ProfileEditor, OnProfileChanged,
						LOCTEXT("PolyDegreeTip", "Curve degree  (1 = polygon, 2 = quadratic, 3 = cubic ...).")),
				},
				{
					MakeControlButton(LOCTEXT("ResetKnots", "Reset Knots"), LOCTEXT("ResetKnotsTip", "Put the knots back at their default spacing (points unchanged)"),
						FOnClicked::CreateLambda([Model, ProfileEditor, OnProfileChanged]()
						{
							Model->rev_curve_mut().ResetKnotsPublic();
							ProfileEditor->RequestRedraw();
							OnProfileChanged.ExecuteIfBound();
							return FReply::Handled();
						})),
					MakeControlButton(LOCTEXT("ResetDefault", "Reset to Default"), LOCTEXT("ResetDefaultTip", "The default profile: the spinner's ogive at a fineness ratio of 4, at the current length"),
						FOnClicked::CreateLambda([Model, ProfileEditor, OnProfileChanged]()
						{
							aerotelic::NurbsSpec Spec = PrimitiveModel::DefaultRevolutionCurve();
							Spec.weights.reset();
							ResetCurveFromSpec(Model->rev_curve_mut(), Spec);
							ProfileEditor->RequestRedraw();
							OnProfileChanged.ExecuteIfBound();
							return FReply::Handled();
						})),
				})
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(8, 2)
		[
			MakeInfoLabel(TAttribute<FText>::CreateLambda([Model]()
			{
				return Model->shape == PrimitiveShape::Revolution
					? LOCTEXT("ProfileInfo", "One dimensionless curve, r/L against x/L, revolved about the X axis and scaled by Length. The first pole is held at x/L = 0 (the nose) and the last at x/L = 1 (the tail); their radii are free -- on the axis the end is a point, above it a flat end face. The curve must stay above the axis between its ends.")
					: LOCTEXT("ProfileInfoOff", "This profile is used when the Shape tab's shape is Body of revolution; it is kept while another shape is chosen.");
			}).Get())
		];

	TArray<FAerotelicTab> Tabs;
	Tabs.Add({ LOCTEXT("ShapeTab", "Shape"), ShapeTab });
	Tabs.Add({ LOCTEXT("ProfileTab", "Profile"), ProfileTab });
	Tabs.Add({ LOCTEXT("MeshTab", "Mesh"), MakeMeshTab(Model, aerotelic::project_yaml::EntityType::Primitive, OnChangedDelegate) });
	Tabs.Add({ LOCTEXT("HelpTab", "Help"), MakeHelpTab(FText::Join(FText::FromString(TEXT("\n\n")), kHelp, MeshTabHelpText(aerotelic::project_yaml::EntityType::Primitive))) });

	ChildSlot
	[
		SNew(SAerotelicTabStrip, Tabs)
	];

	RefreshReadouts();
}

EVisibility SPrimitiveDialog::ShapeRowVisibility(int32 ShapeIndex) const
{
	return static_cast<int32>(DraftModel->shape) == ShapeIndex ? EVisibility::Visible : EVisibility::Collapsed;
}

void SPrimitiveDialog::RefreshReadouts()
{
	try
	{
		DraftModel->Validate();
		const std::array<double, 3> Extents = DraftModel->Extents();
		VolumeLabel->SetText(FormatG(DraftModel->Volume(), 4));
		AreaLabel->SetText(FormatG(DraftModel->SurfaceArea(), 4));
		ExtentsLabel->SetText(FText::FromString(FString::Printf(TEXT("%.4g × %.4g × %.4g"), Extents[0], Extents[1], Extents[2])));
	}
	catch (const std::exception&)
	{
		VolumeLabel->SetText(DashText());
		AreaLabel->SetText(DashText());
		ExtentsLabel->SetText(DashText());
	}
}

void SPrimitiveDialog::Changed()
{
	// The draft is marked; nothing in the scene changes until Apply.
	RefreshReadouts();
	OnChangedDelegate.ExecuteIfBound();
}

void BuildPrimitiveDesignContent(AAerotelicEntityActor* Entity, PrimitiveModel* Model, FSimpleDelegate OnChanged, FAerotelicDesignContent& Out)
{
	if (Entity == nullptr || Model == nullptr || Entity->GetEntityType() != aerotelic::project_yaml::EntityType::Primitive)
	{
		return;
	}
	Out.Title = FText::FromString(FString::Printf(TEXT("Primitive -- %s"), *Entity->EntityName));
	Out.Widget = SNew(SPrimitiveDialog, Model).OnChanged(OnChanged);
}

#undef LOCTEXT_NAMESPACE
