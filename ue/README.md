# Aerotelic (C++ / Unreal) -- standalone application

Aerotelic is the C++ port of the Python/Qt parametric aircraft-geometry CAD
tool. The geometry backend is `../core` (OCCT + yaml-cpp, in this same
repository); this project is the user interface and 3D view, built on Unreal Engine 5.8 and
delivered as a **standalone application** -- the Unreal Editor is not part of
the workflow.

## Running

| Script | What it does |
|---|---|
| `run_aerotelic.bat [project.yaml]` | Launches the app. Uses the packaged build in `Packaged\` if present, otherwise the developer launcher. |
| `run_aerotelic_dev.bat [project.yaml]` | Developer launcher: hosts the app in the editor binaries in `-game` mode (no Editor UI, reads uncooked content). Needs `build_editor.bat`. |
| `build_editor.bat` | Compiles the module for the developer launcher and the tests. |
| `package_standalone.bat` | Cooks and packages the self-contained `Packaged\Windows\AerotelicUE.exe`. Slow the first time (shader compilation). |
| `run_tests.bat` | Headless regression: document round-trip (17 checks) and loading the real `p38.yaml` (4 checks). |

Both launchers accept an optional project file to open at startup
(`-AerotelicProject=<path>` on the executable's command line).

## The application window

The layout follows the Python/Qt version's main window (`aerotelic/ui/main_window.py`):

* **Title bar**: the window is frameless (`bUseBorderlessWindow` in
  `Config/DefaultGame.ini`, WingDesigner's Qt.FramelessWindowHint) and the
  frame draws its own 32-px bar -- product and tagline on the left, the
  engine's Minimise / Maximise-or-Restore / Close buttons on the right --
  on the engine's `SWindowTitleBarArea`, so the OS handles dragging,
  snapping, the double-click to maximise and the edge resizing. In the
  Editor host, which has an OS border, the bar is collapsed.
* **Colour theme** (Edit -> Preferences -> Color Theme): WingDesigner's
  thirteen palettes (`ui/themes.py`) in their Dark / Light / Operational
  groups; selecting one applies it at once, Cancel restores the previous
  one, and the choice persists in the game user settings (the Qt app's
  `appearance/theme`; a name saved under the old product name is mapped).
  The theme colours the frame's chrome -- title bar, menu and tool bars,
  scene tree, panels, status bar, the inherited text colour -- and the 3D
  view's backdrop. Dialog windows, menus and the design panels' controls
  keep the engine's own dark style, so a light theme lightens the frame
  around them rather than the whole application.
* **Menu bar**: File (New, Save, Save As, Open, Export STEP/STL/3D PDF, Quit), Analysis
  (Mass Properties, Structural (Kratos FEA), Potential Flow (Kratos), High Order
  Panel, DUST (Vortex Particle Method), Section Aerodynamics), Edit
  (Preferences), Model (Airfoils, Boolean Operation, Material Properties,
  Units, Scale; it was called Geometry until 2026-11-07), View (Isometric /
  Top / Front / Side, Ground Grid, Navigation Cube, Show Intermediate
  Features, Rebuild), Help. Same shortcuts as the Qt app (Ctrl+N/S/O,
  Ctrl+Shift+S, F5...). Items whose backend is not in the C++ port yet
  (exports, theme, airfoil dock, booleans, grid, nav cube, tutorials) are
  present but **disabled**, with a tooltip saying so.
* **Toolbar** under the menu: the add-entity launchers, grouped WING /
  FUSELAGE / NACELLE / PROPELLER / PRIMITIVE with the Qt version's
  text-label icons. Adding an entity selects it and opens its design panel.
* **Left edge**: Style / Orientation / Section dropdowns and Rebuild.
  **Style** (occ_viewer.py's render styles): Shaded; Shaded with Edges
  (the triangulation's edges in near-black over the surface); Wireframe
  (those edges alone, in the body's colour). The edges are a second,
  wireframe-material copy of each body's mesh (`M_AerotelicWire`, unlit,
  nudged a little towards the camera so it sits on the surface); the
  surface mesh stays the pick geometry even while hidden. **Section**
  (view_gizmo.py SectionPlane): None / X Plane / Y Plane / Z Plane and
  Flip Side. One clip plane normal to a world axis, applied to every body
  (never the ground or the gizmo) through the materials' ClipPoint /
  ClipNormal parameters, starting at the middle of the scene along the
  axis; the positive side is kept unless flipped. An amber frame outlines
  the plane and a double-headed arrow along the axis, drawn on top of the
  bodies so it stays reachable inside one, moves it when dragged (clamped
  to the scene plus 2 %). The engine has no capping, so a cut body shows
  the inside of its far wall, darkened, where WingDesigner caps the cut.
  Neither style nor section is saved with the project.
* **Navigation cube** (View -> Navigation Cube, on by default): a shaded,
  labelled cube in the top-right corner of the 3D view, turning with the
  camera, with an XYZ triad at its corner (WingDesigner's AIS_ViewCube).
  Faces are named after the application's own presets: FRONT is the face
  the Front preset looks at (-X), TOP is +Z, LEFT is -Y. Hovering lights
  the face, edge or corner under the cursor; clicking swings the camera to
  look from there over 0.35 s -- the centre of a face for a face-on view,
  near an edge for a two-axis view, a corner for three (face zone 0.72).
  Drawn entirely in Slate, so styles and sections never touch it.
* **Airfoils** (Model -> Airfoils, and the picker behind a section's
  airfoil button on a wing's Sections tab): WingDesigner's library.
  The UIUC / Selig database (~1,650 airfoils) is downloaded once, on
  request, into `%LOCALAPPDATA%\WingDesigner\selig_db` (shared with the Qt
  app; an older `Aerotelic\selig_db` is used if that is what exists) and
  indexed; files are parsed only when selected. `Load .dat...` reads any
  Selig-format file (the core's `ParseSeligDat` port: comments, Lednicer
  count headers, LE-to-origin / TE-onto-+x normalisation, unit chord) into
  the session's custom library. The panel is preview only: search box,
  source combo (All / Selig / Custom), result list, the 2-D preview
  (training points, upper and lower NURBS, dashed camber, chord line,
  legend, equal aspect) and the statistics (max t/c and camber, with
  their x/c). The picker adds the sources In this project (gold, one entry
  per distinct airfoil across every wing and blade) and NACA 4-digit (the
  common codes, plus whatever valid code is typed -- "2412", "naca 2412",
  "NACA-2412"); double-click or OK assigns. A chosen airfoil is saved as
  its fitted curve, so projects need no database.
* **Scene tree**: the list of parameterisations, as in WingDesigner. Each
  entity row has a visibility checkbox, a colour swatch, its name and kind,
  and child rows for the solid bodies it produces (`<entity>-<n>` with the
  role: Main, or a propeller's Spinner and Blade n) plus, when mirrored,
  one `<entity>-<n>-mirror` row per body. Every row has its own checkbox.
  Click to select (a body row selects its entity), double-click to edit,
  right-click an entity for Hide/Show, Edit, Rename, Transform, Color,
  Default Color, Mirrored (toggle), Delete; a body for Hide/Show, Color,
  Entity's Color. Right-click the **Scene** header for the whole tree:
  Expand All / Collapse All (every entity and body row open, or only the
  entity list) and Show All / Hide All. Show All makes every entity, body,
  mirrored body and layer visible; Hide All hides the entities only and
  keeps the body and layer flags, so a later Show on one entity brings back
  the pattern that was visible inside it.
* **Copy and Paste** (Edit menu, Ctrl+C / Ctrl+V, and Copy on the tree
  row's own menu): duplicates the selected *parameterisation* as a second,
  wholly **independent** entity -- not a link. The copy is made the way a
  save and a reload are: the source model's own `Serialize()` spec goes to
  a fresh model's constructor (`ModelFromEntitySpec`), so the two share no
  state and neither one's edits, moves or deletion reach the other. The
  clipboard holds a whole `ProjectEntity` *by value*, which is already the
  value form of everything a copy needs (type, spec, placement, mirror,
  colour, hidden), so it is a snapshot: editing the source after copying
  does not change what pastes, and the clipboard survives the source being
  deleted, and New/Open -- an entity can be carried between projects.
  Pasting twice gives two separate copies.
  The copy is named like a newly added entity of its kind ("Wing 1" ->
  "Wing 2", the source's trailing number being the numbering `UniqueLabel`
  redoes), lands **where the original sits** (inventing an offset would
  only be a guess at how far; it is selected and its design panel opened,
  so Transform or an edit is the next move), and keeps the source's
  placement, mirror flag, colour and hidden state.
  **Only parameterisations can be copied.** A boolean result (and, until
  2026-11-08, a lattice) is a solid built *from* other entities with no
  parameterisation of its own -- there is nothing to hand a constructor, and a "copy" could only
  point at the same operands, which is the link this is meant not to be.
  Copy stays *enabled* for them so Ctrl+C can say why in the status bar
  rather than doing nothing without a word; the tree row's menu simply
  omits Copy for a derived row.
  `SpecFromEntityModel`/`ModelFromEntitySpec` are now the one place that
  knows which spec belongs to which entity type: save, load and copy/paste
  all go through them, so a new entity type is taught once instead of in
  three switches that can drift apart.
  Two input details, both found by driving the real application:
  the Editor host listens for keys *before* the focused widget
  (`OnApplicationPreInputKeyDownListener`), so the clipboard chords are
  skipped while a text field has the keyboard -- otherwise Ctrl+C in a
  numeric entry would copy the selected entity instead of the number; and
  editor binaries hosting the game (`-game`, `run_aerotelic_dev.bat`) have
  **both** that listener and the player controller's `ProcessShortcut`
  live, which ran every shortcut twice -- invisible for Ctrl+S, but one
  Ctrl+V pasted two copies. `AlreadyHandledThisFrame` now swallows the
  second, which also cures Ctrl+N/Ctrl+O prompting twice in that host.
  `AerotelicDocumentTest` covers the refusals, the unique name, that the
  copy has a model object of its own, that editing either side leaves the
  other alone in *both* directions, that moving or deleting the source
  does not disturb the copy, and that the clipboard pastes a snapshot
  rather than the source's later edits.
* **Mirroring** (entity menu, Mirrored): a port-side copy reflected about
  world Y = 0 from the *placed* shape, exactly WingDesigner's
  MirrorFeature -- an off-centre boom lands on the other side and a
  mirrored propeller comes out the opposite hand (independently of its own
  Spin direction, which the mirror reverses in turn). It follows every move
  and edit of its entity, inherits its colours, and is never edited on
  its own. Saved as the entity's `mirror:` flag.
* **Colour**: per entity and per body, chosen with the engine's own colour
  picker (AppFramework's SColorPicker, no alpha), floating beside the
  frame so the body takes each colour live as it is chosen; Cancel puts
  the previous one back. Defaults are
  WingDesigner's per-kind colours (steel blue wing, green fuselage, bronze
  nacelle, rose lofted nacelle, aluminium propeller, ochre primitive);
  resolution is body override, else entity override, else default. Setting
  an entity colour drops its bodies' overrides. Only overrides are saved
  (`color: [r, g, b]`, 0..1), as the Qt app does; `hidden: true` is
  saved too.
* **Surface** (View -> Surface): a modeless window with Metallic,
  Glossiness (specular) and Blur (roughness) sliders, Matte / Satin /
  Glossy / Metal presets, and two sliders for the Fresnel sheen below
  them, setting the finish of every body in the scene at once. The bodies
  are drawn with `Content/Materials/M_AerotelicSurface`
  (Color, Metallic, Specular and Roughness parameters, the Fresnel sheen,
  the section clip,
  darker back faces), an asset authored by `setup_materials.bat` (the
  `AerotelicMaterialSetup` commandlet, Editor binaries) because shaders
  cannot be compiled inside a packaged game; the same commandlet authors
  `M_AerotelicWire` (the edge styles) and `M_AerotelicGizmo` /
  `M_AerotelicGizmoTop` (the section gizmo's frame and its on-top arrow).
  All four are committed. If the surface asset is missing the bodies fall
  back to BasicShapeMaterial and the dialog has no effect; without the
  wire asset the edge styles draw no edges. View -> Ground Grid (Ctrl+G)
  shows or hides the ground.
* **Shadows** (View -> Shadows, 2026-10-15): a modeless window over the
  key light's shadow settings (`FAerotelicShadowStyle`, applied live by
  `UAerotelicDocumentSubsystem::ApplyShadowStyle` to the studio rig's
  directional lights): a Cast shadows checkbox, Default / No acne / Tight
  contact presets, and sliders for the slope (normal) bias and the depth
  bias in the light's own 0..2 units. The rig has one shadow-casting
  movable directional light, so its shadows are cascaded shadow maps, read
  from a depth map that needs a bias: too little and a surface shadows
  itself in stripes where it is nearly parallel to the light, too much and
  the shadow slides off its caster, which on a thin wing reads as a
  detached shadow. The slope bias is the normal-facing term, scaling the
  offset with the surface's inclination to the light, so it is the one to
  raise against stripes on a fuselage flank; the depth bias is a constant
  offset. Both go to every directional light, while the cast toggle is the
  key light's alone (`ForwardShadingPriority > 0`), since switching the
  two fill lights on would put three competing shadows on the model. The
  game mode re-applies the settings after it spawns the rig, because the
  style lives in the engine subsystem and outlives any one world. Virtual
  shadow maps are off in this project (`r.Shadow.Virtual.Enable` defaults
  to 0 and `Config/DefaultEngine.ini` does not set it), so the engine's
  `r.Shadow.Virtual.NormalBias` is not the knob here and the dialog says
  so.
* **Fresnel sheen** (2026-10-15): the surface material adds the engine's
  `Fresnel` node to its emissive output, scaled by `FresnelIntensity`,
  sharpened by `FresnelExponent`, lifted by `FresnelBaseReflect` and
  tinted by `FresnelColor` (a little cooler than white, so it reads as sky
  light rather than a halo). The factor is zero where the surface faces
  the eye and rises to one at the silhouette, so an untextured monochrome
  body shows its form: a fuselage stops fading into the backdrop and a
  leading edge separates from the skin behind it. Emissive rather than a
  scene light, so it needs no lighting rig, cannot blow out the lit
  response, and is still discarded by the section clip -- a cut body does
  not glow along the cut. The intensity and the exponent are the two
  bottom sliders of View -> Surface (`FAerotelicSurfaceStyle::
  FresnelIntensity` and `FresnelExponent`, defaults 0.35 and 3, intensity
  0 switching it off); the presets leave them alone, since the sheen is a
  reading aid and not part of the part's finish. The sheen needs the
  material asset re-authored (`setup_materials.bat`); with an older asset
  the two parameters simply do not exist and setting them is a no-op, so
  the viewport keeps the plain lit shading.
* **Reference images** (WingDesigner's REQ-IO-011 / REQ-FUTURE-020, -024,
  -025, -027): every side/top/plan/front-view curve editor has a
  "Reference image" group with Import..., Remove, Fit, Flip H/V and
  Opacity. The picture draws under the curves in the editor's own
  non-dimensional units (scale = units per source pixel, position of the
  source's top-left corner). Click it to select: drag the body to move, a
  corner handle to scale about the opposite corner (aspect fixed, floor
  5 % of the scale at press), an edge handle to crop, the knob on the
  stem above it to turn (snapping to 15 degrees within 0.75; offered only
  on equal-aspect editors, where a turn is rigid); double-click the knob
  or use the graph's right-click "Level reference image" to level. Poles
  win over the body, a selected image's handles win over poles. Saved on
  the model under `reference_images:` keyed by view (profile, width,
  planform, dihedral, side, front, centreline, section, skins, spinner)
  with path, scale, x, y, crop, opacity, flip_h, flip_v, angle; legacy
  mpp/x_m/y_m files are converted on load. An image beside the project
  file is saved relative to it, others absolute; a missing file draws
  nothing and keeps its placement. PNG, JPEG, BMP and TIFF (no SVG: the
  engine has no SVG rasteriser).
* **Export STL / Export STEP** (File menu; main_window.py's
  `_export_stl_dialog` / `_export_step_dialog`): both start from the same
  body picker as the boolean dialog -- every entity, each mirrored half as
  a row of its own, every boolean result -- so "what can I export" and
  "what can I operate on" are one question. STL: one mesh density (linear
  deflection 0.01, angular 20 degrees), the mesh statistics (bodies,
  nodes, triangles) recomputed on every change, binary or ASCII; copies of
  the placed shapes are meshed into one compound and the file holds
  exactly that triangulation, written by the application itself. STEP:
  the loft station tolerance (WingDesigner's EXPORT_STATION_TOL, 0.2 mm,
  finer than the interactive preview) with "Rebuild bodies at this
  tolerance" (wings, fuselages, lofted nacelles and propellers are
  re-lofted; booleans and mirrors' sources likewise, then reflected), and
  "Write named parts (STEP assembly)" for an XCAF product structure. The
  STEP file is written by `aerotelic_step_writer.exe`, a console program
  built by the core's CMake (`core/src/tools/step_writer.cpp`) and run as
  a separate process over temporary .brep files: OCCT's STEP toolkits
  drag in zlib/libpng/freetype/tiff DLLs under the names the engine loads
  its own copies of, which must never enter the engine's process (see
  `AerotelicUE.Build.cs`). `tools\stage_step_writer.ps1` copies the writer
  and its DLL closure (found with dumpbin) into
  `Binaries\Win64\StepWriter\`, which the packaged build stages; a
  developer checkout falls back to the core build tree. Without the
  writer, Export STEP says so and does nothing.
* **Export 3D PDF** (File menu, 2026-10-16): the chosen bodies as one
  interactive model on a PDF page -- drag to orbit, and the reader's
  model tree lists the bodies by name, each in its scene colour and
  separately hideable. Same dialog bones as Export STL: the shared body
  picker (boolean results included -- a 3D PDF carries
  triangles, so anything that meshes exports), one mesh density with the
  statistics recomputed on every change, then the document title (the
  project's name by default), the page size (A4 / Letter / A3, portrait
  or landscape) and "Compress the 3D model stream".
  The file is written by the application itself:
  `core/include/aerotelic/pdf3d.hpp` builds a **U3D** model
  (ECMA-363) and wraps it in a PDF 3D annotation (ISO 32000-1 13.6),
  with a default view aimed at the model's bounding sphere from an
  isometric direction and `/3DA` set to activate the model when the page
  opens. Each body becomes its own CLOD mesh generator, model node,
  shader and material, which is what gives the model tree a named row per
  body; positions are welded and corner normals averaged within a 30
  degree crease, so a fuselage shades smoothly while a trailing edge
  keeps its edge. Written in U3D's **no-compression profile** (9.4.1.2,
  profile bit 0x4), where every field the block definitions mark
  compressed is written as the plain value of its type: that keeps the
  encoder to little-endian field writes -- no arithmetic coder, and no
  histogram state that has to evolve in lockstep with the reader's --
  and the PDF's own Flate filter takes the size back. The deflate is the
  **engine's** zlib (`FCompression`, `NAME_Zlib`), passed in as a
  callback, because the core must not link a second copy of that name
  (the collision `AerotelicUE.Build.cs` documents at length).
  `core/tests/pdf3d_check.cpp` walks the U3D blocks against their
  declared sizes, checks the declaration and the base mesh agree, checks
  the welding and the crease angle, and checks the PDF's cross-reference
  table points at its objects; it writes
  `core/build/aerotelic_3d_sample.pdf` to open in Acrobat, which is the
  only thing that can say whether a *reader* draws it.
  KNOWN OPEN: that last step has not been done -- see "Known limits".
* **Boolean operations** (Model -> Boolean Operation): WingDesigner's
  dialog -- the operands in order (every entity, the mirrored half of each
  mirrored one as its own row, every earlier boolean result), Add / Select
  All / Remove / Remove All (2026-11-04, the reverse of Select All; the
  same picker serves the exports and the analyses) / Up / Down, the
  operation (Fuse, Cut = first minus the
  rest, Common) and a unique name ("BoolOp n" by default). The result is a
  new scene item of kind boolean: the operands' placed MESHES folded left
  to right through the core's mesh boolean (`core/include/aerotelic/
  mesh_boolean.hpp`, 2026-10-12, replacing the OpenCascade boolean):
  triangle-triangle intersections on Shewchuk's exact predicates, the cut
  triangles re-triangulated in their planes with the intersection curve
  as constraints, pieces kept by the sign of the other body's distance
  field, vertices on the curve shared to the bit. Two bodies sharing a
  wall vertex for vertex (a wing and its mirror image on the symmetry
  plane) are joined along the wall's rim; a wall only approximately
  shared (the root of a wing with dihedral overshoots the plane by its
  thickness times the dihedral's sine) is a genuine intersection and is
  cut. Refused, with the place named: two triangles overlapping in one
  plane, a vertex of one body exactly on a face of the other, an edge
  exactly in a face. (Mirror-image edges that cross each other exactly on
  the symmetry plane are the common case and are fine: they meet in one
  shared vertex of the curve.) Where the curve passes a hair from a vertex
  or an edge of a triangle it cuts, the cut leaves sliver pieces (the
  airframe had 495 under one degree); a seam pass (2026-10-13) removes
  them worst first by collapsing the sliver's shortest edge -- an original
  vertex onto a seam point, two seam points onto one, never a seam point
  off the seam -- when that moves the surface by under 1e-4 of the
  bounding diagonal, or by flipping its longest edge when the flip raises
  the pair's smaller angle and moves the surface by less than that (3 of
  the 495 remain, where neither is possible). Pieces are classified by
  connected region rather than one by one, so a sliver hugging the seam
  cannot be misjudged. The whole P-38 airframe fuses in half a second
  (`core/tests/mesh_boolean_check.cpp`). (Known open while the
  tetrahedral mesher existed, to 2026-11-08: it degraded on the union --
  the coarse body's cut triangles fan from a far corner to the dense seam,
  edges no Delaunay sphere can hold; the experimental in-plane refinement
  behind `MeshBooleanOptions::refine_min_angle_deg` (off) fixed some
  junctions and worsened others -- see the header. The fans are still
  there and still matter to a shell grid, which is why the option stays.)
  The result is drawn in
  lilac as one body, shown, coloured, renamed and deleted like any row
  (no design panel, placement or mirror of its own), carries a per-body
  structure (skin, ribs) like any other body, and has no B-rep: it is not
  exported to STEP (export the operands and combine them downstream). The
  operands stay in the scene, so hide them to see the result alone. It
  follows its operands: editing or moving one rebuilds it, deleting one
  deletes it (with a warning). An operation that is refused is reported
  and adds nothing. Saved under `booleans:` by name (`operands: [Wing, {mirror: Wing}]`,
  `operation`, `hidden`, `color`, per-body `bodies:`), validated on load
  as WingDesigner does; a boolean that cannot be rebuilt is left out with
  a message. No seam fillet (removed from WingDesigner's UI 2026-09-29).
  View -> Show Intermediate Features stays disabled: the fold's steps are
  not materialised here.
* **Welcome screen** (Help -> Welcome Screen, and at start-up unless
  ticked off; `-NoWelcome` or `-unattended` skips it): WingDesigner's
  splash card -- the artwork from `Resources/`, product identity and
  version (from `Resources/VERSION` or `VERSION`, else `0.9.0-dev`), the
  licence block, the legal small print, the tutorial link, "Show this
  screen at start-up" (saved in the game user settings) and Close.
  Branding and the disclaimer text live in `Branding/AerotelicBranding`
  and are, as in WingDesigner, placeholders not reviewed by counsel.
* **Tutorial Projects** (Help -> Tutorial Projects, F1, or from the
  welcome screen): the matrix of the two shipped projects in `Projects/`
  (Cessna 172, Lockheed P-38 Lightning) with each row's contents read off
  disk; a missing or unreadable file is greyed. Opening a row loads it
  without adopting its path, so the first Save asks for a location.
* **Licensing** (`Licensing/`): WingDesigner's scheme, accepting the same
  licence files. A packaged build (or a dev run with
  `AEROTELIC_ENFORCE_LICENCE=1`) verifies `licence.lic` -- an
  Ed25519-signed JSON envelope bound to this computer's MachineGuid --
  before the frame exists, checks the licence with the server
  (`/v1/check`, trusted time) or falls back to the kept signed reply
  within a 7-day grace, and otherwise shows the activation dialog (enter
  a 25-character key -> `/v1/activate`) or exits. `PublicKeys()` in
  `AerotelicLicence.cpp` is EMPTY until a key pair is generated with the
  licence server's `admin keygen`; with none, an enforced build cannot
  start (REQ-LIC-006). The server URL is overridable with
  `AEROTELIC_LICENCE_SERVER`. No feature gating, no trial, no read-only
  mode, exactly as the Qt app. `run_tests.bat` runs
  `AerotelicLicenceTest`: 42 checks driving the verifier against a key
  pair generated in process.
* **Ground**: the GridCube-UE5.8 reference project's grid lattice (thin cube
  instances over a dark base plane, engine basic shapes only) ported in
  `Standalone/AerotelicGridGround`, scaled to model units and refitted
  whenever the entity list changes or any entity's placed geometry does
  (a rebuild, a move, a generated structure; coalesced to the next tick):
  square and symmetric about the origin, from -L to +L in X and Y with
  L = 1.2 x the scene's largest |X| or |Y|, the lines falling exactly on
  0 and +/-L, and the plane sitting at Z = Zmin - 0.1 (Zmax - Zmin), a
  tenth of the scene's height range under its lowest visible point
  (Matt, 2026-11-14; it was a fixed -0.1 L below the origin, which a
  fuselage set below the origin cut through). An empty scene keeps a
  20 x 20 grid at Z = -0.1 L. It has no collision, so clicks on it still
  clear the selection.
* **3D view** in the middle: left-drag orbits, right/middle-drag pans, wheel
  zooms, `F` frames the selected entity, `Home` frames everything. Clicking
  an object selects it: its triangulation edges are drawn in orange over
  its surface, which keeps its own colour (so a colour picked for it shows
  at once, as in WingDesigner, whose viewer has no selection highlight at
  all); clicking empty space clears the selection. Rendering is confined to this region (the frame sets the local
  player's split-screen rectangle), so framing and picking are relative to
  the visible view, not the whole window.
* **Design dock** on the right: the selected entity's design panel (Wing,
  Fuselage, Nacelle, Lofted Nacelle, Propeller, Primitive) in a dockable tab
  that can be torn off into its own window and docked back. The tab exists
  only while an entity is being edited: it opens on Edit (tree
  double-click, context menu, or adding an entity) and closes with its own
  close button or the close button of the window it was torn off into.
  Whenever nothing is docked (at startup, after a close, or while the tab
  floats) the column collapses to zero width and the 3D view takes the
  space; a 6-px grip on the column's left edge drags its width (300..1000).
  Panels are kept per entity while the tab lives, so switching selection
  keeps each panel's tab state.
* **Design panels** carry the WingDesigner panel features: every curve tab
  has a degree spin box (1..points-1, applied through `SetDegree`), a
  "Reset Knots" button and a reset-to-default (Straight / Flat / Initial /
  Default / Circle...), a Help tab with the WingDesigner text, and
  read-only derived metrics. Editing tabs hold only controls: every
  descriptive paragraph lives in the panel's Help tab (the wing has one of
  its own; the propeller's Help includes the blade tabs' text). Every
  panel edits a *draft* of its entity and ends in an Apply / Revert
  footer: nothing in the scene changes until Apply (see *Apply in the
  design panels and the Transform dialog* below).
* **Curve editors** draw a titled, framed plot with the x-axis label
  centred below it and the y-axis label rotated along its left edge, in
  non-dimensional units (x/L, y/L, z/L; x/R and r/R on the propeller
  spinner; the twist editor's y axis is in degrees). Curves are clipped to
  the plot area; hit-testing is relative to it.
* **Ticks and limits.** Major ticks with numeric labels and minor ticks
  sit on the left and bottom edges, with a faint grid through the majors,
  placed as matplotlib's automatic locator does (steps of 1, 2, 2.5 or 5
  times a power of ten; 5 minors per major, 4 when the step is 2). The
  x axis shows 0..1 (small grab padding); the y axis starts at 0 and
  shows up to a per-editor default ceiling (`DefaultYMax`: 0.5 planform
  chord, 0.1 blade chord / dihedral / fuselage heights / lofted offsets,
  0.25 nacelle and spinner radius, 1.0 conic rho, 10 degrees twist), grown
  to take in content above it or below zero. Equal-aspect editors treat
  the ceiling as a minimum. Dragging a pole past an edge grows the view
  on that side by the cursor's travel beyond it and the pole rides the new
  edge; the view never shrinks during a drag and stays grown afterwards.
  Shapes about an origin (the nacelle lip ring) frame their content.
  Basis panes have fixed y ticks at 0, 0.5 and 1.
* **Tooltips are off** for now (`SetAllowTooltips(false)` in the player
  controller). The widgets keep their tooltip text, so one line turns
  them back on. Specifics: wing Standard tab has a Type combo
  (Tip Chord vs Taper Ratio) and a planform outline view; fuselage has a
  Sections tab with a station slider, section preview and parameter table;
  nacelle Front and lofted-nacelle guide curves have "Reset to Circle..."
  with a radius prompt; lofted nacelle has an "Editing:" guide combo with
  Add/Remove; propeller shows derived metrics and a Spinner tab.
* **Optional spinner** (propeller panel, 2026-10-16): a **Build the
  spinner** checkbox on the Propeller tab, **on by default**
  (`PropellerSpec::spinner`). Cleared, only the blades are built -- a
  bare hub, or a rotor whose hub is modelled by other entities -- and
  the body list starts at `Blade 1` instead of `Spinner`. The profile
  and its length are kept while it is off and the Spinner tab stays
  editable, so switching it back on restores the shape unchanged. Two
  checks exist only to keep the blade roots buried in the spinner --
  that the profile clears the axis, and that the blade root radius is
  inside the spinner radius -- and both are skipped when there is no
  spinner, because then the roots are *meant* to be bare. The derived
  Spinner diameter and Spinner length read `none` rather than a number,
  since the profile still has a size but nothing is built from it.
  A fused export of a spinner-less propeller may come back as several
  solids: the blades only ever meet at the hub.
  Saved as `spinner: true|false`; **absent means on**, so a project
  written before the flag existed keeps its spinner rather than quietly
  losing a body. Bodies are matched by name on rebuild
  (`AerotelicEntityActor`) and on load, so toggling it does not shift
  the blades' own colours or visibility onto the wrong body -- the
  Spinner's own colour is simply forgotten while it is off.
  `propeller_fixture_check` covers the body list, the blades being
  byte-identical either way, the relaxed validation, and the round
  trip; `project_yaml_check` covers both flag states and a legacy node
  with no `spinner` key at all.
* **Spin direction** (propeller panel): a **Spin direction** combo on the
  Propeller tab, **Positive** or **Negative**
  (`PropellerSpec::spin_direction`). The convention is the right-hand
  rule with the thumb along the shaft pointing *from the propeller
  towards the spinner* -- that is, forward, the spinner's tip being the
  front of the hub. Since `+x` is aft, that thumb points along `-x`, so
  a positive spin is the **negative** sense about the model's `+x`:
  clockwise seen from behind, the usual right-hand tractor propeller,
  and the only hand the model had before this field -- hence the
  default, and hence `spin_direction:` **absent means positive**, so an
  older project opens turning as it was drawn.
  Negative is the mirror image. The blade is reflected in the plane of
  the axis and the span -- `z = 0` after `BuildMeshes`' turn, the chord
  lying along `z` there -- which reverses its camber and twist, so it
  still leads with the leading edge and still thrusts forward while
  turning the other way. The reflection is folded into that turn
  (negating its `z` row) rather than applied after, so the blades keep
  their azimuths and `Blade 1` still sits at zero, which the DUST writer
  relies on; `TriMesh::Transform` reverses the winding on its own, the
  matrix now having determinant -1. `BladeSolid` does the same with a
  `gp_Trsf` mirror about `gp_Ax2(origin, (0,0,1))`, composed as
  `mirror * turn`.
  Nothing else moves: the spinner is a body of revolution, and the
  blade's twist curve and every derived metric read the same either way
  -- the hand is in the geometry, not in the sign of beta. It composes
  with mirroring the *entity*, which also reverses the hand, so a
  mirrored negative-spin propeller turns like an unmirrored positive
  one. `propeller_fixture_check` checks that `Blade 1` negative is
  `Blade 1` positive reflected in `z` vertex for vertex, that both
  enclose the same volume outward (a reflection that forgot the winding
  would come back inside out), that the blade really is handed in `z` at
  all (else the setting would do nothing), that the metrics do not
  budge, and -- on a one-blade propeller, so the blade opposite does not
  cancel it -- that the OCCT solid's centroid flips in `z` and not along
  the axis, cross-checking the `gp_Trsf` mirror against the matrix one.
* **Transform dialog** (from the tree's context menu): one modeless window
  per entity, a tab each for Translation and Rotation, the rotation tab
  offering a choice of approach -- an axis and an angle, or three Euler
  angles. See *The Transform dialog* below.
* **Status bar**: last action on the left, project path on the right.

## Meshing and distance fields (2026-10-11)

* **OCCT-free triangulation** (`core/include/aerotelic/mesh.hpp`,
  `src/mesh.cpp`): every lofted body is a chain of ruled surfaces between
  its section curves, so `TriangulateLoft` discretises the section curves
  at one shared, ordered set of along-curve parameters, connects point `j`
  of consecutive stations by rulings, and splits each quadrilateral along
  its shorter diagonal. Parameters are added wherever the chord between two
  consecutive points strays more than the tolerance from the curve, checked
  on *every* station (the error of a ruled surface lives on its end curves);
  stations are added wherever the ruled strip strays from the surface
  between them. Ends are capped by ear clipping; apexes (a fuselage nose, a
  spinner tip) collapse to a vertex; a rim of zero wall thickness shares
  its vertices; a section squeezed flat (a fuselage end of zero width but
  some height -- the P-38 booms' knife-edge tails) shares the vertices it
  retraces, gets no cap, and the strip on either side is split away from
  the flat section, so the knife edge is a true shared edge. The result is
  a closed, outward-oriented manifold within the tolerance of the surface
  (`project_yaml_check` asserts this for every body of the p38 project). `ISolidModel::BuildMeshes(tolerance)` is
  implemented by every model: wing (section curves placed through
  `AirfoilCoordsToXyz`, stations from `LoftStations`), fuselage (the conic
  section as a curve, `ConicCrossSectionPoint`), both nacelles (one
  periodic chain: outer skin, trailing-edge rim, inner skin, lip rim),
  propeller (spinner profile revolved as rings; blades from the hub station
  outward, turned -- and reflected, for a negative spin direction -- and
  placed as `BuildSolid` does) and the primitives.
  The viewport, the mirror and STL export use these meshes; the OCCT solid
  is only built on demand (booleans, STEP export) or for a model without a
  mesh builder (a boolean result; a nacelle with chevrons, which needs the
  boolean cut). `tests/mesh_check.cpp` compares every body's volume with
  its definition (integrated section areas) and OCCT's tessellation.
  Measured: the default wing meshes in 0.02 s; OCCT's own loft comes out a
  few percent larger because `ThruSections` pairs the section curves by its
  own reparametrisation, and `BRepGProp::VolumeProperties` is unreliable on
  it (2.52 against 2.95-3.05 from every other measure).
* **Signed distance field** (`sdf.hpp`, `src/sdf.cpp`): `MeshSdf` holds a
  BVH (binary tree of boxes over the triangles, median split on the longest
  axis, leaves of 4) and answers closest point and signed distance with a
  nearest-box-first descent that never enters a box farther than the best
  distance found; the sign is the angle-weighted pseudo-normal of the
  feature the closest point lies on (Baerentzen & Aanaes). Measured: 2.3 us
  per query on a 2,700-triangle wing, BVH equal to brute force on every
  tested point, sign equal to ray parity on every tested point
  (`tests/sdf_check.cpp`). The distance field stays because the mesh
  boolean needs it; the lattice fields that were its first customer
  (`lattice.hpp`, OpenLattice's TPMS / strut / honeycomb cells, the
  marching-tetrahedra extractor) were removed on 2026-11-08 -- see
  *Shells only* under *Materials and the structural analysis*.
* **Per-body structure** (2026-11-08; replaces the Lattice menu and the
  lattice scene entity of 2026-10-11..11-04). The
  structure of a solid BODY -- a wing's Main and each flap, a propeller's
  spinner and blades, a boolean result's Body k -- is an attribute of
  that body (`core/include/aerotelic/body_structure.hpp`, saved under the
  entity's `bodies:` list): its material and skin thickness (0 = a
  solid), any number of PLANE NETWORKS (ribs, spars,
  frames: planes normal to x, y, z or a custom axis, a start, a spacing,
  a count, a thickness, a material, and a height -- 0 spans the interior
  wall to wall, positive stops that far in from the surface), reserved
  volumes by scene name, or an asserted mass. Start and spacing are
  geometry in the parameterisation's full-scale frame (placed, scaled and
  mirrored with the body); skin, rib thickness and height are physical
  build figures in project units, not scaled by the model scale. A
  boolean result's bodies own NO structure (2026-11-20; see *A boolean
  result inherits its operands' skins*): each piece of the surface keeps
  the skin of the operand body it was cut from, and the result's row shows
  *Inherited Structure* instead. The Scene tree's
  body rows (and a single-body entity's row) have *Structure...*: a
  modeless dialog with Skin / Planes / Mass tabs, Apply, Revert
  and *Generate*; while the Planes tab is edited the 3D view shows every
  plane as a translucent rectangle over the body (the one being edited
  amber), through `Standalone/AerotelicPlanePreviewActor` and the
  document's structure preview. *Generate* (also on the row menu) builds
  that body's structure alone and gives it LAYERS -- "Skin" and one
  per network -- listed under its row with their own visibility and
  colour, exported as STL parts and weighed by the mass report. Since the
  evening of 2026-11-08 the layers are SHELLS (see *Structure as shells:
  no offset surfaces* under *Materials and the structural analysis*): the
  Skin layer is the body's own surface with the thickness as an attribute
  and has no mesh of its own -- its row shows and hides the body's
  surface, so the ribs can be viewed alone -- and each network's layer is
  the planar discs its planes cut out of the body, meshed by gmsh
  (`tools/rib_gmsh.py`) on the body's own cut grid with the reserved
  volumes' sections as holes, drawn two-sided under the body (and its
  mirrored half) in the body's frame. No scene entity is created. A
  generated body
  follows every later edit of its body, of the booleans over it and of
  the volumes its exclusions name (the document's rebuild queue, by
  (entity, body)); a structure edit that changes the geometry regenerates
  a generated body; bodies with a skin are regenerated on load. As first
  written that morning the generation hollowed the body on MeshLib and
  cut the ribs as slabs from the hollow (`tools/structure_meshlib.py`,
  gone the same night -- see *Hollowing and ribs on MeshLib* below for
  the record). Old files' `lattices:` entries are skipped
  by name, and a body's `infill:` key (the lattice infill the structure
  carried for a few days) is dropped; both are listed in "Project Opened
  With Problems".
* **Structural analysis of a structured body** (Analysis > Structural):
  `Entity/AerotelicFeaModelBuilder` builds every chosen body the same way
  for the dialog and the commandlets, and every element it builds is a
  SHELL. The body's skin is shells of the skin's material and thickness
  on the body's own grid. Its plane networks enter as RIB SHELLS: the
  body's own grid is first cut by every plane (`core/mesh_cut.hpp`
  `CutMeshByPlanes`: triangles split at the planes, one crossing point per
  edge, vertices within a tolerance snapped onto the plane, closed in and
  out), so each rib's rim is a loop of skin nodes; `tools/rib_gmsh.py`
  (`Entity/AerotelicRibGmsh`, a separate process in the WingDesigner
  environment where gmsh is pip-installed) meshes each rib's disc in 2-D
  in a scratch model from the rim (transfinite rim
  lines, no new rim nodes) and splits it along the chords where networks
  cross (the same transfinite node count on both discs, so they share
  their chord nodes). A limited height reports only the part of the disc
  within it as rib faces. Since the evening of 2026-11-08 *Generate*
  builds the SAME discs on the same cut surface with the same mesher for
  the viewport and the mass report (plus the reserved volumes' sections
  as holes), so what is drawn, weighed and solved is one rib. In
  `structural_fea.py` rib faces are shells
  of their region's `rib` material and thickness and nothing else: not
  wetted, no surface load, no part in the mean normal displacement; their
  mass counts; their peak stress is a `kind: "rib"` entry and the VTK
  marks them `kind` 2. One region per body and one per network. A body
  whose skin thickness is 0 (a solid) is refused -- "shells only; give it
  a skin thickness" -- there being no solid elements left to give it.
  Checks:
  `core/tests/mesh_cut_check.cpp`, `tools/rib_gmsh_check.py` (the 1 x 10 x
  1 box with three ribs and a crossing spar: area 13 exact, chord nodes
  shared, every rim node a skin node), and the document
  commandlet's "a box beam with ribs" step (the cut's volume, one
  unit-square rim loop per plane on the skin, the mass rho t A of skin
  plus ribs, the clamp's reactions, the tip deflection a little under the
  unribbed Timoshenko box, a "rib" entry, kind-2 VTK cells).
* **Hollowing and ribs on MeshLib** (2026-10-14; removed 2026-11-08,
  late; kept as the record). From 2026-10-14 until the evening of
  2026-11-08 a body's layers were made by MeshLib (pip `meshlib` in the
  WingDesigner micromamba environment; `tools/structure_meshlib.py` and
  its self-check `structure_meshlib_check.py`, named `lattice_meshlib*.py`
  until that morning), run as a separate process the way the STEP writer
  is -- the placed bodies out as `.tri` files, the layers back -- because
  the sampled skin and the tetrahedra-bounded skin had both shown visible
  faults (uneven thickness, stair-steps where the interior met the offset,
  a ragged interior). Each body was offset inward by its skin thickness
  on MeshLib's OpenVDB distance field (voxel a quarter of the skin under a
  voxel budget), which cannot self-intersect and rounds a concave crease
  from the inside -- the lesson of *Explicit skin layer* below; the offset
  was decimated, small pockets filled, and "Skin" was the body's surface
  outside and the inverted offset inside, a closed solid; the union of
  the offset interiors minus the reserved volumes was the hollow the rib
  SLABS were cut from (slabs about the planes intersected with the
  hollow, a limited height by subtracting a deeper offset, the slab
  subtracted from the domain and never the rib, since MeshLib's boolean
  fails on coincident faces), and until the morning of 2026-11-08 the
  lattice infill was marching-cubed and booleaned to that hollow as well.
  What ended it is in *Structure as shells: no offset surfaces* under
  *Materials and the structural analysis*: the closed Skin layer looked
  like an offset copy of the body and hid the ribs, and on the 1 mm skin
  an airframe actually has the voxel budget made the offset useless.
  What survives of it is the process plumbing -- `Entity/AerotelicMeshLib.h`
  is now only the shared Python job runner (`FindPython`, `RunJob`,
  `WriteTri` / `ReadTri`, `FJobProgress`) for the rib mesher, the
  structural analysis and the potential flow -- and the `.tri` format.
* **The offset remesh cannot run away** (2026-11-01; removed with the
  hollowing 2026-11-08, late). Generating a lattice on p38's `BoolOp 1`
  (six shells, every body carrying the FEA work's 1 mm skin) hung the
  application -- 15 minutes, 18 GB, the machine in swap -- because the
  inner surface's remesh edge was two skins = 2 mm while the voxel budget
  had capped the offset voxel at 19.5 mm over the airframe's bounds, so a
  19.5 mm marching-cubes surface was being remeshed to a 2 mm edge over
  ~148 m^2 (~85 M triangles, MeshLib's split cap stopping at 20 M per
  body). Two guards went in: a floor on the remesh edge of two offset
  voxels (`kInnerRemeshEdgeOverVoxel`; the surface carries no detail
  finer than its voxel) and a job-wide `MAX_INNER_FACES` budget of 1 M
  in the script; the same job then took 5 s. The same budget is what,
  on 2026-11-08, made a 1 mm skin's offset voxel 7 mm and the inner
  surface unusable ("the inner surface touches the body's surface") --
  the guards made the offset finish, not resolve a thin skin -- and the
  offset route went with it. The job folders `%TEMP%\aerotelic_structure_*`
  (then `aerotelic_lattice_*`) are no longer written; a killed editor's
  child `python.exe` still keeps running until stopped, for the jobs that
  remain.
* **Explicit skin layer** (`shell.hpp`, `src/shell.cpp`, 2026-10-11
  afternoon; the first step of the tetrahedral route Matt chose; REMOVED
  with that route on 2026-11-08, kept here as the record): the
  body's surface triangulation offset inward by the skin thickness as a
  layer of prisms split into tetrahedra (Dompierre's lowest-index rule, so
  the tets are conformal across prisms), the inner surface left as the
  closed boundary of the interior (lattice) domain. No voxels: each offset
  node is placed by walking inward along the vertex normal on the body's
  signed-distance field and stopping where the field reaches the skin
  depth, where it stops deepening (the mid-surface of a region thinner
  than two skins: the node stays there, the vertex is "collapsed", and the
  skin fills the thickness -- a trailing edge), or where the surface is
  far nearer than the distance walked (a vertex already on the
  mid-surface, e.g. on the trailing edge itself, which stays put). The
  walk only moves to more negative field values, so no node can land in
  the opposite skin or outside the body. Then: an edge-slope bound on the
  walks, welding of coincident offset nodes (a symmetric section's two
  sides meet on the same mid-surface points), cancellation of the
  coincident opposite triangles of the collapsed double sheet, sealing of
  the remaining pinch lenses (Euler circuit of the open edges, split into
  simple cycles, each capped in its plane), and a relaxation that scales
  back the walks of any prism whose three tets disagree in sign (the exact
  fold test) -- a leading edge whose radius is near the skin thickness is
  where that happens. `tests/shell_check.cpp`: a sphere's shell to 0.01%,
  a plate thinner than two skins (all skin, no interior), and the P-38's
  port wing (1% root-chord skin: 5,919 tets, no folds, every tet inside
  the body, skin volume within 1.1% of the field-integrated shell, the
  interior domain a closed manifold enclosing wing minus skin; writes
  `build/p38_port_wing_skin.vtk` and the inner/outer STLs). SUPERSEDED in
  the application (2026-10-12 night) by the skin tetrahedra of the
  tetrahedral mesher (`tet.hpp`, since removed): the body's own
  surface triangles outside, the exact iso-surface of its distance field
  at the skin depth inside. The offset copy could not represent an inward
  offset across a concave crease -- where the tailplane's leading edge
  meets a boom on the fused airframe its straight inner edges bridged the
  corner and came out through the leading edge by 10 to 13 mm (the wing's
  trailing edge at the boom, 9 mm) -- nor at a leading edge sharper than
  the skin, where it folded. The iso-surface rounds a concave corner from
  the inside and cannot self-intersect, which is the lesson that
  survives: an inward offset is a distance-field operation, not a copy of
  the surface, and that is what MeshLib's OpenVDB hollowing did from
  2026-10-14 until the hollowing itself went on the evening of 2026-11-08
  (see *Hollowing and ribs on MeshLib* above; the structure is shells
  with a thickness attribute now, and nothing is offset at all). With the
  tetrahedra gone on 2026-11-08 `shell.hpp` had no caller left and went
  with them.
  Also fixed on the way: `WingModel::AirfoilAt` now recognises
  two sections holding the same curve (as a reloaded project has them) and
  no longer re-fits a blend whose different parameterisation made the
  loft bunch stations at the root and tip.
* **Negative chord** -- a planform whose trailing-edge curve crosses ahead
  of its leading-edge curve (the P-38 tailplane's tip as first saved, by
  10 mm) turns the section inside out and folds the loft; the wing's
  distance field then reports the wrong side near the fold. `WingModel`
  refuses to build (`RequirePositiveChord()`, every build path) naming the
  span range; a zero chord (a pointed tip, the P-38 fin) is allowed. The
  entity actor keeps the reason (`GetBuildError()`), the project loader
  lists every entity that could not be built in one message, and the wing
  editor reports it once when an edit causes it. The shipped p38.yaml has
  the tailplane's tip pole corrected.
* **STL export** now writes the models' own meshes at the linear
  deflection (OCCT's tessellation, with the angular deflection, only for
  bodies that need it). An ASCII STL holds one `solid <entity>/<body>` per
  body (spaces as underscores), so a body's Skin and Rib layers arrive as
  separate parts; binary STL has no parts and holds the union. Since
  2026-11-08 (late) the structure's parts are OPEN shell surfaces -- the
  skin is the body's surface, a rib a planar disc -- not printable solids;
  see *Structure as shells: no offset surfaces*.

### Tetrahedral mesh of the bodies (2026-10-12; removed 2026-11-08)

The constrained Delaunay tetrahedral mesher of 2026-10-12 (`tet.hpp`,
Bowyer-Watson on Shewchuk's predicates, segment and face recovery, the
skin / core split on the distance field's iso-surface, its Delaunay
refinement and improvement passes, the nested-surface mode of 2026-10-14
and the gmsh route of 2026-10-15 that replaced it on the application's
path) was removed on 2026-11-08 (see *Shells only* under *Materials and
the structural analysis*); its matched-row loft rule
(`LoftSource::mirror_v` / `mirror_u`) survives in `mesh.hpp` because the
mesh boolean and the panel grids still benefit from it.

## High order panel method (2026-10-25)

**Analysis -> High Order Panel** solves the incompressible flow about the
lofted bodies of the scene with the higher-order panel method of Johnson
(NASA CR-3079), which lives entirely in the core (`panel_integrals.cpp`,
`panel_method.cpp`, `wing_panels.cpp`; see "Known limits" for what of the
report is not there). It is independent of the Kratos route below, which
is untouched.

The dialog (`Dialogs/HighOrderPanelDialog.cpp`) opens with the two-list
body picker the export dialogs use, offering every wing, fuselage, nacelle
and primitive (one row per entity; a boolean result is a
triangle mesh with no sections to spline, and a propeller is left out).
A wing is paneled by `WingNetworks` -- the sections round as a closed
surface with the interior potential held at zero and the sources
prescribed -- with a wake shed along the free stream, which is what
carries the lift. (The dialog's earlier "mean camber surface" option, a
doublet sheet loaded by Cp_lower âˆ’ Cp_upper, was removed 2026-10-28 at
Matt's request: the app integrates Cp on the faceted closed geometry,
and the post-processing has no two-sided path at all. The solver keeps
its sheet support only for the report's thin-wing validation cases in
`panel_method_check.cpp`.) Every other body is a closed source network built by
`LoftNetwork` from the model's `BuildLofts()` -- the same section function
its triangulation comes from, sampled on the loft's own stations and
section corners plus the dialog's "along" and "around" counts, apexes as
rows collapsed to a point (triangular panels), a periodic chain (a
nacelle) closed on a seam, flat panels for a box. Networks are built in
the body's frame and placed as it sits (`AerotelicMeshing::PlaceMesh`),
or for a body with the plane on, built from the loft placed into the world
first.

**Symmetry plane at y = 0** is a checkbox, on by default when a chosen
entity is mirrored or a wing root sits on the plane. On, every network is
solved with its image (`Options::symmetry_y`): a mirrored entity appears
once and the image is its other half; a wing root on the plane gets the
âˆ‚Î¼/âˆ‚n = 0 condition there (the root station is laid in the plane exactly,
`WingPaneling::pin_root_to_plane`: a section is placed normal to the
dihedral curve, so a dihedral slope at the root tilts the root section
and its corners would otherwise stick Â± thickness Â· sin(dihedral) through
the plane -- 0.017 on the P-38 -- cross their own image and blow the root
column up); a body that straddles the plane (a fuselage on the
centreline) is cut at y = 0 and only its y >= 0 half paneled
(`BodyPaneling::half_plane_y`), since paneling it whole would double it
with its image. Off, a mirrored entity's reflected copy is paneled as well
(`MirroredNetwork`: y -> -y, columns reversed to keep the normals
outward). Bodies whose placed bounds overlap are flagged above the picker:
they solve, but a wing root buried in a fuselage leaves panels inside the
other body that are not a wetted surface, so pressures near the junction
are not to be trusted.

Nothing dimensional is asked for: a potential flow is similar at every
speed and density, Cp = 1 - (V/Vâˆž)Â² and C_F = -âˆ® Cp n dA / S_ref, so the
dialog deals in coefficients only, on a reference area (default: the
planform area of the chosen wings, both halves; with no wing the first
body's frontal ellipse) and a reference length for the moments (the first
root chord, or the body's length). A wing and a fuselage, a thousand
unknowns, take a second or two per angle.

**Post-processing (2026-10-26).** The dialog is modeless and tabbed:

* *Set-up* -- the bodies, the paneling, the operating conditions and the
  references. The angle of attack and the angle of sideslip each take one
  value or a comma separated list (`0, 2, 4, 6`); a list in BOTH is
  refused (it would be a grid of cases, not a sweep), and sideslip is
  held at zero for now (the symmetry plane and the mirrored loads assume a
  stream in the plane of symmetry; a non-zero value is refused with a
  note). One case is paneled per angle -- the wake sheds along each
  stream -- and the solves run on a worker thread one after another, the
  status bar counting them; the dialog stays live. A solution-file path
  writes one legacy VTK polydata file per case (`_aoa4` suffixes when
  there are several; SI lengths, as the Kratos file) with `Cp`,
  `doublet`, `source`, `curvature_delta`, `network` and
  `velocity_upper` per panel. The tab's only read-out is a summary
  (panels, unknowns, curvature measure, time); the coefficients live in
  the fourth tab.
* *Surface Fields* (was *Surface Pressure* until 2026-11-28) -- the bodies
  coloured by a field chosen at the top right: Cp on the colour map; the
  TRANSITION FRONT as two colours (blue laminar, orange turbulent, grey no
  estimate) from the skin-friction estimate's per-panel switch; or that
  estimate's local cf on the colour map (`FCase::PanelCf` /
  `PanelLaminar`, filled by Derive when a Reynolds number per unit length
  is given; `FlatPlateFriction` with `per_panel`). The colour bar shows
  the active field's scale (cf auto-ranges from 0 to the value below
  which 98% of the wetted area lies, area-weighted because the small
  leading-edge panels run to cf ~ 1/sqrt(s)); the transition field shows
  a legend instead. Rendered by the engine
  itself through a scene capture (`Widgets/SceneView`,
  `Standalone/AerotelicSceneViewActor`) into a texture the tab shows,
  with the main view's mouse conventions (left-drag orbits,
  right/middle-drag pans, wheel zooms, Home frames). The capture carries
  its own lighting rig fixed to the eye (2026-10-27): a key light along
  the line of sight and four fills from either side, above and below, as
  children of the capture component, so every face the picture shows is
  lit whichever way the result is turned -- the scene's studio rig, fixed
  in the world, left the far side in shadow. The rig is on lighting
  channel 2 alone and the result mesh is put on channel 2 alone, so the
  rig lights nothing in the main scene (channel 0) and the studio rig
  lights nothing of the result. The mesh is
  `Standalone/AerotelicColoredMeshActor`: every non-wake network's corner
  grid with the panel pressures averaged onto the corners, both windings,
  visible to captures only (never in the main view),
  casting no shadow, drawn with `M_AerotelicVertexColor` (lit, two sided,
  base colour from the vertex colour, which the actor linearises --
  vertex streams get no sRGB decode). The colour bar
  (`Widgets/ColorBar`) on the right is clickable: a popup with the
  minimum, the maximum, an "auto range" over every solution (the default,
  so the colours mean the same from one case to the next; the 2nd to 98th
  percentile of the pressures, so the few junction panels of a fin buried
  in a boom, at Cp -100, do not swamp the scale) and the colour map, from
  the core's catalogue (`core/include/aerotelic/colormaps.hpp`: Turbo,
  Jet, Rainbow, Viridis, Plasma, Inferno, Magma, Cividis, Cool-Warm,
  Spectral, Red-Blue, Red-Yellow-Blue, Blues, Yellow-Orange-Red, Hot,
  Cool, Grey, Cubehelix, Twilight; all free tables or formulae,
  subsampled to 33 stops). A stepper at the bottom left moves between the
  solutions.
* *Span Loading* -- a stepper picks the view (another the solution): one
  per wing, then with more than one body *All bodies*. For a wing, on
  the left axis, the lift per unit span over the dynamic pressure, l / q
  = clÂ·c, a length in the project's units (Matt: the distribution itself,
  not clÂ·c / c_ref, "a surrogate scaled by a constant"), against the span
  fraction. No strips (Matt, 2026-10-28: "finite strip widths fall apart
  where the chord goes to zero"): the wing's own network is cut by a
  plane normal to its placed span axis at the centres of 20 bands of the
  semi-span (`kLoadCuts`; since 2026-11-16 never at the root ring or the
  tip cap themselves, where a cut found the cap or nothing), and `CutSection`
  (`core/.../panel_loads.hpp`) intersects the plane with the panels --
  one segment per panel crossed, its ends on the panel's two spanwise
  edges, Cp interpolated along the span between the panel's centre and
  its neighbour's -- and integrates âˆ® âˆ’Cp (t Ã— axis) dl along the
  section's closed outline. That is the force per unit span exactly: for
  a surface parametrised by the cut and the span, n dA = (t Ã— âˆ‚P/âˆ‚y) dl
  dy, and the components normal to the axis do not depend on âˆ‚P/âˆ‚y's
  sweep and taper. Resolved normal to the stream and to the axis -- lift
  for a wing, side load for a fin -- it is plotted as is; a cut at a
  collapsed tip has zero length and carries nothing. Dashed beside it,
  the elliptic distribution of the same integral (`EllipticLoad`: 4 L /
  (Ï€ b) âˆš(1 âˆ’ (2s/b)Â²) over the cuts' extent; the total is the trapezoid
  rule over the cuts), so the two curves enclose the same total lift,
  which the title gives as L / q and C_L. On the right axis
  (`FAerotelicPlotSeries::bRightAxis`, its own range and ticks, its zero
  on the left axis's zero line), the section lift coefficient cl, the
  same load on the chord the planform defines at that station
  (`Planform::ChordAt(eta)`, queried when the case is built -- not the
  twisted section's projection, which read 0.3% short at 4Â° of twist):
  how hard each section works, read against the airfoil's stall margin.
  With the symmetry plane on the image half is cut as well; without it a
  mirrored entity's reflected copy is already there. `StripLoads` stays
  in the core for the tests (its strips sum to the network's force
  exactly, which the cuts are checked against) and the document
  commandlet; the dialog no longer uses it. *All bodies* is l / q of the whole configuration along
  the lateral axis y: every non-wake network's panels -- wings,
  fuselages, nacelles, the images and reflected copies -- summed into
  uniform bins (twice the spanwise count, 16 to 400) by `BinnedLoads`,
  each panel's force spread over the bins its corners' extent overlaps in
  proportion to the overlap (so a fuselage's ring of twelve gives a
  smooth, conservative distribution), resolved along the lift, with its
  own elliptic curve. All plotted by `Widgets/LinePlot`.
* *Forces and Moments* -- six small charts of the wind-axis coefficients
  against the swept angle: C_L, C_D (induced), C_Y; C_l about the stream,
  C_m about the side axis, C_n about the lift axis, about the origin on
  the reference length. With more than one body each chart carries a
  dashed curve per body (its own networks' force and moment, a mirrored
  entity's reflected copy included; the image side is already in the
  network sums) and the total in white. With a single solution a table
  replaces the charts -- the coefficients across, a row per body and
  a Total row down -- with the lift from the wake doublet strength (the
  exact circulation). The drag comes in three columns (2026-11-28):
  C_D,p the pressure (induced) drag of the potential flow, C_D,f a
  flat-plate skin-friction estimate and C_D their sum, followed by L/D
  on that total drag (per body and for the whole). The estimate
  (`tripanel::FlatPlateFriction`) treats every panel as a flat plate at
  its running length from its component's leading edge (a wing's at the
  panel's span station, found per band along the span axis and
  interpolated; a body's at its nose), at its own edge speed:
  Re_s = (Re per unit length)(V_e/V_inf) s, Blasius below the transition
  Re_x (default 5e5, one constant in `core/include/aerotelic/transition.hpp`
  shared with the Section Aerodynamics cue; editable on the Set-up tab),
  Prandtl-Schlichting above, the shear along the surface velocity resolved
  on the stream.
  The Set-up tab asks for the Reynolds number PER UNIT LENGTH (V/nu in
  the project's length unit; default 20 m/s at sea level) so that no
  component's length is presumed. The laminar share of each component's
  wetted area is listed under the table. `tri_panel_check` section 8
  checks the routine on a thin box against the plate laws (laminar within
  8%, the centroid rule under-reading the leading-edge cell; turbulent
  within 3%), the transition fraction, the image, the mask and a swept
  edge followed per band.

`core/tests/panel_loads_check.cpp` checks the strips against the network
force, their order, the chords, the plane cuts (at a strip's centre within
1.3% of the strip's lift per span; integrated over 400 cuts within 2% of
the network's lift; a cut on a station taken once; the cut's perimeter
the section's; none beyond the tip), the binned loads (on the strip edges
they are the strips; the image half mirrors the own half; a strip cut in
two bins gives each half the same share), the elliptic integral and the
colour maps; `panel_p38_check.cpp` and `panel_p38_config_check.cpp` solve
the P-38 of `Projects/p38.yaml` (see "Known limits" for what they guard);
the document commandlet repeats the strip and elliptic checks on the
scene's placed wing. Nothing in the repository can exercise the widgets
(see "Known limits").

## Potential flow on Kratos (2026-10-15)

**Analysis -> Potential Flow (Kratos)** computes the potential flow
around selected geometry and writes the grid and the solution to a VTK
file the user names. The dialog opens with the same question the Boolean
Operation dialog asks -- *which geometry?* -- and the same two-list picker
answers it (every entity, the mirrored half of each mirrored one, every
boolean result); then the free stream, the size of the air around it, and
the solution file.

The route, and where each piece lives:

* `Dialogs/PotentialFlowDialog.cpp` -- the dialog. The chosen operands are
  triangulated with `GetPlacedMeshes` at the surface deflection, which is
  the application's own loft triangulation placed as it sits in the scene.
* `Entity/AerotelicPotentialFlow.cpp` -- the bridge: the bodies as `.tri`
  files, the settings as `job.json`, `tools/potential_flow.py` run in the
  WingDesigner micromamba environment, statistics back as `result.json`.
  The same pattern as the rib mesher (`AerotelicRibGmsh`; the
  tetrahedral mesher, when this was written) and, until 2026-11-08, the
  body structure's MeshLib backend; the process plumbing those three
  shared by copy is now one function, `AerotelicMeshLib::RunJob`, which
  is all `AerotelicMeshLib.h` holds today.
* `tools/potential_flow.py` -- the fluid domain, the solve and the output.

**The fluid domain is the other mesh.** The structural route puts shells
on a body's surface and rib discs inside it; this one meshes the air, so
the domain is a far-field box with the bodies as holes -- the one place
the application still builds tetrahedra, and a CFD mesh, nothing to do
with the structure. The box is triangulated at the far-field element
size and each body goes in as a gmsh DISCRETE surface, through the
`.tri` reader and discrete-surface helpers of `tools/gmsh_common.py`
(shared with `rib_gmsh.py` and `structural_fea.py`; they were
`tet_gmsh.py`'s until 2026-11-08), so gmsh adds interior nodes only: **the wetted
boundary of the fluid mesh is the body's own triangulation**, which is both
what makes the pressures land on the surface the designer sees and the
reason the bodies must not intersect each other (fuse them with a boolean
first). The element size is a distance field off the bodies -- their own
mean triangle edge at the wall, held for twice that, then growing by 0.3
per unit distance to the far-field size. Without the field gmsh grows
straight off the wetted surface and the suction peaks come out smeared.

**The solve** is Kratos's `CompressiblePotentialFlowApplication` over
tetrahedra: one velocity potential per node, grad(phi) = u, written as a
`.mdpa` with generic `Element3D4N` / `SurfaceCondition3D3N` that the solver
replaces with its own. Only the far field gets a process
(`apply_far_field_and_wake_process`, which fixes the potential on the
inflow part of the box from the sign of u_inf . n and applies the flux on
the rest); **the body needs no condition at all**, because d(phi)/dn = 0 is
this formulation's natural boundary condition and that is exactly the
non-penetration wall. `ComputeNodalValueProcess` projects the elemental
velocity and pressure coefficient onto the nodes.

**The output** is one legacy VTK unstructured grid in the same dialect as
the structural analysis writes: the tetrahedra of the air, with
`VELOCITY_POTENTIAL`, `VELOCITY` and `PRESSURE_COEFFICIENT` at every node,
and the bodies' own surface triangles alongside them with cell data
`region` = 1 against the fluid's 0 -- threshold on that in ParaView and the
pressure distribution on the aircraft is on its own, from the same file.

**No wake, so no lift.** This is the non-lifting potential flow: with no
wake surface the circulation around a lifting section is zero. The velocity
field, the suction peaks and the pressure distribution are real; the lift
is zero by construction, and so, by d'Alembert's paradox, is the net force
-- which is why the force the dialog reports is a measure of the
discretisation (as a fraction of the dynamic pressure on the frontal area),
not a load. Kratos does have a 3-D wake operation
(`Define3DWakeOperation`), which needs the trailing edge identified and a
wake sheet shed from it; that is the next step, not this prototype.

**What it was marked against.** `tools/potential_flow_check.py` runs the
real job on a sphere, where the exact solution is known: Cp = 1 -
(9/4) sin^2(theta), from +1 at the stagnation points to -1.25 round the
equator. It checks the wetted boundary encloses the body's own volume, the
tetrahedra fill the box minus the bodies, the far field is undisturbed, the
net force vanishes, and every wetted node against the formula:

      triangles   h        Cp rms error   net force / q*area
        1280      0.150      0.179            3.5e-03
        5120      0.075      0.106            7.0e-04
       20480      0.038      0.065            6.6e-04

The error is fore-aft symmetric and is a uniform 3-4% deficit in the
surface speed, worst where the speed is highest. That is the first-order
bias of the postprocessing, not of the solve: the velocity is constant over
a linear tetrahedron, and a wall node gets the average over the tetrahedra
around it, all of which lie inside the fluid where the flow has already
slowed towards the free stream. It falls off with the element size at the
wall, so **the resolution of the body's own triangulation is what sets the
accuracy of the pressures on it**.

Install, once, into the WingDesigner environment (all at one version):

    pip install KratosMultiphysics KratosFluidDynamicsApplication \
                KratosCompressiblePotentialFlowApplication

## DUST, vortex particle method (2026-10-16)

**Analysis -> DUST (Vortex Particle Method)** writes a complete
[DUST](https://public.gitlab.polimi.it/DAER/dust) case for the chosen
bodies. DUST is Politecnico di Milano's mid-fidelity unsteady solver: the
bodies carry surface panels and the vorticity they shed is carried away
as free vortex PARTICLES, so the wake rolls up and blows back over the
geometry. That is the thing the Kratos potential flow above cannot do --
it has no wake, so no circulation and no lift. This one lifts.

**The dialog writes input files; it does not run DUST.** DUST is a
separate Fortran program with its own HDF5/CGNS/LAPACK chain, all of
which must be built by the same Fortran compiler; keeping it at arm's
length means a case can be written here and run anywhere, and that the
feature works on a machine where DUST is not installed. The dialog's
**Help tab** gives the three commands (`dust_pre`, `dust`, `dust_post`),
explains what each does, and covers how to read the result; the case
folder gets a `README.txt` repeating it.

* `Dialogs/DustDialog.cpp` -- five tabs over the same two-list body
  picker the boolean, export and potential-flow dialogs use: **Geometry**
  (picker, surface deflection, panel count, panel-system size, overlap
  check, trailing-edge detection), **Flow** (free stream, time), **Wake**
  (particles, models, octree), **Output** (case folder, basename) and
  **Help**. Everything derived -- time step, run length, particle core
  radius, particle box, octree -- is shown live as it is edited, because
  the blank-means-automatic fields would otherwise be invisible.
* `core/include/aerotelic/dust_case.hpp`, `src/dust_case.cpp` -- the
  writer. `DeriveDustCase` works everything out and writes nothing (what
  the dialog calls on every change); `WriteDustCase` derives then writes.

**The meshes go out in DUST's "basic" format**: two ASCII files per
component, `<prefix>rr.dat` with a node per line and `<prefix>ee.dat`
with an element per line. DUST's element array is four wide and reads a
zero fourth index as a triangle (`mod_build_geo.f90`: `if (ee(4,i) .eq.
0) nsides1 = 3`), which is exactly what the loft triangulation produces.
The alternative, CGNS, would mean linking the CGNS library into this
application for no gain.

**Element type is DUST's `p`, surface panels** -- and that is not a
choice. Vortex lattice (`v`) and lifting line (`l`) need a structured
chordwise/spanwise mesh, which DUST only builds from its own
`parametric` and `pointwise` inputs, never from a triangle mesh.

**Bodies must not lie on top of one another.** Two surfaces in the same
place give the panel method two unknowns with identical influence: the
matrix is singular and the run diverges on step 1, not gradually. The
everyday way to cause it here is to pick a wing AND its mirror -- each is
a closed body and their root caps are the same wall seen from both sides.
This was found the hard way, by running the generated case: loads reached
1e35 at the first step, while the same two wings pulled half a unit apart
converged normally. The writer therefore hashes panel centroids and
reports bodies found overlapping, and the Geometry tab shows the warning
in amber naming both bodies; the fix is to fuse them with a boolean
operation and select the result. The check only finds surfaces lying ON
each other, not one body poking through another.

**The comparison happens where DUST mounts each body**, blade by blade.
A body's mesh is stored in its own reference frame's coordinates, so a
rotor's blade is hub-local while the airframe is already in world
coordinates, and the two have to be placed before they can be compared at
all. Leaving that out is how a four-propeller aircraft got told that 912
panels of Propeller 8 and Propeller 9 lay on top of each other: the props
are the same model, so their hub-local blades are the same mesh, and the
hubs they actually hang from are 4 m apart. It also hid the real thing --
a blade sitting inside a wing was never compared against it. The same
placement sizes the particle box, which otherwise enclosed an aircraft
with all its propellers piled up at the origin. Blades are compared at
their mounted azimuth only: a blade that sweeps *through* a body further
round is a collision over the run, not a singular matrix on step 1, and
this warning is about step 1.

**Cost is quadratic.** DUST's panel method builds a dense influence
matrix, so the Geometry tab shows its size in MB next to the panel count:
a few thousand panels is comfortable, tens of thousands will not run.
This is why surface deflection matters more here than in an export.

**Derived settings.** The reference length is the model's extent *along
the flow* (a wing's chord, a fuselage's length); the time step is the
time to cross it divided by steps-per-length, and the run lasts that many
crossings. The particle core radius defaults to the mean panel size, the
particle box to the model's bounds plus margin and a long downstream tail,
and the octree is sized to cover that box. Every one of those can be
overridden; zero means "work it out".

**Spinning propellers** (2026-10-17). A propeller given a non-zero speed
on the dialog's **Rotors** tab is written as DUST's own rotor: the frame
is `multiple = T` with `mult_type = rotor`, and DUST is handed **one
blade**, which it replicates `n_blades` times about the axis and spins at
`rot_rate`. That is the form DUST's post-processing is built around.
Everything else still rides reference frame 0, and a propeller left at
zero is written exactly as before -- bodies where they sit.

**This changes nothing in the geometry engine.** Rotational speed is an
analysis setting and is deliberately *not* a property of `PropellerSpec`,
so it is not saved with the project and is forgotten when the dialog
closes. The writer only *reads* three things that were already public:
`GetModel()->BuildMeshes()` for hub-local geometry (`GetPlacedMeshes()`
is that plus the placement), `PropellerModel::BuildMeshes`'s existing
`Blade 1` at azimuth 0, and `GetEntityTransform()`.

Details that matter:

* The blade's mesh goes out in **hub-local** coordinates and the frame
  carries the placement. Writing a placed mesh onto a placed frame would
  apply the placement twice.
* The **spinner stays on frame 0**, placed. It is a body of revolution
  about the same axis, so spinning it would change nothing, and this
  avoids a second multiple frame. `dust_pre` duly reports 0 trailing-edge
  elements for it and 18 for the blade.
* **`rot_rate` goes out negative for a positive RPM** (2026-10-17). A
  positive speed on the Rotors tab must drive the blade *leading edge*
  first, and the blade's own geometry decides which way that is:
  `PropellerModel::BuildMeshes` turns the blade -90 degrees about y,
  carrying the wing's chord (leading edge at low x, since +x is aft) onto
  local **+z**. So the leading edge sits at low z and the blade has to
  travel towards -z -- while a blade at radius r along +y under rate w
  about +x has `v = (w,0,0) x (0,r,0) = (0,0,+w*r)`, which points at -z
  only for `w < 0`. Written positive, as it was at first, every propeller
  in the case turned trailing-edge first. Measured on the Zipline P2
  blade to be sure: the chord-perpendicular thickness 15% in from each
  end is 3:1 in favour of the low-z end at every span station, with a
  textbook twist of 60.9 degrees at the root falling to 13.9 at the tip.
  The sign lives in `DustDialog.cpp` and nowhere else -- the writer takes
  it as given, `dust_case.cpp` only ever reads `fabs(rot_rate)` for the
  time step, and no geometry depends on it -- so the whole convention is
  one negation at the one place that knows the propeller's handedness.
  That reasoning is for a **positive-spin** propeller. A negative-spin
  one (`PropellerSpec::spin_direction`) is that blade reflected in `z`,
  so its leading edge sits at high `z` instead of low and it has to
  travel towards `+z`: the sign flips back. The two flips are
  independent and compose -- a mirrored negative-spin propeller gets
  both and ends up back where it started, which is right, since each
  reversal reverses the hand.
* A **mirrored** propeller turns the opposite way and its placement
  contains a reflection, which cannot be a DUST orientation matrix
  (determinant -1). Writing M for the reflection, `M*R = (M*R*M)*M`: the
  proper rotation `M*R*M` becomes the frame and the leftover `M` is
  folded into the blade's own coordinates, with `rot_rate` negated. That
  negation is right for two reasons that agree: a reflection turns a
  rotation around, `M*R_x(t)*M = R_x(-t)`, and the reflected blade spans
  -y with its edges still where they were in z, so `v = (0,0,-w*r)` and
  the sign it needs flips back.
* `orientation` is read by DUST with a Fortran `reshape(...,(/3,3/))`,
  which fills **column major**, so the nine numbers are the frame's x, y
  and z axes -- the transpose of the row-major spelling.
* `n_dofs` is **required and has no default**; zero is right for a rigid
  propeller. Omitting it lets `dust_pre` pass and makes the *solver*
  refuse the case, because the preprocessor never reads `References.in`.
* The derived time step now resolves the **rotation** as well as the
  flow: `DustCaseOptions::degrees_per_step` (5 by default) caps how far
  the fastest blade sweeps per step, and the step is the smaller of that
  and the flow-crossing one. On the P-38 propeller at 2400 rev/min that
  took the step from 15.6 deg/step to 5, i.e. 72 steps a revolution.
  Zero disables the rule. The panel count also counts a blade once per
  blade, since DUST replicates it -- otherwise the dense-system estimate
  would be out by a factor of `n_blades`.

`References.in` still carries a commented-out template for a hand-written
moving frame, for motion the dialog does not offer.

`core/tests/dust_case_check.cpp` (97 checks) covers the file set, the
`ee`/`rr` formats down to the zero fourth index and 1-based node indices,
the derived-versus-written agreement, the octree covering the particle
box, the overlap detection, and the refusals. **It was also validated
against the real solver**: the generated case runs through the DUST built
at `C:\Users\Matt\dust-install` -- `dust_pre` detects the trailing edge
(30 elements on a default wing), `dust` solves 321 steps in 61 s, and
`dust_post` produces the VTK series and load tables.

## The Transform dialog (2026-10-22)

**Translation and Rotation have a tab each**, and the Rotation tab leads
with an **Approach** choice -- *Axis and angle* or *Euler angles* --
which switches the fields below it. The approach is not dialog state: it
is `Placement::euler.used`, the entity's own record of how its rotation
was authored, so re-opening the dialog (or the project) comes back to
the approach it was left on. Switching never moves the entity; each
approach opens on the rotation already in effect, expressed its way.

### Surface anchors (2026-12-03; every parameterised body a target, 2026-12-08)

The Translation tab can tie each component of the translation to a point
on ANOTHER entity's surface: tick X, Y or Z, choose the source body and a
(u, v) on it -- picked on the small 3D view or typed -- and that component
follows the point as the source reshapes (`placement.anchor` in the file;
the translation is derived at load, in the dialog and when the optimiser
re-opens the project). (u, v) are the body's own surface parameters, so
they survive a remesh and a resize: a wing's (span fraction, chord-curve
parameter); a fuselage's, a nacelle's or a lofted nacelle's (length
fraction, around); a primitive's (fraction along x, angle round x as a
fraction of a turn: +y 0, +z 0.25, -y 0.5, -z 0.75 -- `AssignAxisParameters`
in structure_plan.cpp, carried on an otherwise empty plan that builds no
layers). Which bodies may be targets is decided by the plans themselves
(`CanAnchorToSource`: any plan with parameters), so propellers and boolean
results, which carry none, are not. Any non-derived entity can be the
driven one; my_drone ties its wing and booms to the fuselage, the HT to the
VT and the cowlings to the booms, and the wing's anchor u is one of its
optimisation's design variables.

### What was wrong with it

The dialog kept no state of its own: every edit read the placement back
out of the actor's `FQuat`, changed one field and wrote the quaternion
again. A quaternion holds a rotation, not the parameters that describe
one, so two things the dialog had to keep did not survive the trip.
(The dialog has since gained state of a different kind: a draft
placement, held until Apply -- see *Apply in the design panels and the
Transform dialog* below.)

* **An axis set while the angle was zero was lost.** `ApplyPlacement`
  stored `FQuat::Identity` for a zero angle, and reading that back gave
  UE's fallback axis from `FQuat::GetRotationAxis()` -- so every axis
  field repainted as X = 1 whatever had been typed, and setting the axis
  before winding the angle on was impossible.
* **A typed axis was rescaled.** The round trip normalised it, so typing
  `1` into Z beside an existing X axis read back as 0.707, and the axis
  rows were clamped to -1..1, which blocked honest directions like
  `(0, 2, 1)` as well.

### Storing the placement instead of re-reading it

`AAerotelicEntityActor` now **stores** `aerotelic::Placement` and derives
the actor transform from it (`ApplyPlacement`), never the other way
about; `GetPlacement()` returns what was authored and
`GetEntityTransform()` -- what the feature tree places geometry with --
reads the same stored values. Normalising was never needed anyway: both
`gp_Dir` in `core` and `FQuat` here normalise for themselves. A
zero-length axis is now treated as no rotation in `Place()` and in
`GetEntityTransform()` rather than reaching `gp_Dir`, which throws on a
null direction. The axis rows have the same wide bounds as every other
field, since an axis is a direction and not a unit vector.

### The Euler approach

A rotation can instead be authored as three turns in sequence: **Order**
picks which axes and in what order, **Axes** whether each turn is about
the axes the earlier turns already moved (*Moving (intrinsic)*, the
aircraft convention) or about the fixed world axes. `EulerMatrix`
composes the three
single-axis matrices -- intrinsic post-multiplies, extrinsic
pre-multiplies, which is why intrinsic Z,Y,X is extrinsic X,Y,Z
reversed -- and `AxisAngleFromMatrix` reduces the product to the one
axis and angle it amounts to. **Nothing downstream knows Euler angles
exist**: `rotation_axis`/`rotation_deg` remain the whole rotation for
the feature tree, the mesh paths and every older reader of a project
file.

What is stored beside them is only authoring provenance:
`Placement::euler` (`used`, `intrinsic`, `order`, `angles_deg`),
serialised as an optional `rotation_euler` block under an entity's
`placement`. It has to be stored because a matrix does not decompose
into a triple uniquely -- and not at all at gimbal lock -- so the three
numbers could not be recovered to re-open the dialog on. `used` is the
Approach choice: with it set, `SyncPlacementRotation` derives the axis
and angle from the triple on every edit and on load (so a hand-edited
`rotation_deg` beside an Euler block cannot disagree with the angles),
and the "Composes to" read-out shows what they amount to. Under the
axis/angle approach the Euler rows would show `EulerAnglesFromMatrix` of
the current rotation -- one valid decomposition, not three zeros beside
a live rotation -- which is what switching approach adopts. Changing
Order or Axes keeps the three numbers and turns the entity differently:
the user is declaring which convention they are in.

`feature_tree_check` covers the composition (orthonormal, det +1, equal
to the three matrices multiplied by hand, the intrinsic/extrinsic
equivalence), known values (a 90-degree roll from Z,Y,X `(0, 0, 90)`;
fixed-axis Z90 then X90 as 120 degrees about `(1, -1, 1)/sqrt(3)`), the
axis+angle round trip at 0.5, 45, 90, 179.5 and 180 degrees, and
decompose/recompose over all six orders in both frames including two
gimbal-locked sets. `project_yaml_check` covers the `rotation_euler`
round trip and that an axis survives storage un-normalised at zero
angle; the document commandlet covers the same three promises through
`ApplyPlacement`/`GetPlacement` on a real entity.

## Apply in the design panels and the Transform dialog (2026-10-22)

Until now every design panel wrote straight into the entity's live model
and called `RefreshProxy()` on each edit -- per keystroke on the wing
tabs, per commit on the others -- and the Transform dialog applied each
field as it was committed. Every edit therefore rebuilt the entity, then
every boolean over it; and the lattice over those was deliberately
excluded from that chain, because a generation that takes seconds cannot
run on every keystroke. The visible symptom was the one that prompted
the change: edit the fuselage's Ï-upper curve, and the boolean over it
follows but the lattice filling that boolean does not.

The paradigm is now **edit a draft, Apply on a button**, in both places.

* **Design panels edit a draft.** `MakeEntityDesignContent` clones the
  entity's model (`UAerotelicDocumentSubsystem::CloneEntityModel`: the
  spec round-trip copy/paste and save/load take, so the copy is
  independent and the panel's curve editors can hold pointers into it)
  into a `FAerotelicDesignDraft` owned by the panel, and every
  `Build*DesignContent` is handed that draft and an `OnChanged` that
  only marks it dirty. Nothing in the scene changes as fields are typed
  into or poles dragged. The panel ends in a footer -- a status line,
  **Revert** and **Apply**, both enabled only while the draft is dirty.
  Apply (`ApplyEntityModel`) builds a fresh model from the draft's spec
  and swaps it in with `AAerotelicEntityActor::ReplaceModel`, which
  keeps each body's display state by role and, if the draft refuses to
  build (a wing with a negative chord), puts the old model back and
  reports why; the draft stays as typed so it can be fixed. Revert drops
  the draft and rebuilds the panel on a fresh clone. A Rename in the
  scene tree after the clone is kept: Apply writes the entity's current
  name into the spec. Switching selection keeps each panel's draft (the
  panels were already kept per entity); deleting the entity drops it.
* **The Transform dialog edits a draft placement** the same way: its
  fields read and write a `Placement` owned by the dialog's widgets (it
  is modeless, so the state lives in the widget tree), kept in step with
  `SyncPlacementRotation` so the Euler rows, the axis fields and the
  "Composes to" read-out agree as they did when every edit was applied;
  Apply calls `ApplyPlacement`, Revert re-reads the entity's placement.
* **What follows an Apply is one queue, drained one item per frame.**
  Boolean results used to subscribe to `OnGeometryChanged` themselves and
  rebuild synchronously inside the broadcast -- so a chain of booleans
  rebuilt the second one twice (once from the first's nested broadcast,
  once from the entity's outer one), and the whole chain ran inside the
  Apply click with no repaint. Lattices were excluded from that chain
  altogether. Now the document subsystem alone subscribes: it queues
  every boolean result and generated body structure (the lattices, when
  this was written) that `DependsOn` the changed entity
  (directly, or through a boolean target), walking `Entities` so the
  queue is in build order, and a core ticker rebuilds one item per tick.
  A boolean goes as soon as its turn comes; a structure generation
  (seconds of work)
  waits until 0.3 s have passed since the last queueing, so one Apply
  that changes an entity and then the booleans over it regenerates the
  structure over those once, and an Editor gizmo drag does not regenerate
  it every frame. `ApplyEntityModel` queues explicitly as well, since a
  commandlet's `RefreshProxy` builds and broadcasts nothing;
  `FlushPendingRebuilds` drains at once, which is what the test uses.
  Generation failures are reported in one message box and the layers left
  as they were.
* **The status bar's rebuild bar** (`SAerotelicMainShell::BuildStatusBar`)
  is a thin progress bar at the left of the bottom border, directly under
  the scene tree (the status text sits to its right), full while nothing
  is waiting. An Apply counts the entity itself as one parameterisation
  rebuilt and each queued boolean or structure generation as one more, so the bar
  drops to `done / total` and fills back as the queue drains, one step
  per frame. It is a count, not a timing: every parameterisation is one
  step whatever it costs, nothing is measured, and the only cost is one
  float read per paint (`GetRebuildProgress`).

The document commandlet covers the draft's independence before and after
Apply, that Apply gives the entity a fresh model (neither the old one nor
the draft), the wing's parameters surviving the spec round trip, that a
boolean result has no draft, the boolean and the generated structure over
the sphere (the lattice, when this was written)
being queued (the bar at one third) and rebuilt by the flush (the bar
full), and the structure regenerated over the sphere as changed.

## Mass properties (2026-10-22)

Two pieces, joined by one setting per parameterisation.

**Scene tree > Material Properties** (`MainShell/AerotelicMaterialDialog`;
it was "Mass Properties" for a few hours on 2026-10-22) on any row,
derived ones included, sets what that entity is made of --
`Placement`-style, stored on the actor (`AAerotelicEntityActor::MassSpec`)
and written with it as `mass: {asserted: <total>}` or
`mass: {material: {name, density, youngs_modulus, poisson_ratio,
allowable_stress}, skin_thickness: <t>}` on the entity or boolean (and,
until 2026-11-08, a lattice; absent means unset, so older files read unchanged; the interim
`mass: {density: <rho>}` reads as a custom material with only a density;
`skin_thickness` is written only when positive). *An asserted mass*
states the total; when weighed it is spread uniformly over the surface
as a thin shell, with the centre and inertia integrated over that
surface. *A material* weighs the entity as a uniform solid, its density
times the volume its closed surface encloses, and is what Analysis >
Structural analyses with; see *Materials and the structural analysis*
below. *A material with a skin thickness* (2026-10-31; the dialog's
"Skin thickness, 0 = solid", in the project's length unit as typed, never
converted) makes every solid body the parameterisation produces a skin of
the material that thick: its material volume is the surface area times
the thickness, its mass the density times that, spread over the surface
as a thin shell (`aerotelic::SkinMassProperties`) -- open surfaces
included, so a zero-thickness skin no longer has to be asserted. The
report's Note column says "skin t thick" on such a row. The same figure
is what the structural analysis gives its skin shells (since 2026-11-08
the skin thickness is also a per-body attribute -- see *Per-body
structure*; until that evening it was also what the structure's
generation hollowed the entity by).

**Generated structures weigh as shells (2026-11-08, late).** A body whose
structure has been generated weighs by its layers, one report line each,
and every layer is a THIN SHELL of its own material and thickness --
density x area x thickness, `SkinMassProperties` -- the Skin on the
body's own placed surface (the Skin layer has no mesh; the body's surface
is the skin), each Ribs layer on its placed discs. The Note says "skin t
thick, <material>" or "rib shells t thick, <material>", and "generated
before the body's last change" when the layers are stale. Until that
evening the layers were closed solids (the hollowed skin, the rib slabs)
weighed by enclosed volume; the shell rule is the one the structural
analysis uses, so the mass report and the solver agree by construction.
The overlap of rib and skin along the rims and the skin's area taken on
the outer surface are counted twice and over respectively, by a few
percent at most -- accepted, see *Structure as shells: no offset
surfaces*. An asserted mass still stands in for all of it.

**Inheritance, and no defaults (2026-10-31, Matt's three rules).** A
parameterisation's Material Properties are the one source of what it is
made of. A DERIVED entity -- a boolean result (and, until 2026-11-08, a
lattice) -- carries no
`mass:` of its own (an older file's is ignored on load, none is written)
and has no Material Properties menu: it inherits. From 2026-10-31 a
boolean result inherited its FIRST operand's whole setting, recursively
(`GetEffectiveMassSpec`, `GetMassSpecSource`, both gone); from
2026-11-08, when the structure moved onto the bodies, its bodies owned
theirs (a regression for booleans, corrected 2026-11-20); since
2026-11-20 it inherits PER PIECE OF SURFACE from the operand body each
piece was cut from -- see *A boolean result inherits its operands'
skins*. Every analysis reads the effective spec: the mass report
("inherited from X" in the Note), the structure's generation (each
body's skin at its own thickness; until 2026-11-08 late, each body
hollowed by it) and the structural analysis. There is no global
default anywhere (the lattice dialog of the time had no thickness field:
the list under the parameters showed each chosen body's figure and named
one that lacked it, which the generation refused by name), and the
document commandlet checks the sphere's structure is generated from its
own 0.05 skin (the Skin layer's volume its area times 0.05) and
that a wing without a material is refused.
The dialog shows the entity's enclosed volume, surface area, whether the
surface is closed, the material volume (enclosed, or area times
thickness) and what the current setting would weigh, so the zero a
zero-thickness skin encloses is on screen before anyone wonders why.
Since 2026-11-07 the dialog only PICKS a material (one list: not set, an
asserted mass, every material of the library) and takes the thickness or
the mass; the figures themselves are defined under Model > Material
Properties -- see *The Model menu and the material library* below.

**Analysis > Mass Properties** (`Dialogs/MassPropertiesDialog`) picks
bodies with the shared two-list picker, meshes each at the chosen
tolerance (the STL tolerance, 2e-3 by default) and reports a table: one
row per component and, under a rule, the assembly; the columns the mass,
the three components of the centre of mass, the three moments Ixx, Iyy,
Izz and the three products Ixy, Ixz, Iyz -- the six independent entries
of the tensor about that component's own centre (the assembly's about
the assembly's centre, each body's tensor carried there by the
parallel-axis theorem and summed). An entity with no setting keeps its
row with dashes and the reason rather than being counted as zero; a body
weighed by density whose surface is open is kept but flagged in its Note
column, since its enclosed volume is not well defined. A multi-body
entity (a propeller) shares an asserted mass between its bodies by area;
a mirrored half is a second part and carries the whole mass again. The
report is text: shown in the dialog, copied, or saved beside the project.

The integrals are `core/include/aerotelic/mass_properties.hpp`, OCCT-free
so a boolean result -- which has no B-rep solid -- weighs the
same way a wing does, and a generated layer (an open shell) by the same
code's area rule: every triangle and the origin make a tetrahedron
whose signed volume, first moment and second-moment matrix add up over a
closed surface to the body's (the divergence theorem one simplex at a
time; the one simplex formula serves the shell with area/12 in place of
volume/20), and the tensor is `tr(S) 1 - S` moved to the centre by the
parallel-axis theorem run backwards. `PrincipalInertia` is a Jacobi
eigen-solve. `mass_properties_check` (73 checks) holds the box solid and
the box shell to their closed forms to 1e-9 -- the shell against six
plates carried in by the parallel-axis theorem, a different derivation --
a single triangle to `m(a^2+b^2+c^2)/36`, the sphere and cylinder to
their analytic values within the tessellation's own error, translation
and rotation invariance (principal moments unchanged, principal axes the
turned body axes), and two unit cubes combined against the 2x1x1 box they
make. The document commandlet weighs real entities: a sphere by density
against the model's exact volume, an asserted fuselage and its mirror,
an unset wing left out and named, and the settings through save/reopen.

## Units (2026-10-22)

Every number typed into a parameterisation is unit-agnostic to the
geometry: a wing with a span of 12 is the same shape in feet or metres.
What the units decide is what those numbers MEAN when they leave the
geometry -- for a mass report, a STEP file, or an analysis code that
computes forces. **Model > Units** sets them per project, length and
mass chosen separately (metres / millimetres / feet; kilograms /
pounds-mass), time always seconds; the status bar shows the three.

Two rules, both deliberate. **Nothing is converted when the setting
changes**: every typed length, mass and density keeps its value and is
read in the new unit from then on (the menu says so, out loud, when there
is anything in the scene to be re-read). And **everything handed to an
analysis code is converted to SI first**, from the two base units --
density as mass/length^3, speed as length/s, pressure and viscosity as
mass/length, inertia as mass length^2 (`core/include/aerotelic/units.hpp`,
with the exact definitions 1 ft = 0.3048 m, 1 lbm = 0.45359237 kg). No
compound unit is ever chosen on its own, so the system cannot be
inconsistent, and because the codes get kilograms no slug ever appears:
the user types lbm, and lbm/ft^3 straight from a materials table.

Where the setting reaches:

* **The project file**: `units: {length: m, mass: kg, time: s}`, first in
  the file and always written, the defaults included, so a reader sees
  what the numbers mean. Absent on load means metres and kilograms --
  what every project before the key existed was taken to be. A length
  or mass unit the application does not offer, or a time unit other than
  seconds, is refused rather than misread.
* **Mass Properties**: the per-entity dialog labels its mass and density
  fields and its volume/area read-outs; the report's header names the
  system and its second header row gives each column's unit. The
  integrals themselves are done in project units and stay there.
* **STEP export**: the file now DECLARES the project's length unit
  (`write.step.unit` = M, MM or FT, passed to `aerotelic_step_writer` as
  `--unit`) and the geometry is written as it is, so CAD opens it at the
  right size. Before this nothing set it and every export left declared
  in OCCT's default, millimetres, whatever the project was drawn in.
  STL and VTK are unitless by format and stay in model units.
* **Potential flow and DUST**: the dialogs' fields are in project units
  with the unit on each; at Solve / Write the bodies are scaled to
  metres and the stream (speed, density, speed of sound, pressure,
  viscosity) converted, so the solver and the case are SI. DUST's
  derived step and run length are a length over a speed and come out
  the same either way, so what the Time tab shows still holds. The
  dialogs' SI defaults (1.225 kg/m^3, 340 m/s, ...) are converted the
  other way on opening, which is what keeps 1.225 from sitting in a
  lbm/ft^3 field and reaching the solver as 19.6 kg/m^3. Results come
  back in SI; lengths, speeds and areas are shown in project units
  again, forces stay in newtons and say so -- a force in lbm ft/s^2 is a
  poundal, which nobody wants.

`units_check` covers the factors, every compound factor against the base
ones, the sea-level air figures each system will show, the name
spellings both ways and the refusals (inches, slugs, minutes);
`project_yaml_check` the round trip, the key coming first, the absent
key, and the refusals on load; the document commandlet sets feet and
pounds, saves, reopens, and reads the file's `units:` line.

## Scale: a replica of the full-scale aircraft (2026-11-03)

The parameterisations are always the **full-scale aircraft**: a wing's
span is the real wing's, a fuselage's length the real fuselage's, and
that is what every panel edits and every project file saves. **Model >
Scale** sets the *model scale* -- the size the vehicle is BUILT at as a
fraction of the size it is drawn at -- so a 1:4 replica is the same
project with the scale at 0.25, and nothing in any parameterisation
changes. A radio per common model scale (1:1, 1:2 ... 1:72) and
*Custom...* for any other number (a double-size model is 2). The status
bar's units readout gains ", 1:4 scale" while the vehicle is not full
size.

How it is done: the document holds one number
(`UAerotelicDocumentSubsystem::GetModelScale` / `SetModelScale`) and an
entity actor's transform is its FULL-SCALE placement under that scale --
the translation multiplied by it and a uniform scale of it
(`AAerotelicEntityActor::ApplyPlacement`). The backend's placement
transform carries it the same way (`feature_tree.hpp EntityTransform::
scale`, `Place(..., scale)`: the solid scaled about the origin, then
rotated, then translated by the scaled translation). So everything that
reads placed geometry is the replica's without knowing it: the viewport,
the mirrors, `GetPlacedMeshes` / `GetPlacedBounds` / `GetPlacedShape`,
the boolean results and the body structures generated over them, STL / STEP / 3D PDF
export, mass properties, the FEA, the potential flow, the panel method
(its default reference area and length are scaled with the wing) and the
DUST case (a spinning propeller's hub-local blade and radius are scaled).
Setting the scale re-places every entity, which rebuilds the booleans and
regenerates the body structures as a Transform dialog's Apply does, and reframes
the view. The Transform dialog and the design panels keep showing the
full-scale numbers, which is what they are.

**Not scaled, on purpose**: the materials -- a skin thickness and a
density are what the replica is to be built FROM, so a 1:4 model with a
2 mm skin weighs its area at 2 mm, and the stresses and strains the FEA
reports are the replica's under its own loads; the structure's build
figures -- skin thickness, rib thickness and height -- stay as set and
the structure regenerates over the smaller bodies (rib start and spacing
are geometry and scale with the body; while there were lattices their
cell size stayed as set too, so a 1:10 replica at the same cell had a
thousandth of the cells); and the units -- a 1:4 replica of a vehicle drawn in feet is in
feet. Every flow quantity with a length scale in it (Reynolds number, the
forces at a given speed) is the replica's.

The project file: `scale: 0.25` between `units:` and `entities:`,
written only when the vehicle is not full size so a 1:1 file reads as it
always did; absent on load means 1; anything but a positive number is
refused on load and on save. The Python app does not know the key and
ignores it (it reads `entities`, `booleans` and `lattices` by name).

`feature_tree_check`: `Place` at 1:4 scales a box's volume by 1/64 and
its centre by 1/4, 1:1 is the identity, zero and negative are refused, an
`EntityTransform` built from the seven placement numbers is full scale.
`project_yaml_check`: the key absent at 1:1, written and read back at
0.25 with the full-scale parameterisation and placement beneath it, the
refusals. The document commandlet sets 1:4 on the scene: the wing's
parameterisation and authored placement unchanged, the actor at a quarter
scale a quarter as far out, the feature-tree transform carrying the scale
with the full-scale translation, the placed bounds, meshes and OCCT solid
a quarter the size, the sphere's skin mass 1/16 (area) with its thickness
as typed, the boolean and the structure over the sphere (the lattice,
then) queued and rebuilt; saves, finds
`scale: 0.25` in the file, reopens, and finds the replica as it was.

### What the model scale broke, and the fixes (2026-11-03, evening)

A replica a fraction of a unit across found every depth-related constant
in the renderer and every coordinate in the FEA dialog assuming the
vehicle was its full 6 to 16 units. Fixed:

* **Clipping.** The near clip plane was the engine's one global value
  (`NearClipPlane=0.5` in DefaultEngine.ini, still there as the fallback)
  and the camera could come within 0.05 units of its focus, so a 1:40
  replica framed behind the near plane and vanished, and any replica
  clipped a few wheel notches in. Both are now proportional: the near
  plane sits at 0.2% of the camera's distance to its focus
  (`AAerotelicCameraPawn::CalcCamera` sets the view's own near plane;
  the dialogs' picture views set the capture's custom near plane the
  same way) and the camera may come no closer than 0.1% of the radius
  last framed (`SceneRadius`). The far plane is the engine's infinite
  reversed-Z one and needed nothing.
* **Edges floating off the surface.** M_AerotelicWire nudges its lines
  0.02 world units towards the camera -- 15% of a 1:72 replica. The
  entity actors and the result meshes now set the material instance's
  `EdgeOffset` to 0.15% of the placed diagonal, after every rebuild and
  every move or rescale (`ApplyEdgeOffset`).
* **The ground grid** had a half-unit floor; its floor is now the
  content's own size.
* **The FEA pictures framed once per dialog**; every Build and Apply
  reframes them now (the panel-method picture reframes on every solve).
* **FEA coordinates are typed FULL-SCALE**, as the parameterisations are:
  a support plane's value and tolerance and a point force's position are
  divided by the model scale on the way into the request, whose mesh is
  the replica's; the captions show full-scale figures back and say so;
  the field labels read "(full scale)" while a scale is set. Forces,
  pressures, thicknesses and the load factor are untouched by scale.
* **"At the mesh's minimum / maximum" has an "Of" choice**: the whole
  mesh, or one picked body. Before, the extreme of all chosen bodies
  decided, so a body that stuck out furthest captured a support meant for
  another and everything else was dropped as floating. The pre-processor
  resolves the plane against that body's nodes (`FSupport::Body`,
  `FRegion::Body`), falls back to the whole mesh and says so if the body
  has none, and the dialog hands the solver the resolved value (the
  script only knows the whole mesh), so the two fix the same nodes.
* **A point force that snaps further than a mesh edge is flagged**: the
  pre-processor records the snap distance (`FPointLoad::SnapDistance`,
  `SnapIsFar` against the median edge); the Loads caption prints the
  point asked for, the distance and the warning, the Apply status counts
  them, and Solve asks before running on one.
* The smoke run's default skin thickness is one percent of the full-scale
  extent, not the replica's.

The document commandlet's beam step now also checks the snap distance (a
point 3 above the top face snaps 2.5 to it and is flagged; the tip loads
are not), the per-body minimum (body 0's is the beam's root; a body with
no nodes falls back and is flagged).

## Materials and the structural analysis (2026-10-22)

**A material is a property of the stuff, not of the units.** The
presets (since 2026-11-07 the rows of `core/data/materials_presets.yaml`,
public-domain sources only -- see *The split, and presets as YAML* under
*The Model menu and the material library*; as first written,
`core/include/aerotelic/materials.hpp` carried 2024-T3, 7075-T6,
6061-T6, Ti-6Al-4V, 4130, 17-4PH, AZ31B, quasi-isotropic CFRP and GFRP,
spruce, a PMI foam; since 2026-11-06 the 3D-printing polymers too --
seven photopolymer resins of SLA / LCD printers (Formlabs Grey, Clear,
Tough 2000, Durable, High Temp, Rigid 10K; Siraya Tech Blu) at their
data sheets' post-cured figures, seventeen Anycubic LCD / DLP resins at
the conservative bounds of their data sheets' ranges (lowest modulus
and strength, highest density), and ten FDM thermoplastics (PLA, PETG,
ABS, ASA, polycarbonate, nylon, two carbon-filled nylons, ULTEM 9085,
PEEK) at their data sheets' as-printed figures along the layers, with
the caveat in `materials.cpp` that a printed part is weaker across its
layers and that the allowable is the sheet's yield or tensile strength)
and every custom material are SI -- kg/m^3, Pa --
whatever the project is drawn in; the Material Properties dialog shows
them in the project's units and converts back on edit, and the analysis
bridges hand them on as they are. Picking a preset copies its figures in
with its name; editing a figure makes the material "Custom" (by the
numbers: a figure typed back to the preset's is the preset again). The
project file writes the figures beside the name so a later change to a
preset cannot reach into saved projects. Because stress is a force per
area it is its own unit -- lbm/(ft s^2) would be a poundal per square
foot -- so **Model > Units** gained a *Stress* choice (Pa, MPa, psi,
ksi; `stress:` in the file's `units:` line) that Young's modulus, the
allowables and every reported stress use.

**Analysis > Structural (Kratos FEA)** (`Dialogs/StructuralFeaDialog`,
`Entity/AerotelicStructuralFea`, `Entity/AerotelicFeaModelBuilder`,
`tools/structural_fea.py`) is a linear static analysis of the chosen
bodies as SHELLS -- skin shells on each body's own grid, rib shells on
the discs of its plane networks -- on KratosMultiphysics'
StructuralMechanicsApplication, run as a
separate process in the WingDesigner environment like the potential flow
(`pip install KratosMultiphysics KratosStructuralMechanicsApplication
KratosLinearSolversApplication scipy`). Everything the solver sees is SI:
the mesh scaled by the length unit, the materials as they are, loads in
newtons and pascals; the dialog converts the results back. Since
2026-11-08 there is one model, shells (see *Shells only* below). As
first written, when bodies were lattice-filled, there were two models of
the same part, chosen in the dialog; both are gone and stay here as the
record of what was measured:

* **Shells over a homogenised lattice core (the default 2026-10-30 to
  2026-11-08; removed).**
  The skin / core tetrahedra below ran to 609k on p38a's airframe --
  millions of degrees of freedom at second order -- and the count was the
  SKIN: one tetrahedron thick on an offset remeshed at two skin
  thicknesses, promoted to 10 nodes so as not to lock. So the skin is now
  shells and the core a homogenised continuum. The core is tetrahedra
  bounded by the body's OWN surface at the lattice cell size
  (`FAerotelicLatticeModel::GetStructuralTetMeshes`, gmsh with no offset
  surface at all), carrying the lattice's homogenised 6 x 6 elasticity
  tensor through Kratos's `UserProvidedLinearElastic3DLaw` and its
  effective density; the skin is a shell element on every one of those
  surface triangles with the skin thickness as a property
  (`ShellThinElementCorotational3D3N`). The shells sit on the outer
  surface and the core fills the whole body, so they overlap by the
  skin's volume: the core is far softer than the skin, so the overlap's
  stiffness is nothing, and the core density is reduced by the overlap's
  share so the mass and the inertial load are the part's. First-order
  tetrahedra are fine, the bending problem being the shells'. The pressure
  still maps face for face, the shells being the wetted triangles. The
  lattice row's material is the BASE material its struts or walls are
  printed in, as Mass Properties already reads it (density times the
  lattice body's actual volume); the effective figures are computed.

  *Homogenisation* (`tools/homogenize.py`, removed 2026-11-08; after
  Andreassen & Andreasen
  2014, extended to 3-D voxels of any aspect): one period of the lattice
  field is voxelised at the voxel centres (`aerotelic::SampleUnitCell` --
  the cubic cell for TPMS and struts; for a honeycomb one period of the
  cross-section, a x 2h for the triangular lattice of a Hexagon or
  Triangle, by two voxels along the prism axis where the field does not
  vary), each solid voxel a trilinear hexahedron, the nodes numbered
  periodically so the cell has no boundary, the six unit macro strains
  applied as equivalent nodal forces, one sparse factorisation (scipy's
  SuperLU) for the six right-hand sides, three translations pinned, and
  the tensor read off as the strain energy of the corrected fields. The
  result depends on the voxel pattern and the base material alone, not on
  the cell size, so one homogenisation serves every body the lattice
  fills (and is cached under the user's temp folder by the cell's bytes
  and the material). 32 voxels across the cell by default: the gyroid
  takes ~16 s there, the octet 3 s. Checked (`tools/homogenize_check.py`)
  against what has a closed form: a solid cell returns the base tensor
  to rounding; a prismatic cell attains the Voigt bound along the prisms,
  E_z = rho* E, exactly; a square honeycomb's in-plane modulus is (t/l) E
  within 8%; a grid of bars (a/l)^2 E within 10% and cubic; a regular
  hexagonal honeycomb's in-plane modulus is Gibson & Ashby's 2.3 (t/l)^3 E
  within 8%; the octet is stretch-dominated near rho*/9 (Deshpande, Fleck
  & Ashby), the BCC bending-dominated at 5% of rho*, the gyroid network
  between (E/E_s = 0.07 at rho* = 0.30) and cubic.

  *Micro stress.* The von Mises a homogenised element reports is the
  average over a cell; the struts carry more. The same six solves give
  every voxel's stress per unit macro strain, from which come a
  conservative scalar bound (the largest ratio of peak voxel von Mises to
  the Frobenius norm of the macro stress over 2000 sampled strain
  directions, 20-60 for the lattices here, 240 for a thin-walled
  honeycomb in plane) and the influence tensors of the voxels that set
  that peak in any direction, the *critical set*, against which the
  solver evaluates each core element's OWN strain state. The core's
  margin is the base material's allowable over that estimated strut
  stress; the smeared figure is reported beside it. Homogenisation
  assumes the core is several cells thick, which a trailing edge is not:
  the error there is local.

  *Which shell element*, measured rather than assumed, and still the
  reason the thin triangle is the one in use
  (`tools/structural_fea_check.py`, a sandwich box beam L x 0.1 x 0.1
  clamped at one end under its own weight, against Timoshenko and against
  the same box as 10-node tetrahedra -- tetrahedral models, since
  removed): with a core of 1% of the skin's
  modulus the thin corotational triangle (Kirchhoff bending, ANDES
  membrane) deflects 1.002 of Timoshenko and the 10-node tetrahedra 1.06;
  with a void core, where a hollow box really is softer than beam theory,
  the tetrahedra give 1.19 and the thin shell 1.13. Kratos's THICK
  (Reissner-Mindlin DSG) triangle gave 0.77 with the core and 0.91
  without, and did not move with mesh refinement -- too stiff once a core
  shares its nodes -- so the thin one is the default and the thick one a
  `shell_element` option in the job only. The box's shell model is 5,877
  degrees of freedom against 169,959 for the tetrahedra. Also checked
  there: a shell on a unit sphere under 1 bar carries the membrane
  stress p a / 2t within 3% (median away from the support) and moves
  inward by p a^2 (1 - nu) / 2 E t within 8%; the mixed system (six
  degrees of freedom on shell nodes, three on the rest -- Kratos builds
  the system from what each element asks for) solves, the shells carry
  `VOLUME_ACCELERATION` (the reactions balance the whole weight), and
  the clamp fixes the rotations too (`ROTATION` constrained on the
  Support alongside `DISPLACEMENT`). AMGCL needs
  `use_block_matrices_if_possible: false` for that mixed system; the
  direct solver (`sparse_lu`, Eigen's SparseLU from
  KratosLinearSolversApplication) is what the default `auto` runs up to a
  million degrees of freedom (see "The solver that stopped short" below).

* **Skin and core tetrahedra (full resolution; removed 2026-11-08).** The
  mesh Lattice >
  Export Tetrahedral Mesh wrote, whose outer faces were the body's own
  surface triangles. The skin tetrahedra were made of their body's
  material, the core tetrahedra of the lattice's row read as an EFFECTIVE
  material. Second-order (10-node) tetrahedra were the default and had to
  stay on: a skin one tetrahedron thick is a bending problem, and
  first-order tetrahedra lock. The script added the mid-edge nodes itself
  (straight edges; the corner nodes and so the surface untouched). This
  was the reference the shell model was checked against on small bodies.

A region without a structural material stops the solve and says which;
so does a body with no skin thickness (a solid): "shells only; give it a
skin thickness".

Phase 1 is dummy loads. The support fixes every degree of freedom of the
nodes on a coordinate plane -- y = 0 by default, the root of a mirrored
half and its symmetry plane; or the mesh's own minimum / maximum along an
axis. The loads are an inertial load factor (the body's own mass under
that many g along -z; 1 is its weight, a 4 g pull-up a real case), a
uniform pressure on the wetted faces (positive presses inward:
`POSITIVE_FACE_PRESSURE` acts against the face normal, and the faces go
in outward), and a point force at the node nearest a point. The job
already takes the pressure **per wetted face** (`pressure_file`), so
phase 2 -- the pressure field from the potential flow or DUST, at the
same tolerance and so face for face -- is a file in place of a constant.
Forces are newtons whatever the project's units.

Reported: nodes, elements and DOF; the peak displacement
and where; the peak von Mises overall and per region (each body's skin,
each network's ribs), with the
margin allowable / peak - 1; the mass; the force balance -- the reactions
at the support against gravity, the pressure's resultant and the point
force, which must be equal and opposite; and the mean of u.n over the
wetted nodes, so an inward pressure can be seen to move the surface
inward. The VTK holds the displacement (and the shells' rotations) and the
von Mises stress (element peaks over the integration points -- a shell's
over its top, middle and bottom surfaces -- averaged to the nodes), as
triangles, in SI, for ParaView. (Until 2026-11-08 the report also carried
the homogenised core's relative density, effective moduli, amplification
bound and estimated strut stress, and the VTK its tetrahedra.)

**Any body, as its Material Properties say (2026-10-31, later the same
day; the lattice and solid cases removed 2026-11-08).** The dialog picks
BODIES with the shared picker, and each becomes a REGION: with a skin
thickness, a thin-walled part -- shells of that thickness on its own
surface triangles and nothing inside -- which since 2026-11-08 is the
only case. As first written there were three more: no skin thickness, a
solid of its material meshed by gmsh at an element size (a
twentieth of the largest extent unless set); filled by a lattice, shells
of its skin thickness over tetrahedra at the cell size carrying the
lattice's homogenised tensor; or at full resolution the skin tetrahedra
as a solid of the material over core tetrahedra with the homogenised
lattice. The job (`AerotelicStructuralFea::FRequest`: `Regions`, each
with its skin and its `ShellFaces` in `faces.bin`) is one
form, `model: regions`; the script (`_regions_from_job`) still reads the
two earlier forms. The shells are 3-node on the
corner nodes, and a shell-only body's faces are 3-node conditions. The
document commandlet solved the sphere four ways then (full resolution,
shells over the homogenised core, thin-walled shell, solid); the
thin-walled shell (rho t A, the weight carried, p a / 2t) is the one that
remains, against the pre-processor.

**Bodies, loads and supports (2026-10-31, night; Matt's four points).**
(1) concerned the Lattice menu (it left the menu bar for a per-body
"Generate Lattice" on the Scene tree), all of it since removed -- see
*Shells only*. (2) A boolean result is reported as the
solid bodies it really is: `AerotelicMeshing::SplitShells` splits the
folded mesh into its connected shells (seam vertices welded within 1e-6
for the connectivity), one shell stays "Main", several are "Body 1" (the
largest) onwards -- a flap fused alongside its wing, parted by its gap,
is a body of its own. (3) The Structural dialog picks SOLID BODIES, one
row per body of every operand (`FAerotelicBodyChoice::Body`), and whatever
has no load path to any support is LEFT OUT automatically rather than
refused: `FBuilt` keeps the full mesh, each derivation (`Derive`) runs
the pre-processor, drops the elements on unsupported connected pieces
(`FModel::ComponentSupported`), renumbers, runs it again, and names what
went on the Mesh and Support tabs -- a control surface in its gap, a bay
inside the fuselage. (4) Any number of point forces and of support planes
(`FRequest::PointForces`, `FRequest::Supports`; the job's `point_forces`
and `supports` lists, one Kratos sub model part and process per point
force, the planes' node sets united; the older single keys are still
read): the Loads tab has a panel beside its picture -- the load factor,
the pressure, the point forces as a column of cards, each editable and
deletable, Add and Apply -- and the Support tab the same for the planes
(axis, where, value, tolerance). Apply pushes the inputs onto the built
model without re-meshing and redraws; Build Model and Solve take them
too.

**The wing-tip load, and the shell element (2026-10-31, evening).** Matt
loaded the P-38, put a test load on the starboard wing tip, clamped the
centre and saw stresses on the UNLOADED side. Reproduced in the
real-project commandlet (`AerotelicRealProjectTestCommandlet`, step
"p38a wing-tip load": `ue/Projects/p38a.yaml`'s fused BoolOp 1 alone as
a 5 mm 2024-T3 shell, clamped on the centre nacelle's ring within 5 cm
of y = 0, 5 kN down on the tip node, no other load, the direct solver),
which found TWO things. First, the corotational thin shell -- the
default until then -- is a geometrically nonlinear element: solved in the
one step of a linear analysis its internal forces are evaluated on the
displaced configuration while the step was linearised on the undeformed
one, so once the displacements are large (this skin-only airframe moves
2.7 m at the tip, the outer wing's moment entering the nacelle cowl with
no spar to carry it) the reactions no longer balance the loads
((-10, -11, 7) kN against 5 kN) and the stresses are nonsense (8.6e10 Pa).
Ruled out on the way, by probes on the kept job (`AEROTELIC_FEA_KEEP=1`
keeps the job directory; the probes are in `ue/tools/fea_probes/`, each
taking that directory as its argument):
floating pieces (one connected piece, clamped), sliver triangles
(dropping them changed nothing), the knife trailing edges, an isotropic
MeshLib remesh, the load path (a sphere shell carries a point load to
0.1%), and the linear solver. The LINEAR thin triangle
(`ShellThinElement3D3N`) closes the balance to (0.008, 0.000, 5000) N on
the same mesh, with the same displacement field, and along the starboard
outer panel (clear of the boom) the band peaks of von Mises are 1.08 to
1.44 times beam theory's M z / I of the actual thin-walled section (the
medians just under it); the port wing reads exactly zero, the clamped
ring at y = 0 isolating it. So the linear thin shell is now the default
in the script, the bridge (`FRequest::ShellElement`) and the dialog
(a "Shell element" combo keeps the two corotational triangles for small-
displacement comparisons). Second, the dialog's picker had started with
EVERY body chosen, the boolean's operands beside the boolean that already
contains them: the mirrored wing operand then sits in the model as a
second, unconnected shell that no support reaches -- a singular system,
rubbish everywhere. The picker now starts with the bodies no boolean is
built on, the pre-processor computes the mesh's connected pieces
(`FModel::Components`, `FloatingRegions`), the Support tab names any
region with no load path to the support, and Solve refuses it. The
inertial load factor now starts at 0, so a test load acts alone.

**The pre-processor tabs (2026-10-31).** The dialog is modeless and
tabbed (`Widgets/TabStrip`, the High Order Panel pattern): *Set-up* holds
the choices and the result read-outs; *Build Model* builds the bodies'
shells (the skin on the body's own grid, the rib discs by gmsh) and
derives, without
solving, what the solver will be handed; *Solve* builds the same model
and runs it. The derivation is `Entity/AerotelicFeaPreprocess` --
headless, from the `FRequest` alone, by the script's own rules: the
wetted faces are the skin's triangles (the tetrahedra's boundary faces,
while there were tetrahedra), outward, in
`np.unique`'s order (lexicographic by sorted node ids) so a pressure per
face would map face for face; the fixed nodes are the corner nodes
within the tolerance of the plane (`min` / `max` resolved on the mesh, a
zero tolerance a ten-thousandth of the diagonal); the point force goes to the
nearest corner node; the inertial load is the load factor times g on the
part's mass at the
mass-weighted centre. Three tabs draw it through `SAerotelicSceneView`
and `AAerotelicColoredMeshActor` (which gained an edge overlay through
`M_AerotelicWire`, `SetEdges`): *Mesh*, the wetted faces coloured by
region with their edges -- the shell elements themselves -- with the counts
per region; *Loads*, the surface in grey and the forces as arrows whose
heads sit at the point of application: orange the pressure as the
traction on up to ~1500 evenly spaced faces (direction and relative
magnitude, not the face force, so a uniform pressure draws uniform
arrows), red the point force at its node, green the inertial load at the
centre of mass; *Support*, a red marker on every fixed node and the plane
as a blue frame, with "fewer than three" flagged since the script
refuses it. Every figure is in the caption. After a solve the dialog
logs a warning if the solver's counts of support nodes and wetted faces
differ from the pre-processor's; the document commandlet asserts they
are equal on the sphere both ways, with the mass, the applied gravity,
the zero pressure resultant and the outward winding. There is no
post-processing view yet: the solution still goes to the VTK for
ParaView. `run_aerotelic_dev.bat -AerotelicFeaSmoke
-AerotelicProject=<path>\p38a.yaml` opens
the dialog, builds the model with every load on, saves
`Saved/Screenshots/fea_smoke_{mesh,loads,support}.png` and quits;
`-AerotelicFeaSmokeDelay=<s>` waits longer before the first picture.

**The solver that stopped short (2026-11-01).** A 1 kN tip load on
`hershey_bar.yaml` (NACA 0012, 10 m semi-span, 20 mm 2024-T3 skin, 1,980
nodes / 3,956 linear thin shells) came back from the dialog with 0.07 mm
of tip deflection, 4 MPa of stress and reactions of 300 N -- a stiff,
lightly loaded wing, and nonsense. Two causes, found by rebuilding the
job from the solution VTK and comparing with beam theory
(`tools/fea_probes/fea_beam_probe.py`): AMGCL (cg + ilu0, the default
then) does not converge on a shell-only system and says nothing -- with
the clamp right it still took 75 s to reach 0.1 mm and reactions of
(-2932, -294, -3351) N; `sparse_lu` on the same 11,880 dofs took 0.55 s,
balanced the load to 1e-8 and matched the cantilever formulas: tip
deflection 0.998 x P L^3 / 3EI, the spanwise shape within 4%, the
chordwise deflection from the 4-degree twist within 4%, M c / I at 0.94
to 1.14 on the straight part (the loft's washout curls the outer 1.5 m
upward by 0.8 m, so beam theory applies inboard of y = 8.5 with the
horizontal lever arm). And the loft's root section is planar only to
+-0.3 mm, so the zero tolerance of a millionth of the diagonal (0.01 mm)
clamped 2 of its 30 nodes. Hence: the dialog's solver choice is now
*Automatic* -- `sparse_lu` up to a million degrees of freedom
(`AUTO_DIRECT_DOFS`), amgcl beyond -- with the two named solvers still
offered; the script measures the force balance (|sum R + sum F| over the
loads' gross magnitude, so a closed-surface pressure still sets a scale),
reports `balance_error`, `balanced` and `warnings` in the result and the
solver it ran, and a miss of more than 1% (`BALANCE_TOLERANCE`) is
reported as NOT CONVERGED on the Force balance line, in the status bar
and in a message box; and a zero support tolerance is a ten-thousandth
of the diagonal (`SUPPORT_TOLERANCE_OVER_DIAGONAL`, mirrored in
`AerotelicFeaPreprocess`). `structural_fea_check.py` asserts the solver
used and the balance; the document commandlet asserts the result's
verdict on the sphere.

Two Kratos details worth knowing before touching the script: a load
assigned with `assign_vector_by_direction_process` /
`assign_vector_variable_process` must say `"constrained": false`, or the
process tries to fix a degree of freedom the load is not; and the
constraint process FREES the support's degrees of freedom again when
the step ends, so reactions are read from the Support sub model part,
not by asking which nodes are fixed.

The document commandlet solved the lattice-filled sphere both ways (both
tetrahedral models removed 2026-11-08; the figures stay as the record of
what the solver and the iterative-solver guard were checked against). As
skin / core tetrahedra -- an aluminium skin 0.05 thick on a unit sphere
over a very soft core, stood on its bottom under its own weight and 1 bar
of external pressure (64,056 DOF) -- it holds to closed forms: the mass is
the densities over the regions' volumes to 1e-6; the support carries the
weight and nothing else, the pressure's resultant over a closed surface
being zero to 1e-11; the surface moves inward; the skin's peak von Mises
(1.9 MPa) is Lame's thick-shell hoop stress for a/b = 0.95 (1.05 MPa)
plus the concentration where the weight enters the fixed cap; the soft
core carries under a tenth of that; and the displacement is the core
sagging under its own weight, millimetres at E = 1e5 Pa, while the skin
moves microns. This case runs on the direct solver (~2 min against 18 s):
with a skin 7e5 times stiffer than its core AMGCL stopped short, closing
the force balance to 1.7% only and reporting a peak of 1.27 MPa that the
converged solve does not reproduce -- the "residual not chased" of the
first cut was the iterative solver, not the model. As shells over the
homogenised gyroid (made of PMI foam; 2,628 DOF, 0.7 s to solve):
the body alone meshes at the cell size with fewer tetrahedra, the cell
voxelises near its 0.35 fraction, the effective modulus is cubic and
between the bounds, the strut stress estimate sits above the smeared
one, the mass is rho t A of the skin plus the overlap-corrected core,
the support carries the weight with the shells' share, the surface moves
inward, and the skin's peak von Mises is the thin-shell membrane stress
p a / 2t = 1.0 MPa up to the support's concentration.

**The beam study, three fixes and the Mesh tab (2026-11-02).** Matt asked
for the 1 x 10 x 1 m box of `Projects/simple_beam.yaml` (10 mm aluminium
skin) as a cantilever against beam theory, every element type, with the
inputs varied (the driver, every job and the results are in
`C:\temp\beam_fea`). Two symmetric 500 N loads at the tip on the webs'
mid-height, the root clamped; an end couple as the pure-bending case.
Found: the linear thin shell converges cleanly (tip 0.988 of Timoshenko
at h = 0.5 m, 1.000 at 0.0625; M c / I to 1%; the couple to 0.3%; amgcl
agrees with sparse_lu); the thick corotational shell is too stiff and
does NOT converge (0.82, 0.94, 0.98, 0.93 over the series) with its force
balance error growing 1e-4 -> 1e-1; the 10-node tetrahedra (tetrahedral
models, since removed) came out 8%
then 4% too flexible because `_support_nodes` ran on the corner nodes
BEFORE `second_order()` added the mid-edge nodes, so every mid-edge node
on the clamp plane was free (clamping them all gave 0.99 on both meshes);
and the box primitive was 12 triangles, which both routes used as given --
48 degrees of freedom of shells at 0.69 of the right deflection (0.05
with the thick shell), and the solid route's `core_size` had no effect at
all (gmsh keeps the boundary triangles, so 0.5, 0.25 and 0.125 all gave
the same 9-node mesh: Tet4 0.015, Tet10 0.76 of theory -- tetrahedral
models, since removed) -- all reported
as converged, the force balance being exact. Also measured: a support
tolerance wider than the element size clamps the next ring and shortens
the beam (0.963 = (9.875 / 10)^3); the shells sit on the outer surface
rather than t/2 inward, 3% stiff at 10 mm and 16% at 50 mm (Matt chose to
leave this); where the tip loads are put does not matter (the end cap is
a diaphragm). The fixes, as Matt chose them:

* **The clamp held the mid-edge nodes** (`structural_fea.py`; a fix to
  the second-order tetrahedra, removed with them on 2026-11-08): the
  support search ran again on `nodes_all` after `second_order()`; the
  result reported `support_nodes` (all) and `support_corner_nodes` (the
  pre-processor's figure), which the commandlet compared on 10-node runs,
  and `structural_fea_check.py` solved a 10-node bar and asserted no node
  on the clamped face moved. With shells only the two counts are one.
* **The thick corotational shell left the dialog** (the script still
  takes it in a job). The thin linear triangle remains the default, the
  corotational thin one the alternative.
* **Support tolerance guard**: the pre-processor reports each plane's
  furthest fixed node and the mesh's median wetted edge; a tolerance over
  a quarter of that edge is flagged on the Support tab and in the Apply
  status as liable to clamp a second ring.
* **A Mesh tab on every parameterisation** (wing, fuselage, nacelle,
  lofted nacelle, propeller, primitive; `Dialogs/MeshTab`), in place of
  remeshing in the analysis: the grid is defined with the parameterisation
  and every analysis uses it. `aerotelic::MeshSpec` (mesh.hpp) lives on
  `ISolidModel::mesh`, travels with clone / Apply / copy / paste / load /
  save (an entity-level `mesh:` key with only the non-automatic fields;
  WingDesigner ignores keys it does not know), and every `BuildMeshes`
  goes through `mesh.Apply(base, tolerance)` over its own defaults -- so
  the viewport, the FEA shells, the potential flow's and
  DUST's wetted surfaces and the STL / 3D PDF exports all see one grid.
  Fields, each 0 = automatic (what the model did before): *Panels along*
  and *Panels round* (`LoftOptions::grid_u / grid_v`: uniform intervals
  merged with the loft's seeds by `GridParameters`, the very construction
  `LoftNetwork` uses for its rows and columns, so the same numbers give
  the panel method the same stations and ring points), *Refine to
  tolerance* (off: the grid as it stands, no chordal or aspect
  refinement, and the triangles are the panel method's quads split --
  `mesh_check` asserts every corner of a structured ellipsoid's network
  is a vertex of its triangulation), *Tolerance*, *Longest strip times
  spacing*; a wing's *chordwise / spanwise* panel counts (the Panel Method
  dialog takes them from the entity where set, its own spins otherwise --
  the body spins likewise); a box's *cells* along x, y, z (`BoxMesh` with
  counts; automatic is cells about the shortest side, so the 1 x 10 x 1
  bar is 1 x 10 x 1 cells); a cylinder's *points round*, *cells along*
  and *cap rings* (`CylinderMesh` with counts, structured caps closing on
  the axis; automatic from the chordal tolerance). A read-out builds the
  draft and shows the triangle count. On a flapped wing the stations are
  shared out over the chain's segments by span. Not yet one grid: a
  wing's panel networks (cosine-spaced on the planform, `WingNetworks`)
  and the box's and cylinder's loft networks (`BoxLoft` / `CylinderLoft`
  panel their own u in [0, 3]) do not coincide with the triangulation.
* **Body of revolution primitive** (2026-11-28, Matt): a fourth
  `PrimitiveShape`, `Revolution` -- the propeller spinner as a primitive of
  its own. ONE length scale, `rev_length` L along the axis of rotation
  (x); the profile `rev_curve` is a NURBS in DIMENSIONLESS space, (x/L,
  r/L), defined as the fuselage's curves are: the first pole held at
  x/L = 0 and the last at x/L = 1 (`PrimitiveModel::SetRevolutionCurve`,
  and the editor's end-pole rule), the radii free and never below the
  axis -- an end radius of zero is a point, above zero a flat end disc
  (the cylinder loft's cap stations, u in [0, 1] and [2, 3] of
  `RevolutionLoft`). Default: the spinner's ogive scaled to a fineness
  ratio of 4 (r_max = L/8), both ends on the axis. Built centred on the
  origin (x from -L/2 to L/2) like the cylinder. Mesh: the ring loft (the
  Mesh tab's lofted rows apply); solid: the profile revolved as
  `SpinnerSolid` does, the wire closed down to and along the axis;
  Volume = pi int r^2 dx, area = 2 pi int r ds plus the end discs;
  extents L x 2 r_max x 2 r_max. The Primitive panel gained a *Profile*
  tab: the same curve editor as the fuselage's (x/L across, r/L up,
  equal aspect, nose/tail names) with Length, Degree, Reset Knots and
  Reset to Default below it (no reference image, Matt's choice); Length
  does not rescale the picture. The Shape tab has the Length row. Add
  menu: *Body of Revolution* (`AddRevolution`, toolbar `REV`). File:
  `shape: revolution`, `rev_length`, `rev_curve`; older files get the
  defaults. (First cut the same day drew the picture in model units with
  both ends pinned to the axis -- Matt: "not what I wanted"; redone as
  above.) `mesh_check` checks the mesh against OCCT's revolved solid,
  Volume() against the mesh, a rectangular profile against the cylinder's
  exact volume and area, the end poles held at x/L 0 and 1 with their
  radii kept, an open-ended two-pole profile as a capped cylinder (exact
  volume and area, mesh and solid), a copy owning its profile and a
  profile crossing the axis refused; `project_yaml_check` the round trip
  and the defaults for an old file.
* **Tests**: `mesh_check` (box cells, cylinder counts, the structured
  loft against `LoftNetwork`), `project_yaml_check` (`mesh:` round trip),
  `structural_fea_check.py` (the thin-walled box beam within 2% of
  Timoshenko and M c / I; the 10-node bar's clamp, while there were
  tetrahedra), and the document
  commandlet's step "structural fea (a box beam)": a box primitive given
  2 x 20 x 2 cells through a draft, the pre-processor's 9 root nodes and
  the coarse-tolerance flag, the solve within 3% of Timoshenko.

### Natural frequencies (2026-11-04)

The structural dialog's Model group gained *Natural frequencies to
compute* (6 by default; 0 switches it off) and its Result group a
*Natural frequencies* line. After the static solve `structural_fea.py`
solves the SAME model a second time -- the same mesh, materials and
clamps, no loads -- as the generalised eigenvalue problem K phi =
omega^2 M phi on StructuralMechanicsApplication's `eigen_value` solver
(the dynamic scheme: K the stiffness the static case used, M the elements'
own mass matrices from the densities and shell thicknesses), for the
lowest modes asked. The eigensolver
is LinearSolversApplication's Spectra shift-invert
(`spectra_sym_g_eigs_shift`), with the subspace solver
`eigen_eigensystem` as the fallback (either falls back to the other); on
the 1 x 10 x 1 m box beam Spectra takes 0.2 s against 1.1 s. The result
carries `natural_frequencies` (hertz, lowest first -- hertz whatever the
project's units, and a replica's under a model scale), the eigensolver
used and its seconds; `FResult::NaturalFrequencies`; the VTK carries each
mode shape as the point vector `mode_k` scaled to a unit largest
displacement, for ParaView. A failed eigensolve is a warning on a static
result that stands (the Result line says NOT COMPUTED).

What came out, and why it is right: the thin-walled 1 x 10 x 1 m
aluminium box (10 mm skin, clamped at one end) gives the degenerate first
bending pair at **10.81 Hz twice**. Euler-Bernoulli for the bare beam is
11.71 Hz; the shells are 7.7% under it, and that is three real effects,
not an error: the tip cap (27.8 kg on a mode whose effective mass is a
quarter of the beam's 1112 kg) takes 4.7%, the webs' shear flexibility
and rotary inertia (Timoshenko) 1.8%, and together the estimate is
10.97 Hz, so the shells are within 1.5%. The modes after the pair -- 26.1,
27.0, 28.4, 30.3 Hz -- are the 1 m skin panels' own plate modes, well
below the second beam mode at 73 Hz: a thin-walled part goes local long
before it bends again, which is the kind of thing this output is for. (The
10-node solid bar of the same proportions -- a tetrahedral model, since
removed -- had no cap and landed on the
Timoshenko cantilever frequency.)

* **Tests**: `structural_fea_check.py` -- `cantilever_f1` (beta^2 / (2 pi
  L^2) sqrt(EI / rho A) lowered for shear and rotary inertia to first
  order and for a tip mass by Rayleigh) against the box beam's pair within
  4% (and the 10-node bar's within 3%, while there were tetrahedra), the
  pair degenerate to 0.5%, the `mode_k` vectors in the VTK scaled to unit
  peak (the sandwich box's eigensolve on mixed six- and
  three-degree-of-freedom nodes went with the core); the document
  commandlet's box-beam step asks for four modes and checks the same.
* **Also 2026-11-04**: every body picker (booleans, STL / STEP / 3D PDF
  exports, mass properties, panel method, potential flow, DUST,
  structural) has *Remove All*, the reverse of *Select All*; and a changed
  skin thickness under Material Properties regenerates the generated
  structure over the entity (the lattices, then; see *Meshing and
  distance fields*), checked in the
  document commandlet (0.05 to 0.08 and back; the same spec
  again, or a density edit, queues nothing).

### The body's own grid, and a solve you can watch (2026-11-05)

(The lattice, the core tetrahedra and the element order this section
describes were removed on 2026-11-08 -- see *Shells only* below. What
stands from it is the own-grid rule, the DOF budget, the cost known
before the solve, and the watched, cancellable solve.)

Matt ran the structural analysis on the P-38's Center fuselage with a
honeycomb lattice inside it and it "stalled": no feedback, then a failure
after eight minutes. The log, the page-file counters and the job
directory it left behind said what happened. The solve was not hung: it
was a 540,000-degree-of-freedom model on the single-threaded direct
solver, which ran 32 GB of memory and a 23 GB page file dry. Three things
had multiplied a model that should have been a few thousand shells and
tetrahedra:

1. **The solver was not given the body the user picked.** The picker
   lists solid bodies; a body filled by a lattice was silently
   reclassified and its geometry taken from the lattice, which keeps a
   PRIVATE copy of each target's surface rebuilt at a quarter of the skin
   thickness so that MeshLib's distance field could resolve the hollowing
   (both gone since 2026-11-08).
   For Center (1 mm skin) that copy is 28,074 triangles where the Mesh tab
   grid the viewport shows is 1,574. The core tetrahedra were built on
   that copy (`GetStructuralTetMeshes`, now gone), so the FEA shells were
   eighteen times the grid the user had set, and the Mesh tab's whole
   purpose -- the user defines the discretisation every analysis uses --
   was bypassed. Worse, nothing in the UI said so.
2. **Second order was on by default for everything**, the homogenised
   core included, which the script's own header says needs no such thing
   (the shells carry the bending; the core carries a material card). That
   turned 24,571 nodes into 165,900.
3. **The automatic solver choice took the direct solver to a million
   DOF**, four times what a desktop can factor, and the dialog ran it on
   the game thread, so the window could not even paint the "Solving..."
   line it had set.

What changed:

* **Every analysis asks for the body's own grid.**
  `AAerotelicEntityActor::GetPlacedMeshes(bMirror, Tolerance = 0)`: a
  tolerance of zero means the viewport's meshes as they stand (the Mesh
  tab spec at the viewport's rule, 0.15% of the diagonal; built at that
  rule if the viewport has not yet). The structural dialog, the material
  dialog and mass properties (whose tolerance box now takes 0 for this,
  and starts there; the report says so) all ask for it. A caller with a
  tolerance of its own -- STL export (and, until 2026-11-08 late, the
  structure's hollowing; the structure's Generate now cuts the body's own
  grid) -- gets a private copy and must not hand it to a solver.
* **The lattice lent its material card only; the Model combo; an element
  order per region** -- three changes of this day that went with the
  tetrahedra on 2026-11-08: the dialog meshing the body's own grid with
  gmsh at the lattice cell (`TetMeshFor`, the `size_from_boundary`
  seeding choice), the Set-up tab's "FILLED BY Lattice 1" line and the
  *Ignore the lattices* choice, and `FRegion::SecondOrder` with the
  script's two element blocks. See *Shells only*.
* **The cost is known before the solve.** `AerotelicFeaPreprocess::FModel`
  counts, by the script's own rules, the nodes
  carrying shells and the degrees of freedom (six a node); Build Model's
  status line
  and the Mesh caption show it with which solver the automatic choice
  takes; past the budget Solve asks first. The document commandlet
  asserts the estimate equals the solver's `dofs` (as first written, on
  the 10-node sphere with its mid-edge nodes counted, the 4-node
  homogenised sphere and the 10-node solid as well).
* **The direct solver's budget is 150,000 DOF**, `AUTO_DIRECT_DOFS` in
  the script and `AerotelicStructuralFea::kAutoDirectDofs` in the
  application, amgcl beyond on every core. Checked first:
  `structural_fea_check.py --solver amgcl` passed every case with the
  reactions balanced to 1e-12 (as the cases then were: the mixed shell /
  core box, the shell-only
  beam, the pressurised sphere, the 10-node bar), so the 2026-11-01
  failure on hershey_bar was the clamp's tolerance and the shell element,
  not amgcl as such; the force balance still guards every solve.
* **A solve you can watch and stop.** `AerotelicMeshLib::RunJob` takes
  an `FJobProgress` (every line the script prints, as it prints it; a
  cancel flag that terminates the process); `AerotelicStructuralFea::Run`
  passes it through; the dialog runs the solve on a worker thread
  (`FSolveJob`, `Async(EAsyncExecution::Thread)`), a ticker shows the
  script's stage and the elapsed time in the status bar and in a line
  with a marquee above the buttons, Build and Solve go quiet, Cancel
  ends it, and the window may be closed while it runs. The script prints
  its stages (mesh read, writing the Kratos model, Kratos
  reading, assembling and solving with which solver, post-processing,
  the modes, the VTK). Meshing in Build Model is still on the game thread
  (it touches the entity actors; seconds, not minutes).
* **Tests** (as of this day; the second-order and homogenised-core cases
  went with the tetrahedra): `structural_fea_check.py` -- a region
  declining second order
  under a job that asked for it stayed 4-node and solved the same; a
  two-region solid with a 10-node skin over a 4-node core wrote both
  element kinds. The document commandlet's
  sphere meshes the body's own grid (tolerance 0, coarser
  than a finer tolerance's mesh) and checks the
  pre-processor's DOF and budget verdict against the solver's.

### Support patches, dragged in the picture (2026-11-05, night)

Matt: the infinite support plane clamps parts that should be free (x = 3
through the fuselage also takes the wing root), so let the plane's extent
be limited, by mouse, with live feedback. Done as an axis-aligned PATCH,
consistent with the planes the Support panel already has:

* **Model**: `FSupport::bBounded`, `Lo[2]`, `Hi[2]` along the plane's two
  in-plane axes -- the other two axes in cyclic order,
  `FSupport::InPlaneAxis`: x = c has its patch in (y, z), y = c in (z, x),
  z = c in (x, y) -- project units; the job's support entries carry
  `bounds: [u0, u1, w0, w1]` (SI) or null; `structural_fea.py
  _support_nodes` and `AerotelicFeaPreprocess` (`NodeOnPlane`, the one
  rule, shared with the dialog's live redraw) fix only the nodes within
  the tolerance of the plane AND inside the rectangle; the resolved
  planes report their bounds.
* **Card**: a "Limit to a patch" tick, the rectangle's four numbers with
  their axes named live from the plane's axis, *Fit to body* (the 'Of'
  body's extent on the plane, else the whole mesh's, with a 1% margin)
  and *Whole plane*. Full-scale like Value and Within.
* **Picture**: each plane's frame is drawn at its patch (amber) or at the
  mesh's extent plus 5% (blue, the whole plane) with eight handles -- the
  corners and the edges' midpoints (`FPatchHandle`). `SAerotelicSceneView`
  gained picking: `OnPickHover / Down / Move / Up` callbacks with the
  cursor's pixel and the view ray through it, `PixelToRay` and
  `WorldToPixel` in the capture camera's own convention (the eye at the
  focus minus the view direction times the distance; the field of view
  across the picture's WIDTH whatever its aspect -- checked by picking in
  the portrait-shaped Support picture, where the height rule misses the
  handles), and the hand cursor over a handle. A press within 14 px of a
  handle takes the drag (else the view orbits as before); a whole-plane
  support becomes a patch starting from its drawn frame; the cursor's
  point on the plane (ray / plane intersection) moves the corner's two
  sides or the edge's one, never past the opposite side; every move
  recomputes the fixed nodes by the pre-processor's rule and redraws the
  markers' actor alone (the surface stays), with the caption's counts
  marked provisional; release re-derives the model (`Derive(false)`: no
  reframing, the view stays where the user had it).
* **Checked live** with `tools/mouse.ps1` and screen captures on the
  box of the FEA smoke test (gyroid-filled at the time;
  `Saved/Screenshots/fea_patch_drag.png`): a corner
  dragged on the end face y = -2 sits under the cursor mid-drag, the
  patch's numbers and the count (20 to 6 nodes) follow, and release keeps
  them. Also seen: a left press that misses a handle orbits the view as
  before, so aim at the octahedra.
* **Tests**: `structural_fea_check.py` -- the beam's clamp limited to
  z >= 0 fixes exactly the root nodes with z >= 0 and the half clamp
  carries the tip loads; the document commandlet -- the thin-walled
  sphere clamped on a quadrant patch of z = min: the script and the
  pre-processor fix the same, smaller set, every fixed node inside the
  rectangle, the quadrant carrying the weight (293 passed).

### Shells only: the tetrahedra and the lattices removed (2026-11-08)

Matt's decision, after the per-body structure of the morning had put
skins, ribs, spars and frames on every body: the structure of an airframe
IS those things -- thin shells, a skin stiffened by plane members -- and
the application's structural model should be nothing else. The
tetrahedral route (the constrained Delaunay mesher of 2026-10-12, its gmsh
replacement, the skin / core split, the homogenised core, the second
order) and the lattice infill (OpenLattice's 36 cell types, their
calibration, the marching-tetrahedra and marching-cubes extractions, the
homogeniser) had grown, over four weeks, into a large part of the code
base -- several thousand lines of core, a Python tool chain and half the
structural dialog -- in the service of a printed-lattice interior that the
mission does not need. A solid body has no place in an airframe's
structural model either; if it needs analysing, it gets a skin thickness
and becomes one.

**Removed.** In the core: `tet.hpp` / `tet.cpp`, `tet_skin`, `tet_improve`
(the constrained Delaunay tetrahedral mesher, its skin / core split and
its refinement and improvement passes), `lattice.hpp` / `lattice.cpp`
(the OpenLattice TPMS, strut and honeycomb fields and their calibration),
`shell.hpp` (the offset-copy skin of 2026-10-11) and their tests. In the
tools: `homogenize.py` and `homogenize_check.py` (the Andreassen &
Andreasen homogeniser), `tet_gmsh.py` and `tet_gmsh_check.py` -- the
`.tri` reader, the DLL bootstrap and the discrete-surface helpers they
carried moved to `tools/gmsh_common.py`, which `potential_flow.py`,
`rib_gmsh.py` and `structural_fea.py` import. In the application:
`AerotelicTetGmsh` (now `AerotelicRibGmsh`, which meshes rib discs and
nothing else), the structural dialog's Model combo (as designed / full
resolution / ignore the lattices), the second-order (10-node) option, the
voxels and element-size rows, File's *Export Skin Tetrahedra (VTK)* and
*Export Tetrahedral Mesh (VTK)*, the Structure dialog's Infill tab and
`LatticeSpecControls`. The `lattice_meshlib*.py` scripts were renamed
`structure_meshlib*.py`, since hollowing and rib slabs were what they
did -- for the rest of the day; they went that evening (next section).

**The structural model now.** Every element is a shell. A body's skin is
shells of its skin material and thickness on the body's OWN grid (the
Mesh tab's, tolerance 0 -- the rule of 2026-11-05 stands). Each plane
network is rib shells: the skin is cut by every plane with the core's
`mesh_cut.hpp`, so a rib's rim is the skin's own nodes; the disc is
meshed in 2-D by gmsh through `tools/rib_gmsh.py` from that rim with no
new rim nodes, and crossing networks share their chord nodes. One region
per body and one per network, each with its material and thickness; rib
faces are not wetted and carry no surface load, their mass counts and
their peak stress is reported. A body whose skin thickness is 0 (a
solid) is refused by name: "shells only; give it a skin thickness". The
pre-processor, the DOF estimate, the 150,000-DOF direct-solver budget,
the watched and cancellable solve, the natural frequencies and the
support patches are as they were.

**Old files.** A project's legacy top-level `lattices:` list is skipped
and each entry reported by name; a body's `infill:` key (the lattice
infill the per-body structure carried for a few days) is dropped and
reported. Both appear under "Project Opened With Problems"; everything
else in such a file loads as before.

**Kept, and why.** `sdf.hpp` (the BVH distance field) and Shewchuk's
`predicates`: the mesh boolean needs both. MeshLib was kept at this point
for the hollowing (the Skin layer) and the rib slabs (the Ribs layers) of
a body's viewport and mass structure, `tools/structure_meshlib.py` -- for
a few hours: it went the same evening, see *Structure as shells: no
offset surfaces* next. gmsh: the rib discs and the
potential flow's fluid domain -- a tetrahedral mesh of the AIR, a CFD
mesh unrelated to the structure, which is the one place tetrahedra are
still built. The matched-row loft rule (`LoftSource::mirror_v` /
`mirror_u`) in `mesh.hpp`: the mesh boolean and the panel grids benefit
from it. The viewport's structure layers of a body are Skin and Ribs
only.

**Which earlier sections are now history.** *Tetrahedral mesh of the
bodies (2026-10-12)*, reduced to a marker above; the *Lattices* and
*Lattice menu* entries of *Meshing and distance fields* (deleted; the
*Per-body structure* entry is the present); the two models under
*Materials and the structural analysis* (shells over a homogenised core,
skin and core tetrahedra), kept as the record of what was measured; the
lattice, reclassification and element-order parts of *The body's own
grid*; *The interior grid's quality (2026-11-05, late)* (deleted -- its
one finding about the SURFACE survives: a fuselage whose nose is an apex
with a full ring just behind it, or whose tail is a slit of 100 points 1
mm apart, makes needle triangles, and shells on needle triangles are as
poor as the tetrahedra were; the polar cap it asked for is still
wanted). What those sections learned stays where it is still relevant:
the matched-row lofts in *Meshing and distance fields*, the mesh
boolean's seam pass under *Boolean operations*, the shell-element
measurements (thin against thick, against beam theory) in *Materials and
the structural analysis*, and the Delaunay refinement references
(Ruppert 1995, ÃœngÃ¶r's off-centres, Shewchuk's 2002 survey) for whoever
next needs a quality bound on a 2-D rib disc -- gmsh's own 2-D algorithms
do that job today.

### Structure as shells: no offset surfaces (2026-11-08, late)

The same evening, after the editor build of the morning's work came up
and Matt looked at a generated body in the viewport. What he saw: hiding
and showing the Skin layer made it look like an offset COPY of the body
sitting on it (which it was -- the body's surface outside and the
inverted offset inside, a closed solid a skin thick); hiding the Skin
layer brought the body's own display mesh back, so the ribs could never
be seen on their own; and on a 1 mm skin the voxel budget had made the
offset voxel 7 mm, so the inner surface was unusable -- the result the
guards of 2026-11-01 report as "the inner surface touches the body's
surface", on the one skin thickness an airframe actually has. His
decision: no offset surfaces anywhere. The structure of a body is a pure
SHELL model, and the viewport, the mass report and the structural
analysis all read the same one.

**The model.** The SKIN is the body's own surface -- the Mesh tab's grid,
the triangles the viewport shows -- with the skin thickness as an
attribute of the body. The Skin layer has no mesh of its own any more.
A RIB, SPAR or FRAME is the planar shell disc its plane cuts out of the
body, bounded by the body's surface, with the network's thickness and
material as attributes. The thickness of a shell is a number carried
beside its area, never a second surface; nothing is offset, hollowed,
voxelised or booleaned to build a structure.

**Generate now.** `FAerotelicBodyStructure::Generate` cuts the body's
own grid (`GetPlacedMeshes`, tolerance 0; the job runs in world space,
since the thicknesses are physical build figures and the planes are
placed with the body) by
every plane of every network with the core's `mesh_cut.hpp`
`CutMeshByPlanes` -- the same cut the FEA model builder makes, so the
viewport's ribs and the solver's rib shells are the same discs -- and
cuts the reserved volumes (exclusions, payload bays) by the same planes.
Both go to `tools/rib_gmsh.py` through `Entity/AerotelicRibGmsh`
(`outer.tri`, the bays as `hole_k.tri` under a new `holes` job key, the
planes as before). The script reads each rib's rim loops off the cut
surface (the largest loop the outer boundary, any others holes of the
section itself), then places each bay's section on that plane: a bay
whose loop lies inside the rim is a HOLE of the disc; a bay crossing the rim is left out, with a
note in the result ("crosses the rib's boundary"); a bay that contains the
whole disc empties it, with a note. The disc is meshed in 2-D by gmsh
with the surface's own vertices as the rim nodes (transfinite rim lines,
no new rim nodes), crossing networks share their chord nodes, and a
height-limited network keeps only the triangles within that height of
the rim. The discs come back as the body's Rib layers, drawn two-sided
(a shell has no inside) and brought back into the body's local frame, so
they follow a move or a rotation without a job and are placed and
mirrored with the body; a change of shape or of model scale regenerates
them through the rebuild queue. `FStats` is now `Triangles`, `SkinArea`, `RibsArea`,
`Seconds` and `Warnings` (the script's notes).

**The rib discs are meshed in core since 2026-12-11** (`core/include/aerotelic/
rib_discs.hpp`, on the planar constrained Delaunay triangulation of
`cdt2.hpp`; `core/docs/geometry_ad_survey.md` section 9 has the design).
`AerotelicRibGmsh::Run` sends every request whose ribs come with rims (the
parameterisation's plan: wings, fuselages, nacelles) and no reserved-volume
meshes to `aerotelic::MeshRibDiscs` in-process; the result keeps the
script's contract (the surface's vertices first, then the ribs' nodes, a
chord node once for every disc carrying it). It is deterministic, takes a
millisecond per body where the script took a third of a second, and every
node it adds is a FORMULA of the body's vertices -- a chord station a lerp
of its two feet, an interior point a mean-value combination of the rim --
which is what the gradient optimiser's geometry Jacobian needs from the
structural mesh. A frame's band (a limited height) comes from the rim's
inward bisector offset (folds at tight noses dropped; when no clean offset
exists the triangles farther than the height from every rim are simply
left out). `AEROTELIC_RIBS=gmsh` restores the script, which also still
serves plane-defined ribs and reserved volumes. On my_drone the discs'
areas agree with gmsh's exactly where no band is involved (the same rims
bound the same polygons); the fuselage frames' bands differ by the offset
method.

**What the Scene tree shows.** The "Skin" row under a body controls the
body's own surface -- there is nothing else for it to control -- so
hiding it leaves the ribs alone in view, which is the picture Matt
wanted and the hollowed layer could not give. The Rib layers keep their
own visibility and colour. The rule of the morning ("the body's own
section hides while its Skin layer shows") is gone with the layer it
described.

**Apply builds; the preview shows one network (later that night).** Two
usability notes from Matt's first session with it. The Generate button
"did nothing": it did generate, but the discs are inside the skin and so
invisible until the Skin row is hidden, and once a body had been generated
Apply regenerated it anyway -- two buttons for one action. The dialog's
Apply now gives the body the structure and builds its layers in one step
(`UAerotelicDocumentSubsystem::ApplyBodyStructure`, which also takes the
regeneration the change had queued back out of the queue so the work is
not done twice); the Generate button is gone, the Scene tree's Generate /
Regenerate Structure entries remain for building without the dialog. And
the plane preview draws only the network selected in the Planes list --
every other network's planes were clutter on a wing with several. A third
proposal, hiding the body's surface while the dialog is open so the applied
ribs show, Matt declined.

**Mass.** Density x area x thickness for skin and ribs alike,
`aerotelic::SkinMassProperties` on the skin's grid and on each rib disc,
the same formula whether the structure has been generated or is estimated
from the body's surface and the planes' sections. A layer's "Volume" in
the dialog and the report is area x thickness. The mass report's rows
for generated layers are therefore shells spread over their surface, not
closed solids -- see *Mass properties*.

**Accepted errors** (Matt's call; typically under a few percent on an
airframe part). The rib disc runs out to the OUTER surface, so rib and
skin overlap along the rim: the double-counted material is the rim's
perimeter x the skin thickness x the rib thickness per rib. The skin's
area is taken on the outer surface rather than the mid-surface, so a
curved panel is over by about t/R (a 1 mm skin on a 100 mm radius, 1%;
a flat panel, nothing). Both are the price of a shell model with one
surface, and both are far smaller than the uncertainty in the figures
they multiply.

**Removed.** MeshLib entirely: the hollowing, the inward offset and its
voxel budget (the guards of *The offset remesh cannot run away*), the
offset cache, `tools/structure_meshlib.py` and
`tools/structure_meshlib_check.py`, the `pip meshlib` dependency of the
WingDesigner environment and the "without MeshLib, generation is
refused" message. `Entity/AerotelicMeshLib.h` keeps its name and is now
only the shared Python job runner -- `FindPython`, `RunJob`,
`WriteTri` / `ReadTri`, `FJobProgress` -- used by the rib mesher, the
structural analysis and the potential flow. `FAerotelicBodyStructure`
lost `Outer`, `Inner`, `IsInnerUsable` and `BodyTolerance`. Why the whole
route and not a repair: an offset surface is what a SOLID model of a
thin part needs, and the structural model is not one; a shell carries
its thickness as a number, so the inner surface was work (a distance
field, a voxel budget, a remesh, a cache) spent making a second surface
whose only reader was the mass report -- and what it read there, the
volume between two surfaces a skin apart, is area x thickness to within
the t/R above. The solver never saw it.

**Deferred.** STL export of the structure now writes OPEN shell
surfaces: the body's skin and each rib disc as a part. The thick-solid
layers for 3-D printing (a closed skin a thickness thick, closed rib
slabs) will be revisited when printing comes back; that code is in git
history at commit `2f48173`.

**Verified.** `tools/rib_gmsh_check.py`, with new cases for the bays (a
bay inside the rim: two hole loops, one per disc, no notes; a bay that
misses the plane: the full disc; a bay crossing the rim: no hole, one
note; a bay enclosing the disc: no faces, one note); the UE editor
build; the Document (271), RealProject (43) and Licence (42) commandlets.

### Mass items, free flight and the follower-load fix (2026-11-13)

Matt did not like the constraints: a clamp at a support plane is a bench
test, not a flight case -- it reacts the whole net load at the plane and
invents stresses around it. He asked how modern solvers constrain an
airframe to represent 1 g trimmed flight, listed eight things the model
still lacked (mass cards, their attachments, hinge rotations, control
surface load paths, blunt trailing edges, trailing-edge tagging, aero
loads onto the FEA, propeller loads), and asked for stages 1 and 2 of the
plan that followed: stage 1 is masses, attachments and inertia relief
(this section); stage 2 the lifting configuration in the panel method
(the next one).

**How the industry does it.** A flying airframe is held by nothing, so a
loads model is solved free-free the way Nastran's SUPORT with
PARAM,INREL does it: the net force and moment of every applied load are
turned into the six rigid-body accelerations the free body would have
(a0 = F / m, alpha = I_cg^-1 M about the mass centre), the d'Alembert
load of that motion is added to every mass so the load set is
self-equilibrated, and the singular stiffness is removed by a
STATICALLY DETERMINATE support -- six degrees of freedom at one
reference grid (or a 3-2-1 on three nodes) -- which cannot load the
structure and whose reactions, zero to round-off, are the check that the
case is legitimate. Masses that are not structure (payload, engines,
batteries) go in as concentrated masses (CONM2) on load-distributing
RBE3 attachments, which hand a mass's force to a set of nodes by virtual
work without stiffening them. References: Rodden and Johnson, MSC/NASTRAN
Aeroelastic Analysis User's Guide (1994); Wright and Cooper, Introduction
to Aircraft Aeroelasticity and Loads (2015); Liao, "A Study of Inertia
Relief Analysis", AIAA 2011-2002.

**What was built.**

* **Mass items** (`core/include/aerotelic/mass_properties.hpp`
  `MassItem`; `masses:` at the top level of the project file,
  `EncodeMassItem` / `DecodeMassItem`, the loader refusing an item hung on
  a name the file does not have): name, mass and inertia tensor about the
  item's own centre AS BUILT (the project's units, not scaled with the
  model -- a 2 kg battery is 2 kg in the replica), position full-scale,
  and what it hangs on: a scene item by name (an entity, its mirror, a
  boolean result), one of its bodies by role, and how many of that body's
  nearest grid nodes carry it. The document keeps them
  (`UAerotelicDocumentSubsystem::GetMassItems` / `SetMassItems`), New
  clears them, Open takes the file's, Save writes an item whose entity
  left the scene hanging on nothing.
* **The script** (`tools/structural_fea.py`, job keys `masses` and
  `inertia_relief`): each item is a node of its own carrying a
  `NodalConcentratedElement3D1N` (NODAL_MASS) and a
  `LinearMasterSlaveConstraint` over its six degrees of freedom -- the
  RBE3 relation, the mass node's translation the weighted mean of the
  attachment nodes' plus the least-squares rotation of the set times the
  offset, its rotation that rotation (`rbe3_rows`; unit weights; a
  collinear set is refused, since the rotation about the line would be
  undetermined). A point moment -I alpha goes on the mass node in free
  flight. `rigid_body_properties` takes the shells as uniform laminae on
  each triangle (exact second moments, the same order Kratos integrates
  its body load to) plus the items; `inertia_relief` gives a0, alpha and
  the per-node field g - a0 - alpha x (r - cg), set as every node's
  VOLUME_ACCELERATION. The support in free flight is the structural node
  nearest the reference (the mass centre unless given), all six degrees
  of freedom fixed through the same `Support` sub model part; its
  REACTION and REACTION_MOMENT are reported with `balance_error` and
  `moment_error`. The modal solve in free flight is free-free, the six
  rigid modes at ~0 Hz dropped.
* **The follower-load fix.** While proving the method on a plate the
  reference node reacted 1e-4 of the load with the direct solver, to first
  order in the deflection. Kratos's `SurfaceLoadCondition3D3N` is a
  follower load: when `compute_reactions` re-evaluates the right-hand side
  after the solve it does so on the displaced nodes (the mesh itself does
  not move, `move_mesh_flag` false), so the reported reactions were those
  of the pressure on the deformed shape, and the stresses depended on
  where the support sat by 7e-5. The pressures are now applied as the
  consistent NODAL loads of each face (-p n A, a third to each corner,
  exactly the linear shell's consistent load for a uniform pressure on a
  flat triangle) through `PointLoadCondition3D1N`s, and every load --
  gravity, the inertial field, the pressures, the point forces -- is set
  on the nodes directly rather than through processes. The reactions
  now balance to 1e-14 of the loads and the stresses are the same from
  any reference node to 1e-10.
* **The application.** `FRequest::Masses`, `bFreeFlight`, `Reference`;
  `FResult` gains the reaction moment, the inertial resultant, the
  rigid-body accelerations, the load factor at the mass centre, the
  support node and each item's displacement and force.
  `AerotelicFeaPreprocess` mirrors it all (the items, the exact inertia
  tensor, the reference node, a0 and alpha from the same loads) for the
  pictures. `AerotelicFeaModelBuilder::AttachmentNodes` picks a body's
  nearest nodes. The Structural dialog gains a MASSES tab (cards for the
  items -- name, mass, position, the six inertia figures, the body it
  hangs on from the picker's rows, the node count -- Apply writing them
  to the document and hanging them on the built model; the picture draws
  each item sized by its mass with bars to its nodes and the mass centre
  in green) and a SUPPORT MODE on the Support tab: clamped at the planes,
  or free flight with the reference at the mass centre or near a typed
  point. The Result's force-balance line in free flight gives a0, alpha,
  the load factor felt at the mass centre and the reference node's
  reaction force and moment. Items are resolved onto the mesh after the
  floating parts are dropped (the nodes are renumbered then); an item
  hung on a body not in the model is left out and named.

**What a free-flight case means.** Gravity alone loads nothing: the body
falls freely and the field is zero. Lift equal to the weight through the
mass centre is the trimmed 1 g case (a0 = alpha = 0, load factor 1).
Lift of twice the weight under 1 g is a 2 g pull-up: the body accelerates
up at g, feels 2 g, and its stresses are exactly those of the trimmed
2 g case (checked). A moment about the mass centre becomes a pitch
acceleration, and the stresses are those of the accelerating body --
physical, but not the trimmed state; the dialog prints the accelerations
so an untrimmed load set is seen for what it is.

**Verified.** `tools/structural_fea_check.py` (62 checks): the existing
cases unchanged under the nodal-load pressures (the sphere's spurious
reaction down from 1e-3 to 1e-9 N); a 50 kg item on the clamped box
beam's tip (the clamp carries the skin's and the item's weight to 1e-6,
the tip moves as under a point force of that weight to 0.4%, a collinear
attachment is refused); the free-flight plate with an offset pod under
lift equal to its weight (reaction 1e-13 N and 6e-13 N m against 148 N,
alpha = I_cg^-1 M, the stresses the same from a corner node to 2e-10,
gravity alone zero, the 2 g equivalence to 0, three free-free modes with
the first near the free-free beam's 2.63 Hz, planes with free flight and
no support at all refused). `project_yaml_check` (125): the items' round
trip and a dangling attachment refused. The Document commandlet: a 5 kg
item on the thin sphere under 1 g (the clamp carries both weights
exactly, the pre-processor's mass, centre, inertia and DOF count match
the script's) and the sphere in free flight under the pressure (the
reference node reacts nothing, free fall at g, the membrane stress alone
with no clamp artefact), and the items through save and reopen.

**Point masses moved to Analysis > Mass Properties (2026-11-13, later).**
Matt found the Masses tab in the Structural dialog poorly placed and asked
for the point masses to be defined where masses belong, with the
attachment picked by mouse, inherited through booleans, and saved. The
Mass Properties dialog is now modeless with two tabs: *Report* (as it was,
every point mass a line of its own counted in the assembly) and *Point
masses* -- cards for name, mass, centre, the six inertia figures about
the centre, the body it hangs on (a list of EVERY solid body of the scene)
and the nearest-node count, beside a picture of every solid body of the
scene (the masses are part of the model, not of any one report's choice).
With a card selected, a click casts a ray at the surfaces and puts the
mass's centre at the hit (the file keeps the centre; `attach.point` is
still read for a file that has it); a mass not yet hung on anything hangs
on the body clicked, one click in all (Matt's second round, 2026-11-14:
the first version wanted a node picked and then a body). Apply writes the
items to the document. The structural analysis hangs each item on the
nodes of its body nearest its centre, or -- when that body is not in the
model but a boolean result built over it is -- on the result's surface at
the same place (`BooleanHeirs` in the Structural dialog, the nearest of
the result's bodies); its Masses tab is now a read-only list of the
project's items with a Reload button. The report counts only the point
masses hung on the bodies chosen to weigh (directly, or as operands of a
chosen boolean result); one hung on nothing is not listed (Matt,
2026-11-14). The Document commandlet checks the report's lines, the
filter and the file round trip; the picking and the inheritance have not
had a live run.

### The lifting configuration: trailing edges tagged, blunt edges closed (2026-11-13)

Stage 2 of the flight-loads plan: every body that has a trailing edge
sheds a wake in the high order panel method, so the whole aircraft
lifts, and a blunt section no longer breaks the solve.

* **The tag lives in the parameterisation** (`core/include/aerotelic/
  solid_model.hpp` `LoftTrailingEdge`, on `NamedLoft`), never guessed from
  the triangles (DUST's dihedral-angle rule is what a triangle soup
  forces on you; a loft knows). Two kinds. `VSeam`: an airfoil-sectioned
  loft whose trailing edge is the seam v = 0 / 1 at every station -- the
  mechanism a flap body or a symmetric wing will use once they are lofts.
  `UStation`: a thin annular wall whose two skins are the stations u and
  mirror_u - u (`LoftSource::mirror_u`) meeting at station u -- both
  nacelle models tag theirs (the lofted cowl's rim u in [1, 2] and the
  simple nacelle's u = 1).
* **`panel::LoftNetworks`** (`wing_panels.hpp`) honours the tag:
  `BodyNetworks` and the panel dialog go through it, `LoftNetwork` stays
  the closed non-lifting body. A VSeam loft becomes one doublet network
  with prescribed sources, OPEN at its ends, its seam closed by the blend
  below, the wake abutting both seam edges -- what `WingNetworks` does
  with rows. A UStation loft becomes the wall's MEAN SURFACE as one
  doublet sheet under the velocity condition, facing outward, with a
  closed ring wake at its last row: the thin annular wing.
* **Why those two forms.** The scratch runs (`core/tests/
  panel_scratch.cpp`) showed the interior-potential formulation failing on
  its own, with no wake involved: a capped airfoil slab gave Cp of -2260
  and the thick closed cowl Cp of -900 (pivots 1e-3 against 0.3 for the
  source body), the cowl's wall being thin against its panels. The same
  slab as an open tube with its wake solved cleanly (lift 0.31 against
  lifting line's 0.33), and capped with the wake went singular. So:
  lifting lofts are left open like a wing's tube, and a thin wall is a
  sheet.
* **Blunt trailing edges.** `WingNetworks` closes a blunt section's aero
  copy with `CloseTrailingEdge` (section_aero.hpp, the XFOIL-style blend:
  the gap taken out over the last 30% of the chord, quadratically), so the
  two trailing-edge rows coincide and the wake abuts them; until now the
  wake's head sat on the base's midpoint, off the surface, and the solve
  threw. A NACA 0012 opened by a quarter percent each side lifts within
  0.6% of the closed one. A VSeam loft's seam gets the same blend in v
  (`BodyPaneling::seam_blend`).
* **Buried trailing edges.** With the other bodies' placed meshes given
  (`BodyPaneling::other_bodies`), a tagged edge is probed a little
  downstream (`TrailingEdgeBuried`, `MeshSdf`): inside another body along
  a quarter of the edge, or within 5% of the extent along half of it, and
  the wake is dropped with a note. The P-38's engine nacelle sits ahead of
  its boom: its ring wake run through the boom took the whole
  configuration's lift from 0.55 to 0.09; buried, it is a closed body
  again and the configuration lifts as before. The panel dialog hands
  every loft the other chosen entities' meshes (mirrors included) and
  prints the notes in its summary.
* **The wake lift generalised.** `Solution::lift_from_wake` is now
  (2 / V S) Σ μ_j (Δl_j x V̂) · L̂ over the wake columns, L̂
  `Options::lift_direction` (default normal to the stream in the plane of
  the stream and +z), so a wake shed from any edge counts -- a cowl's
  ring, a fin's -- not only one running in y; the sign is orientation-
  independent because the column order and the side μ is measured from
  flip together in `WakeNetwork`, which now orients a closed ring's wake
  outward (the end-to-end rule has no direction on a ring).

**Verified.** `wing_panels_check` (38): the blunt wing; the seam loft
(two networks, wake lift within 6% of lifting line; the pressure lift of
the open-ended rectangular tube runs 35% high, the known open-tip effect
of `WingPaneling::collapse_tip_fraction`, loosely checked); the lofted
nacelle as a sheet with its ring wake, finite, lifting at 5 degrees with
the wake's and the pressures' lift agreeing to 0.2% (1.044 vs 1.042),
cancelling at zero incidence. `panel_p38_config_check` (17): the nacelle
noted as buried, the configuration at 0.55. `panel_method_check` (26),
`panel_p38_check` (26), `mesh_check` unchanged. Not done: a UE smoke run
of the panel dialog with a free cowl (the standalone target compiles).

### Hinges: the flap deflected in the section, tied and pushrodded in the FEA (2026-11-14)

Stage 3 of the flight-loads plan. A flap had been a body in its gap:
the panel method never saw it move, and the structural analysis dropped
it as floating. Now it turns, the aero copy turns with it, and it hangs
on the wing the way the real one does.

* **Deflection in the parameterisation** (`FlapSpec::deflection_deg`,
  degrees, positive trailing edge DOWN; the Control Surfaces table's new
  column). `WingModel::BuildBodies` turns the flap's loop at every station
  about that station's hinge centre (`FlapCut::x_hinge, y_hinge`, the
  centre of the nose and cavity arcs, so the nose stays concentric with the
  pocket and the clearance holds at any angle), clamped to the section's
  own limits where the flap skin would meet the pocket's lip
  (`FlapCut::deflection_*_limit_deg`) with a note on the body's plan. The
  one helper, `DeflectAboutHinge` (wing_model.hpp), is a rotation of
  chord-normalised points about the hinge with an optional smoothstep
  blend in x.
* **The kink in the aero copy.** `WingNetworks` reads the wing's flaps:
  at every station inside a deflected flap's span the SEALED section's
  points aft of the hinge turn by the same angle, blended over ±5% chord
  (`WingPaneling::hinge_blend`) -- the slope discontinuity a vortex-lattice
  code puts at the hinge, smeared over two blends -- and the flap's end
  stations join the span stations so the kink starts and stops where the
  flap does. The gap and pocket are not in the aero model (they are not in
  anyone's). Thin or thick formulation alike.
* **Ties, links and bars in the solver** (`tools/structural_fea.py`
  HINGES AND PUSHRODS). A `tie` is a `LinearMasterSlaveConstraint` of the
  slave node's three translations on the master's -- rotations free, so
  two ties make a hinge about the line through them. An offset `link` is
  a new node rigidly offset from a structural node (u = u_on + θ_on × r:
  three slave rows on six masters, its own rotation pinned) -- a control
  horn, a servo arm. A `bar` is a `TrussLinearElement3D2N` with
  `TrussConstitutiveLaw` (E, A, ρ) between two nodes or links -- a
  pin-ended pushrod, axial stiffness and mass and nothing else. The
  LINEAR truss on purpose: a linear static solve in one step is
  self-consistent only with linear elements (the geometrically nonlinear
  `TrussElement3D2N` evaluates its residual on the displaced ends, the
  follower-load story again; on the wing case below both gave the same
  small imbalance, so it was not the culprit there). Its force is
  E A (Δu·e)/L from the ends' displacements (Kratos's own `AXIAL_FORCE`
  came back zero), positive in tension;
  the result carries `bars` (force, stress, length, ends, mass),
  `ties`, `links`, `mass_bars`. A bar's mass is in the rigid-body
  properties as a uniform rod, so free flight and the reaction check
  include it.
* **The wing's hinge, resolved headless** (`AerotelicFeaModelBuilder::
  ResolveFlapHinges`): for every chosen flap whose own wing's `Main` body
  is chosen too, `hinge_brackets` ties spread along the span -- the flap's
  node nearest the hinge centre (on its nose arc) to the main element's
  nearest (on the cavity arc), so the model's hinge line runs the nose
  radius off the section's hinge centre, a few hundredths of the chord --
  plus a horn link `horn_arm` chords below the hinge at mid-span, turned
  with the deflection, on the flap's nearest node; a servo-arm link
  `pushrod_forward` chords ahead of the hinge, as far below, on the main
  element's nearest node; and a `pushrod_diameter` steel rod between them
  (E and ρ on the FlapSpec, 4130 by default). All five figures are columns
  of the Control Surfaces table and keys of the YAML `flaps:` entry,
  written only when not the defaults. Hinge points come from the section
  cut at each station through the planform, the actor transform (the
  replica) and the operand's mirror; a symmetric wing's port flap
  (`<name> (port)`) hinges to the same `Main`.
* **Through a boolean result (2026-11-16).** The fuse keeps a flap a
  body of its own (its gap parts it from the airframe) under a name that
  says nothing of where it came from (`Body 3`), and my_drone's load
  cases choose the boolean's bodies -- so every control surface floated,
  was left out with the "no load path" note, and was missing from the
  VTK (Matt). The resolver now walks a chosen boolean's operands (nested
  booleans too, mirror flags composed): a result body IS an operand
  wing's flap when its centroid lies inside that flap's own placed mesh
  and the two volumes agree within 2% (nothing touched the flap, so the
  fused solid is the flap's mesh); its main element is the chosen body of
  the same boolean that contains the centroid of the wing's `Main` mesh
  (the fused airframe), else the largest chosen body. The hinge is then
  built exactly as for the wing's own bodies, the notes naming both the
  result body and the flap ("Body 3 of BoolOp 1 (flap 'Flap 2' of Wing)
  hinged to Body 1"); a small result body that is no operand's flap is
  named once as likely to float. DocumentTest "fea (hinge, boolean)":
  the aileron wing fused with the sphere, its three bodies chosen as a
  boolean's -- one flap hinged, two ties spanning two different bodies a
  gap apart, nothing floating.
* **The dialog.** `ResolveHinges` runs with `ResolveMasses` before the
  pre-processor and again after a trim renumbers the nodes, so a hinged
  flap is on the load path (the pre-processor's union-find unites tie
  pairs and bar ends; its DOF count adds a node per link; its mass adds
  the rods). The Support tab draws the ties (amber bars between the tied
  nodes), the links and the pushrods (red) and lists them with the
  builder's notes; the result lists each pushrod's force, stress, length
  and mass under the margins, and warns of a hinged flap with no rod (a
  mechanism: the reactions will not balance).

**Verified.** `flap_mesh_check` (101): the 15-degree flap is still a
closed body clearing the main element on its own span, its trailing edge
dropped and moved forward, the hinge keys round-trip and are absent when
default, an 89-degree ask is clamped and noted. `wing_panels_check` (42):
a quarter-chord flap over 0.3..0.7 span at 15 degrees lifts the 0012 wing
at zero incidence (C_L 0.415 -- thin-airfoil theory's 3.83/rad × 0.26 rad
over 40% of the area of an AR-11 wing), the trailing edge lowered inside
the flap's span only, 15 degrees up gives −0.415 exactly. The script's
check (`structural_fea_check.py`): a stiff plate with a 2 mm flap plate
hinged at two corners and held by a 4 mm rod -- the rod's force is W d / h
to four figures (−62.54 N, compression), the clamp carries plate, flap and
rod, the tied corners move together to 1e-12, without the rod the solve
is reported unbalanced (18%, displacements 1e11: a mechanism). The
document commandlet's hinged-aileron case (315 passing): two ties, two
links, one rod; unhinged the aileron floats, hinged nothing does; the rod
alone holds the aileron's weight moment about the line through its tied
nodes to 5% (−345 N, compression, on a 2 mm aileron). OPEN: that wing
balances only to 1e-4 .. 3e-4 from run to run (a stray sideways reaction
of up to 0.8 N against 2377 N; the rib mesh is not deterministic) where
the plate cases balance to 1e-12 with the same ties, links and rod. Not
pinned down: the linear and the nonlinear truss gave the same spread, so
the master-slave constraints' reaction bookkeeping is the suspect (a tie's
slave node may also carry a link). RealProject 46, Licence 42. Not done: a
live look at the deflected flap and the Support tab's hinge drawing.

### Trim and the hand-over of the air loads to the FEA (2026-11-14, stage 4)

Stage 4 of the flight-loads plan: the panel solution trimmed to a flight
condition and its pressures put on the structural shells, closing the loop
the plan set out to close -- lift equal to n W through the mass centre and
no moment about it, then those same pressures as the loads of the
free-flight FEA, whose load factor at the mass centre reads the trim's n
back as the check that the two models describe the same aircraft.

**The rigid trim** (`core/include/aerotelic/aero_trim.hpp`; the High Order
Panel dialog's new *Trim and Load Case* tab). A flight condition is a load
factor n, a speed and a density (SI); the weight is the mass report of the
chosen bodies with the project's point masses (both halves of a mirrored
entity), or a mass and mass centre typed full-scale; q = ρ V² / 2 gives
the lift coefficient required, n W / (q S_ref). The unknowns are the angle
of attack and the deflection of one flap of a chosen wing (the aftmost by
default) and the moment is taken about the mass centre
(`Options::moment_reference`). The method is linear in the stream only to
first order -- the wake sheds along the stream and a flap kinks the
section -- so the trim is a Newton step on finite-difference derivatives:
the base state (the Set-up tab's first angle of attack, the flap's own
deflection), α stepped 1°, δ stepped 1°, the 2 x 2 solved, then the
trimmed state solved as the dialog's one solution with its residual printed
(Trim again from there to tighten). Without a control the lift alone is
trimmed in α. The flap turns in the wing network only (`WingNetworks`'
sealed-section kink, the model's `deflection_deg` set for the build and put
back): the result says what to set on the model so the structural flap
body sits where the loads were computed. A step asking for |α| > 25° or
|δ| > 45° is refused as outside a potential flow.

**The load case** (`Entity/AerotelicAeroLoads.h`; the document's
`AeroLoadCases`, session data cleared by New and Open, not saved). The
trimmed state -- or any solution shown, at the tab's q -- is stored as
every body panel's centre, outward normal, area and Cp on each side
(`aero::PressureSample`; a cowl's mean-surface sheet is two-sided, the
solver's own rule `type == SourceAnalysis || bc.kind == Potential` for
one-sided), placed as the bodies sit, with the IMAGE about y = 0 when the
symmetry plane was on so the whole airframe is covered, and q. The
samples' own resultant, -Σ Cp n A / S_ref, reproduces the solver's force
coefficient to a few 1e-5 (the commandlet checks it; not an identity, since
the solver sums on each panel's flat frame normal and the sample carries
the curved surface's normal at the control point).

**The mapping** (`core/include/aerotelic/aero_loads.hpp`,
`aero::MapPressures`): the structural shells are a body's own triangles,
thousands of them; the panels are a few hundred on a coarser structured
grid of the same surface. Each face's centroid takes the nearest panel ON
ITS OWN SIDE -- a thin wing's upper and lower skins are a few per cent of
the chord apart, closer than the panels are to one another, so distance
alone handed an upper panel's suction to lower-surface faces near the
trailing edge; the panel's outward normal against the face's decides, and
a two-sided sheet gives its upper pressure to faces that look its way and
its lower to the rest -- then the inverse-distance mean of that panel and
its grid neighbours (the 3 x 3 block in the same network, same side), so
the field is continuous across the grid rather than a staircase and
nothing is interpolated across networks. A uniform grid over the sample
centres (cells the largest panel's size, expanding shells) keeps it
linear. Faces farther than a tenth of the case's extent from every
acceptable panel get nothing and are counted. `aero_trim_check` (18): the
trim recovers a linear model exactly and refuses a control that acts like
α; a lat-long sphere's analytic Cp onto a finer triangulation reads rms
0.10 with 8 x 16 panels and 0.028 with 24 x 48 (the blend across 22° panels
of a sin² field), every face found; a thin slab's lower faces take the
lower value when the upper panels are nearer; a two-sided sheet gives each
side its own; a linear field is reproduced within 0.008 on a 0.05 pitch.

**In the Structural dialog** the Loads tab has an *Aerodynamic pressure*
group: a combo of the document's cases (refreshed when the panel dialog
stores one) and Apply maps the chosen case (`ApplyAeroPressure`, run with
the masses and hinges after every derivation -- the floating trim renumbers
the faces too) onto the wetted faces of the regions whose body the case
paneled (the region's entity, or an operand of its boolean result), q Cp
plus the uniform pressure into `FRequest::PressurePerFace`, the field the
script already took; uncovered bodies and unmapped faces are named on the
Loads picture, which also prints the mapped resultant against the panel
method's own C_F q S and, for a trimmed case, against n W. The Result's
balance line names the case and, in free flight, compares the load factor
at the mass centre with the trim's n.

**Checked** (the document commandlet, "aerodynamic load case (stage 4)"):
the scene's wing trimmed in α alone to C_L = 0.5 (within 0.02 at the
trimmed state); its panels and image as a load case whose resultant is the
solver's; mapped onto the wing's own triangles with ≥ 95% of the faces
covered and the mapped lift within 15% of the half wing's panel lift; and
the aluminium skin flown free under that pressure with q set so the lift
is 1.5 W: the reference node reacts nothing, the script's pressure
resultant is the mapping's to 1e-6, and the skin feels 1.5 g at its mass
centre within 0.03. The dialogs themselves have not been driven by hand.

**Not done / known limits.** Sideslip is still zero. The trim is a single
Newton step (run it again to iterate). Only one control: a canard or
all-moving tail would need its incidence as the unknown, a second control
a 3 x 3 with a roll or yaw equation. Drag is not trimmed (no thrust yet:
stage 5), so in free flight the net drag shows up as a small axial
deceleration. The mapping is piecewise over the panel grid: the pressure
on a face is the panels', not the splines' continuous distribution, and a
panel grid much coarser than the shells loses the leading-edge peak (the
Loads picture says how much lift was kept). A flap deflected in the trim
is not set on the model automatically; the dialog says what to set. Load
cases are not saved with the project.

### Zero-area rib shells: a spar web in the hinge cavity (2026-11-14, evening)

Matt's FEA of my_drone's fused airframe (BoolOp 1) died in Kratos's Check
with "Element N has non-positive size" on every thread. The viewport had
been warning all along: `Detected 1208 degenerate triangles with non-unique
vertex indices` on the tail's structure mesh, which the boolean result
inherited. Traced with `wing_mesh_probe --job HT` (it writes the rib_gmsh
job of a wing's main element) and a probe of `rib_gmsh.py`'s own output:
604 rib faces with two corners on one node (x 2 for the port half), all on
the rear spar's chord at 0.65 of the chord, where gmsh had piled 45
coincident nodes. The HT's hinge is at 0.70 and a NACA 0012's cavity circle
there reaches forward to 0.645: the spar's feet were on the skin ahead of
the lips (0.662), so the validator's lip test passed, but the straight web
between the feet ran through the air of the pocket and its chord left every
rib's disc. gmsh embeds a line only on the surface it is given; a line that
leaves it comes back as a pile of nodes at the crossing. Three layers of
fix: the validator refuses a spar between the cavity's front and the lips
("runs through the hinge cavity ... move it forward of the cavity";
`wing_structure_check` 69); `rib_gmsh.py` skips a chord that leaves its
disc (shapely, 32 samples) and drops any merged face with two corners on
one node, both noted; and the model builder leaves out triangles of no
area with a note on the Mesh tab, while `structural_fea.py` refuses a
model that still has one with a readable message instead of Kratos's. In
my_drone this refuses the VT's and HT's structures (rear spar 0.65 against
a 0.70 hinge: move it to 0.62 or forward) and the Wing's was already
refused (its front spar ends inside Flap 2's pocket): no ribs or spars are
built for them until the spars move, which is what the note says.

### Load cases: the V-n diagram, the structural cases, the solver's dialog (2026-11-15)

Matt's redesign of how an analysis is set up: load cases are DEFINED once,
under **Model > Load Cases**, and saved with the project; **Analysis >
Structural (Kratos FEA)** only picks one, renders it on the built model and
solves. Decisions he confirmed: the trim runs from the Load Cases dialog
(the panel dialog lost its Trim tab); the structural tab shows the full
built model in its pictures; the definitions are saved; an aero case is
always free flight; no gust lines.

**The spec** (`core/include/aerotelic/load_cases.hpp`, `load_cases:` in
the file, `project_yaml_check`): `VnDiagramSpec` (CL_max, CL_min, V_ne,
n_max, n_min, density; weight and area `auto` or typed, SI),
`AeroLoadCaseSpec` (name, speed, density, load factor, the control flap by
entity and flap name, the solid bodies as `{entity, mirror, body}`),
`StaticLoadCaseSpec` (name, load factor, uniform pressure in the project's
stress unit, free flight with an optional reference point or support
planes/patches each with an optional `of` body, point forces, bodies).
`LoadCasesProblem` refuses nameless or duplicate cases, bad axes and an
inverted envelope. A body named that is not in the scene is kept and
skipped when the case is built, so a case outlives a renaming. The
document holds the spec (`GetLoadCases` / `SetLoadCases`,
`OnLoadCasesChanged`); New clears, Open takes the file's, Save writes it;
the solved pressure fields stay session data keyed by case name.

**The engine** (`Dialogs/FeaCaseState.h`): the Kratos dialog's whole
state -- the body picker, the support and point-force rows, the built
model, its derivation with the floating trim, the four pictures with the
patch dragging, the solve -- moved verbatim into a header both dialogs
instantiate (`AerotelicFeaCase::FState`), inline as it was inside the
dialog's translation unit. What changed: a fixed body list where there is
no picker (`ChosenFixed`), the aero pressure field set directly
(`AeroField`, no combo), and the spec read and written (`LoadStatic`,
`SaveStatic`, `LoadAero`, with `FindChoice`/`BodyOf` matching bodies by
scene name, mirror and role). The editing panels and the picture tab are
builders (`MakeLoadsPanel`, `MakeSupportPanel`, `MakeMassesPanel`,
`MakePictureTab`, `WirePatchHandles`, `FillOptions`, `DefaultChosen`).

**The trim module** (`Entity/AerotelicAeroTrim.h`): the paneling and the
trim lifted out of the panel dialog -- `FSetup`, `BuildCase`, `Derive`,
`MakeLoadCase`, `DefaultReferences`, `DefaultSymmetry`, `Controls`,
`MassAndCentre`, and `FRunner`, which panels on the game thread, solves on
a worker (base, α + 1°, δ + 1°, then the trimmed state) and delivers an
`FOutcome` with the stored load case. The panel dialog uses the same
functions for its sweeps and keeps its analysis tabs.

**Model > Load Cases** (`Dialogs/LoadCasesDialog.cpp`). *Aero*: the
envelope's inputs on the left; the V-n plot (`Widgets/VnPlot.h`, an
SLeafWidget: the positive stall boundary to V_A, n_max to V_ne, down to
n_min, back along the negative boundary; V_S and V_A marked; the
boundaries faint beyond the limits; points filled when solved, red when
outside; click adds a case, press selects, drag moves); below it the
table, one row per case: name, V, ρ, n, the control combo, a Bodies button
(a picker popup), Select, Solve, Delete, and the last trim's words. Solve
runs `FRunner` on the case's bodies (a boolean result panels its lofted
operands; the mass is the bodies' report) and stores the field; any edit of
speed, density, load factor, control or bodies clears it. *Structural*:
the table (name and load factor editable, Select, Delete, Add) over four
sub-tabs -- Bodies (the picker, rebuilt per case), Loads, Masses, Support
-- each a picture tab of the engine with its old side panel; Build Model
builds the selected case's bodies so the pictures are the real model;
every edit is committed to the document as made (the picker's OnChanged,
each field's commit, the Apply buttons).

**Analysis > Structural** (`Dialogs/StructuralFeaDialog.cpp`, slimmed):
a combo of every case ("Aero: ..." / "Structural: ..."), its summary, the
solver settings, the Result group and the output file; the Mesh, Loads,
Masses and Support pictures read-only (no side panels, no dragging); Build
Model, Solve, Cancel. An aero case without a solved field is trimmed first
by Build Model or Solve (the runner, with the progress line), the field
stored on the document, and the build or solve continues. The dialog
follows the document: cases defined while it is open appear on Reload or
at once through `OnLoadCasesChanged`.

**Checked**: `project_yaml_check` round-trips the spec through the encoder
and a file; the document commandlet sets a spec, saves, reopens and reads
it back (Document 332, RealProject 46, Licence 42; the editor build clean
after the move). The dialogs have not been driven by hand; the V-n plot's mouse
handling is untested beyond compiling. KNOWN: `project_yaml_check` dies
with a fail-fast in its mass-items check at HEAD too (the dangling
attachment load), before RESULT prints; the load-case check was moved
ahead of it and reports its own line.

### The panel method on the body triangulation (2026-11-15)

Matt's requirement, after the my_drone T-tail came out asymmetric: "the
triangulation shown in the renderer is what is used for all analyses".
Two defects started it. The higher-order code (Johnson's networks) ignored
`WingModel::symmetric` -- a tip-to-tip wing was paneled as its starboard
half with a free root edge, the plane off because the placed minimum y was
not 0 -- and a centreline fin was unsupported either way (its wake in y = 0
through the tailplane root gave Cp of -800; with the plane on the solve
threw). Behind both: the networks were a private grid, booleans were
refused, and overlapping operands were paneled separately with their
buried panels. He agreed to six recommendations and said go.

**The solver** (`core/include/aerotelic/tri_panel.hpp`,
`src/tri_panel.cpp`): constant-strength source and doublet on every
triangle of a closed body, the Dirichlet (interior-potential) form of
Morino -- zero perturbation potential just inside every panel, sources
prescribed as -(n·V∞), the doublet strengths (the outer potential) solved
for (Katz & Plotkin ch. 12). Influence of a flat triangle in closed form:
the signed solid angle by Van Oosterom & Strackee's triangle formula,
2 atan2(-R₁·(R₂×R₃), |R₁||R₂||R₃| + ...), positive on the +n side, and the
source integral ∫dS/r = Σ ρ_k ln((r₁+r₂+d)/(r₁+r₂-d)) - |h||Ω| (Hess &
Smith); panels beyond 8 radii take the point source and dipole. A body
names its TRAILING-EDGE POLYLINES; every mesh edge on one with a triangle
each side sheds a flat wake strip along the stream of strength
μ_upper - μ_lower, folded into the two panels' columns (the strip's corners
(b, a, a+Ld, b+Ld) so its normal is d × dl, the upper panel the one facing
that way); an edge with one triangle (a fin cut at the plane) or whose wake
would run into another body (the buried-edge rule) sheds nothing. With
`symmetry_y` every panel's and wake's image is added to its own column, a
body straddling the plane is cut there (`mesh_cut.hpp`) and its y < 0 side
dropped, and triangles lying in the plane (a half wing's root cap) are
left out. The surface velocity is the free stream's tangential part plus
the surface gradient of μ, fitted by weighted least squares over the
neighbours across edges and vertices that face within 60° (so the other
side of a sharp trailing edge is left out); Cp = 1 - |V|²/V∞²; forces
-ΣCp n A with the images. Direct LU to 1500 unknowns, restarted GMRES on
the Jacobi-scaled system beyond (the Dirichlet matrix has -1/2 on the
diagonal and converges in a few dozen iterations: 6000 unknowns in 0.5 s
against 19 s by LU), refused past 20,000 with a message that says to
coarsen the Mesh tab. Also here: `EdgesOnPolylines`, `ComputeMeshStats`
(count, edge lengths, worst aspect = longest edge over shortest altitude,
slivers, closed, outward), `TrianglesNear` (the proximity warning),
`CutSection` with a panel mask and `BinnedLoads` for the loading plots.

**The aero copy** (`WingModel::BuildAeroMesh`): a wing with flaps is
paneled as ONE sealed body on the same stations as `BuildMeshes` (tip to
tip when symmetric, the derived root section and root bay included), every
deflected flap entering as the kink of the sealed section about its hinge
(`DeflectAboutHinge`, blended over 5% of chord, clamped to the section's
limits), the flap's end stations seeded -- the vortex-lattice view of a
flap, since no potential solver can see a 4 mm slot through panels larger
than the slot. Without flaps the aero copy is `BuildMeshes()`' own "Main",
the very triangles the viewport shows. Its trailing edge is handed over as
the ring's seam VERTICES, not a sampled curve: a flap's end makes the
trailing edge step from one station to the next, and a polyline sampled on
its own missed the two sloped edges there, which shed no wake and cost a
third of the lift (0.276 against 0.397 once they shed).
`panel::LoftTrailingEdgePolylines` does the same for a tagged loft.

**The trim module** (`Entity/AerotelicAeroTrim.h`, rewritten): `BuildCase`
collects every chosen entity's aero bodies -- a wing's aero copy, every
other lofted entity's own placed triangles (`GetPlacedMeshes` at tolerance
0, the Mesh tab's grid) with the trailing edge its loft tags, a boolean
result as its operands' aero copies (recursively), the reflected copy of a
mirrored entity when the plane is off -- then FUSES every group of bodies
whose bounds overlap through the mesh boolean into one closed surface, so
nothing of one body lies inside another; the fused triangles are handed
back to their entities by the nearest original surface (`MeshSdf`), which is
how each entity keeps its own force breakdown and span loading
(`FShare::Mask`). A fuse the boolean refuses leaves the bodies separate
with a warning. The case carries a MESH REPORT: per body the triangle
count, edge lengths, worst aspect, slivers, closedness; what was fused; a
warning for anything left overlapping within a panel of something else.
`DefaultSymmetry` now also turns the plane on for a symmetric wing.
`MakeLoadCase` hands every panel to the structure as its own sample (one
"network" per panel, so the structural face that IS the triangle takes its
value exactly). `ShowAeroMeshInViewport` puts the bodies that will be
solved into the main 3D view, grey, flat, with their edges, until hidden.
`FRunner` is unchanged in shape; its report begins with the mesh report and
ends with the solver's statistics.

**The dialog** (Analysis > Panel Method; the file keeps its name): the
picker takes boolean results; the "Paneling" group is gone and a "The mesh
that will be solved" group reads the report, warns, and has the switch
that shows the mesh in the 3D view and a button to rebuild the report; a
Fuse switch (off panels the bodies separately, buried panels and all, for
comparison). The surface tab paints every panel as a flat facet of its own
Cp with the edges drawn (a checkbox in the colour-bar popup turns them
off), so the mesh is in plain sight. The span loading cuts a wing's own
triangles of the fused surface (a tip-to-tip wing shows both halves, an
imaged one its image); "All bodies" bins every panel. The polars' per-body
columns are the entities' shares. The help was rewritten.

**Span Loading fixed on my_drone (2026-11-16).** Matt's Cl·c plot was wrong
three ways, all found by replaying the tab headlessly
(`%TEMP%\aerotelic_sym\span_probe.cpp`, not in the repo):
1. With the plane on -- the default for my_drone, whose wings are symmetric
   -- the fin's pressures ran to Cp -5e9. `BuildCase` had fused the fin
   nudged by a millionth of the configuration (the boolean refused the exact
   fin-root-on-boom-cap contact), so its trailing edge lay 2e-6 off y = 0;
   cut at the plane, the wedge at the trailing edge left slivers 2e-6 wide
   facing their own image, and the gradient fit across them exploded.
   `tripanel::Solve` now puts every vertex within 1e-5 of the configuration's
   diagonal of the plane ON it before the cut (noted in the body's notes).
   The nudged fin then solves as the exact one (`tri_panel_check`: max |ΔCp|
   4e-4).
2. A cut exactly on a ring of the mesh -- the root of a tip-to-tip wing at
   y = 0, every eighth of the HT whose 20 stations coincided with the 20 cut
   stations -- counted each edge lying in the plane from both triangles:
   twice the load at the root, spikes at ±0.125, ±0.25, ±0.375 of the HT,
   and at the tips the cap's triangles (length 2.6 for a 0.21 chord, l/q
   negative). `CutSection` treats a vertex on the plane as on its positive
   side, so an in-plane edge is found once and an in-plane triangle not at
   all; and the dialog now cuts at the centres of the `kLoadCuts` bands
   (2.5%, 7.5%, ... of the semi-span), never at the root or tip stations.
3. With the plane on, a tip-to-tip wing was cut at -s on the solved body,
   which is the starboard half only: the plot showed half the wing spread
   over the whole axis with the elliptic fit over the half. The image cut
   (the plane on) now comes first, the tip-to-tip cut without it.
4. Later the same evening Matt saw the tailplane's cl asymmetric at 8° with
   the plane OFF (the wing was symmetric). The fin's trailing edge lies in
   y = 0, and its wake sheet ran along the tailplane's root a fraction of a
   millimetre from the root panels; its strength is zero by symmetry, but the
   coupling left the tailplane 30% different port to starboard (removing the
   fin's wake alone made it symmetric to 1%, removing the fin exactly). Now
   an edge lying in y = 0 with the free stream in that plane and no plane
   option sheds nothing (`BodyResult::centreline_edges`, a note) -- the same
   answer the plane-on rim rule gives; a sideslip sheds it. The fuse-retry
   nudge is in x and z only, so a centreline body stays on y = 0. The T-tail
   regression (`tri_panel_check` case 6: fin + tip-to-tip tailplane fused,
   8°, plane off) is symmetric to 0.0% and equals the plane-on solve.
5. What Matt had actually been looking at (found by the `-AerotelicPanelSmoke`
   screenshot): the tab opened on "VT (1 of 4)", the fin, listed first because
   the views followed the boolean's operand order. A fin's loading is a side
   force, about zero in symmetric flow and a hair negative here, so its
   dashed "elliptic, same integral" curve sat below the axis while C_L was
   positive. The views now run All bodies, the lifting surfaces by span, then
   the fins; a fin's view is titled "side loading of a fin, root to tip" with
   y / q and cy and no elliptic reference.
**The span-loading optimiser (2026-11-16, Matt's ask, now
`core/src/tools/span_load_optimizer.cpp`, target `span_load_optimizer`).**
`span_load_optimizer <project.yaml> [--wing Wing] [--tail HT] [--alpha 4]
[--budget 570] [--out file]` runs Nelder & Mead's downhill simplex on ten
variables -- the wing's chord multipliers at η 0, 0.5, 1 (a three-pole
quadratic Bézier leading and trailing edge anchored on the baseline
quarter-chord line, so the wing does not move) and twist poles at the same
stations, the tailplane's chord root/tip and twist root/tip (its planform
converted to the same anchored form) -- bounded to 0.6..1.6 × chord and ±8°,
against the relative RMS distance of the "All bodies" 40-bin lift from the
ellipse of the same integral, each evaluation the dialog's own pipeline
(aero copies, fuse, plane on, 1.7 s on my_drone). Span, dihedral, sections,
flaps, structure and placement are held. It writes a NEW project file
(`<project>_elliptic.yaml` by default) and never touches the input. The
simplex was chosen because the objective is a noisy black box (a parameter
change moves triangles and seams); on my_drone at 4° its 646 evaluations
converged in 166 s, 0.156 → 0.045, L / q 0.398 → 0.426, with the wing's mid
twist pole on its +8° bound. The result's "All bodies" plot follows the
ellipse except the two notches where the wing is buried in the fuselage.
With the fixes my_drone's fused solve with the plane on gives C_L 0.1056
(0.1057 without the plane) at 2°, every body's Cp within -0.9..1.0, the
Wing's loading symmetric with L/q 0.2074 either way, and at 8° the
tailplane's loading port against starboard within 1% with the plane off
(the rest is the boolean's seams, which differ a little side to side).

**Checked**: `tri_panel_check` 27/27 -- the sphere Cp = 1 - 9/4 sin²θ to
0.083 worst and 0.016 mean on 2688 panels, μ = x/2, no net force, GMRES
equal to LU to 1e-9; the half wing with its image gives C_L 0.361 from the
wake and 0.366 from the pressures against the higher-order code's 0.374
and lifting line's 0.349, and EXACTLY the same wake lift as the symmetric
wing built tip to tip without a plane; the section cuts integrate to the
lift; the flapped aero copy lifts 0.397 at zero incidence against the
higher-order code's 0.413 (thin-airfoil estimate 0.25-0.35), converges to
0.373 on twice the grid, mirrors for the opposite deflection, and every
trailing-edge edge sheds. On my_drone (a probe, not committed): the five
bodies paneled SEPARATELY blow up exactly as the theory says (Cp -2968 on
the boom buried in the fuselage), FUSED they solve to Cp -3.7..1 in 0.4 s
on 6322 triangles with a perfectly symmetric pressure field. The document
commandlet's stage-4 step runs on the new module.

**The first live run hung (2026-11-16)**: Matt ran the Panel Method on
my_drone's BoolOp 1 and the application froze. The log showed nothing from
the panel code; a headless replay of `BuildCase`'s pipeline stage by stage
found the fin's aero copy at the viewport tolerance coming out as 484,616
triangles with 325,799 slivers after 161 s, on the game thread. The
sealed section was closed with `CloseTrailingEdge`, which takes the FIRST
AND LAST points of whatever contour it is handed as the trailing-edge ends
and welds them together; the loft's refinement evaluates the section at
partial parameter sets while probing a blended station (the fin's NACA
0006 root blending into 0012), so arbitrary probe points were welded,
the chordal test never converged, and the loft ran to its caps of 400
stations by 1200 points. The closure is now decided point by point from
the point's own parameter and chord position (the same quadratic blend
over the last 30% of the chord), `BuildAeroMesh` throws if the loft hits
a cap rather than return the runaway, and `tri_panel_check` has the fin
as a regression (430 triangles in 0.02 s). The same replay showed the
mesh boolean refusing the fin against the boom -- a fin-root vertex lying
exactly on the plane of the boom's end cap, an exact degenerate contact --
so `BuildCase` retries a refused fuse once with the second body nudged by
a millionth of the configuration along an oblique direction, and notes
it; my_drone then fuses into one surface of 6,940 triangles and solves
in 0.2 s.

**Known limits**: a thin cowl wall under the Dirichlet formulation is
ill-conditioned when its panels are larger than the wall (refine the cowl);
the fuse of overlapping bodies happens on the aero copies, so the aero
surface near a flap differs from the structural bodies' (sealed against
gapped) and the pressures there land on the structural faces by nearest
centre as before; sideslip needs the plane off; constant panels want two to
four times the count of the curved higher-order panels for the same
accuracy, which the Mesh tab controls.

## The Model menu and the material library (2026-11-07)

**Geometry became Model.** The menu that holds the airfoils, the
booleans, the units and the scale is called **Model** now (every "Geometry
> Units" / "Geometry > Scale" in the tooltips, the hints and this README
reads Model); `FillModelMenu` in `MainShell/AerotelicMainShell.cpp`. It
gained **Model > Material Properties**, the material library.

**What a material is, where it lives.** `aerotelic::Material`
(`core/include/aerotelic/materials.hpp`) carries, besides the four
figures (density, Young's modulus, Poisson's ratio, allowable stress --
SI as ever), a `category` ("Metal", "Composite", "Wood", "Foam", "SLA
resin", "FDM thermoplastic", or whatever the user types) and a `source`:
where the figures came from and the convention they follow, which every
preset now states (the handbook or data sheet, the condition, what the
allowable is). The library is the presets followed by the user's own
materials, kept in ONE file per user --
`%LOCALAPPDATA%\MS2 Aerodynamics\WingDesigner\materials.yaml`, beside the
licence (`materials:` a list of `{name, category, density, youngs_modulus,
poisson_ratio, allowable_stress, source}`; `WriteMaterialsYaml` /
`ReadMaterialsYaml` in core, `Entity/AerotelicMaterialLibrary` in the UE
module: `All`, `Custom`, `Find`, `FindMatching`, `SetCustom`, a path
override for the tests). An entity keeps a COPY of the material it is
given (name and figures, in the project file as before), so editing or
removing a library material changes nothing already assigned until it is
picked again, and a project opens the same on a machine without the
library. A user's material may not take a preset's name, names are
unique, and a material needs a positive density and modulus, a Poisson's
ratio in [0, 0.5) and a non-negative allowable
(`aerotelic::MaterialProblem`); the file is written on every change, and
an unreadable one is set aside as `materials.yaml.unreadable` rather than
overwritten.

**Model > Material Properties** (`Dialogs/MaterialLibraryDialog`) is
three tabs:

* **Materials** -- one row per material (the user's in bold): name,
  category, density, Young's modulus, Poisson's ratio, allowable stress
  (in the project's units; the header says which) and the source. Any
  column header sorts the table (`SHeaderRow` sort mode, ascending then
  descending; ties by name), the figures compared as numbers and the
  text case-insensitively. Hover a row for its full source; double-click
  one to take it to the Custom tab as a starting point. The woods the
  hobby trade builds from were added the same day: balsa in three grades
  (contest-light 100, medium 160, hard 240 kg/m^3 -- the Wood Handbook's
  balsa figures scaled in proportion to density after Borrega & Gibson
  2015), American basswood, Eastern white pine, yellow-poplar, Coast
  Douglas-fir (Wood Handbook Table 5-3, 12% moisture, nu_LR from Table
  5-1, allowable = compression parallel to grain) and two three-ply
  plywoods -- aircraft birch and poplar lite-ply -- at two-thirds of
  the solid wood along the face grain (ANC-18), beside the spruce that
  was already there.
* **Custom** -- the user's materials on the left; on the right a "Start
  from" list that copies any material's figures into the fields, the
  name, the category, the four figures in the project's units, a
  source / notes box, and Add as new / Update selected / Remove selected
  / Clear fields. Each of the three writes the file at once and says so
  on the status bar (and in the tab), or says why not.
* **Help** -- how to use the two tabs, how a material is assigned, the
  conventions behind each family of presets, and the citations: MMPDS-01
  and the ASM Handbooks for the metals, the USDA Wood Handbook
  (FPL-GTR-190) for spruce, Evonik's ROHACELL sheet for the foam, the
  Formlabs / Siraya Tech / Anycubic data sheets (post-cured; Anycubic's
  ranges taken at their conservative bounds) for the resins and the
  Prusament / Bambu Lab / Polymaker / Markforged / Stratasys / 3DXTech
  sheets (as printed, flat orientation) for the FDM thermoplastics, with
  the caveat that these are typical values, not design allowables.

**The alloy tables (2026-11-07, evening).** Matt asked for at least ten
alloys each of aluminium, steel, magnesium and titanium, and for the
sources to be ones whose figures can be redistributed publicly and
commercially. Every new row comes from one source: MIL-HDBK-5J
(*Metallic Materials and Elements for Aerospace Vehicle Structures*, US
DoD, 31 January 2003), a US Government work with Distribution Statement
A, public domain -- the FAA re-issued the same data as MMPDS-01, and
Battelle's later MMPDS editions are copyrighted and sold, which is why
the handbook's 2003 edition is the one cited. The PDF was downloaded
from everyspec.com and its 1733 pages text-extracted with pypdf; each
row's `source` names the handbook table, specification, product form,
condition, thickness range and basis, and the two strengths in ksi
(ksi x 6.894757 = MPa, lb/in^3 x 27679.9 = kg/m^3). Convention, unlike
the seven original metal rows (typical values): the allowable is the
handbook's design *minimum* tensile yield, A-basis where given else
S-basis, longitudinal; so these allowables sit 5-15% below the typical
yield of the same alloy, and the magnesium castings' "any area" minimums
sit far below test-bar figures. Where the handbook leaves Poisson's
ratio blank (CP titanium, Ti-5Al-2.5Sn, SP-700 and the three beta
alloys) a literature value is used and the source says so. Added:
aluminium 2014-T6, 2090-T83, 2124-T851, 2219-T87, 5052-H34, 5083-H321,
6013-T6, 7050-T7451, 7055-T77511, 7475-T761, A356.0-T6, A357.0-T6;
steels 1025, 4130 (125 ksi), 4140 (180), 4340 (200), 300M, D6AC,
4330V, H-11, maraging 250, AerMet 100, PH13-8Mo H1000, 15-5PH H1025,
17-4PH H1025, 17-7PH TH1050, 301 annealed and half hard, A-286;
magnesium AZ31B-F, AZ61A-F, ZK60A-T5, AM100A-T6, AZ91C-T6, AZ91E-T6,
AZ92A-T6, EZ33A-T5, QE22A-T6, ZE41A-T5; titanium CP grade 2 and 4,
Ti-5Al-2.5Sn, Ti-8Al-1Mo-1V, Ti-6Al-2Sn-4Zr-2Mo, Ti-6Al-4V STA,
Ti-6Al-6V-2Sn, SP-700, Ti-13V-11Cr-3Al, Ti-15V-3Cr-3Sn-3Al, Ti-10V-2Fe-3Al.
`mass_properties_check` counts at least ten of each and checks the
Ti-6Al-4V STA row against the handbook.

**Sources and redistribution (audit of 2026-11-07).** Of the sources the
presets cited, the public-domain ones are MIL-HDBK-5J, the USDA Wood
Handbook (FPL-GTR-190) and ANC-18 (US Government works), and MMPDS-01
was released as an FAA report through NTIS with no copyright notice
(prepared under contract, so not formally a 17 USC 105 work, but
equivalent to MIL-HDBK-5J, which is). The ASM Handbooks are copyrighted
by ASM International, whose terms require written consent to reproduce
any of their material (the 4130, 17-4PH and AZ31B rows and the co-cited
aluminium and Ti-6Al-4V rows). Every manufacturer data sheet (Formlabs,
Siraya Tech, Anycubic, Prusament, Bambu Lab, Polymaker, Markforged,
Stratasys, 3DXTech, Evonik, AK Steel/Cleveland-Cliffs) is copyrighted
and most of the sites' terms of use say personal / non-commercial use
only; individual factual values are not copyrightable in the US (Feist
v. Rural, 17 USC 103(b)), but the terms are a contract and the EU has a
separate database right.

**The split, and presets as YAML (2026-11-07, night).** Matt's decision:
ship only what may be redistributed, move the rest into the user's own
library. So the presets are now DATA -- `core/data/materials_presets.yaml`,
69 rows, every one from MIL-HDBK-5J, the Wood Handbook / ANC-18 or no
one's figures (the two representative laminates) -- and
`core/src/materials.cpp` holds no material at all: `core/CMakeLists.txt`
reads the file at configure time into a byte array
(`build/generated/materials_presets_yaml.inc`, a configure dependency,
so an edit to the YAML re-runs configure and rebuilds; `configure_file
COPYONLY` keeps the timestamp still when the bytes did not change) that
`MaterialPresets()` parses once with `ReadMaterialsYaml`. The seven
original metal rows lost nothing: public-domain MIL-HDBK-5J rows of the
same alloys were added under new names (`Aluminium 2024-T3 sheet`,
`7075-T6 sheet`, `6061-T6 sheet`, `Steel 4130, normalised`, `Steel 17-4PH
H900`, `Magnesium AZ31B-H24 sheet`, `Titanium Ti-6Al-4V annealed sheet`),
since a preset's name may never change and the old names now belong to
the restricted rows. The 42 restricted rows (the seven ASM-typical metals,
the ROHACELL foam, 24 resins, 10 filaments) went to
`core/data/materials_restricted.yaml` -- NOT embedded, NOT staged, kept in
the tree so they are not lost; delete it before publishing the repository
-- and were merged into Matt's `%LOCALAPPDATA%\MS2
Aerodynamics\WingDesigner\materials.yaml` (his one existing custom entry
kept, the previous file set aside as `materials.yaml.before-2026-11-07`),
where the dialog lists them in bold like any material of his. A one-off
`aerotelic_materials_split` tool (classify by source keyword, write both
files, merge into the user's) did the migration and was then removed.
`WriteMaterialsYaml` now streams the figures through the emitter at 12
significant digits -- a double assigned to a `YAML::Node` is stringified
at full precision on assignment, which is why the files used to read
`0.33000000000000002`; the already-written files were rounded in place.
Every reference to the old names moved to the new ones
(`StructuralFeaDialog`'s smoke-test default, the commandlet tests' 2024-T3
skins; the shells-over-core test builds its own round-figure foam instead
of the ROHACELL preset). `mass_properties_check`: the embedded presets
parse (>= 60), no preset cites the ASM Handbook or a data sheet, the
restricted file parses to its 42 complete rows with their figures, and
the library YAML writes 0.3 as 0.3.

**The ratio columns (2026-11-07, night).** The Materials table gained
E/Ï, âˆšE/Ï, G/Ï, âˆšG/Ï and Ïƒ/Ï -- Ashby's indices for a tie, a beam, a
shaft (section fixed; radius free) and specific strength, G the isotropic
E / (2 (1 + Î½)) -- computed from the four figures in the project's units
(`IndicesOf` in `MaterialLibraryDialog.cpp`), each sortable like the other
columns (the order is unit-independent); the window grew to 1640 px to
hold them and the Help tab explains them.

**Scene tree > Material Properties slimmed.** The per-entity dialog no
longer edits figures. One list -- *Not set*, *An asserted mass*, then
every material of the library, plus the entity's own figures when they
match nothing in the library (an edited copy, a material since changed
or removed, a file from elsewhere) -- a skin thickness field (or, for an
asserted mass, the mass), and two read-only tables: the picked
material's card (category, the four figures, the source) and the
entity's geometry (enclosed volume, surface area, closed or open,
material volume, what it would weigh). Picking copies the library
material onto the entity; OK stores it as before.

**Tests.** `mass_properties_check` (102): every preset has a category and
a source; a material round-trips through the library YAML with every
field; an empty file is an empty library; a nameless entry and a figure
that is not a number are refused; `SameMaterial` and `MaterialProblem`.
The document commandlet's new "material library" step points the
library at a temp file: empty without a file, the presets alone in
`All`, a user's material accepted, written, found by name and matched by
figures (an edited copy not), a preset's name / a repeated name / a
missing modulus refused leaving the library as it was, and the file read
back with every field.

## How the standalone build is put together

* `Source/AerotelicUE.Target.cs` -- the game target that becomes `AerotelicUE.exe`.
  The module is `Runtime` type; editor-only code (the legacy Window -> Aerotelic
  tab, World-Outliner selection fallback) is compiled only for the editor target.
* `Source/AerotelicUE/Standalone/` -- `AerotelicGameMode` (studio lighting,
  grey backdrop, command-line project), `AerotelicCameraPawn` (orbit camera,
  click-to-select, view presets), `AerotelicPlayerController` (cursor/input
  mode, hosts the frame over the viewport and confines the 3D rendering to
  the frame's view hole via the viewport client's split-screen table).
* `Source/AerotelicUE/MainShell/` -- the frame: `AerotelicMainShell` (menu
  bar, toolbars, layout, status bar), `AerotelicCommands` (every action with
  label/tooltip/shortcut), `AerotelicSceneTree`, `AerotelicDesignDock`
  (private `FTabManager` hosting the Design tab), `AerotelicDesignPanel`
  (selected entity's panel), `AerotelicTransformDialog`.
* `Source/AerotelicUE/Dialogs/` -- one `Build*DesignContent` per entity
  type, dispatched by `EntityDesignContent`; these are the panel contents
  shown in the design dock.
* `Widgets/CurveTabControls` -- the shared panel chrome (degree spin, control
  buttons in a wrapping row, info label, metric row, group box, Help tab,
  `ResetCurveFromSpec` / `ResetCurveToLine`). `Widgets/PromptDialogs` has
  the modal string and circle-radius prompts.
* `Widgets/SceneView` -- an engine-rendered 3D view inside a dialog: a scene
  capture (`Standalone/AerotelicSceneViewActor`, with its own backdrop)
  draws a chosen set of actors into a render target the widget shows,
  orbit/pan/zoom as the main camera, overlays on top. The capture is on
  demand -- for 1.5 s after any change (camera, size, content), nothing
  while idle -- and deliberately not a single frame: a procedural mesh
  created this frame reaches the capture before its vertex colour stream
  does and comes out white for several frames (seen 2026-10-26; the main
  view, redrawn every frame, never shows it). `-AerotelicSceneViewEveryFrame`
  switches to continuous capture for comparison. `Widgets/ColorBar`
  and `Widgets/LinePlot` are the colour scale and the x-y chart the
  analysis dialogs draw results with; `Standalone/AerotelicColoredMeshActor`
  is a vertex-coloured mesh (a field on a surface) seen by captures only.
* `Widgets/InputSink` -- wraps each frame panel so unhandled mouse buttons
  and wheel turns stop there instead of bubbling to the game viewport (the
  frame is a viewport overlay, i.e. a child of the SViewport; without this a
  right-click on a tree row reached the viewport, which captured the mouse,
  and the context menu never opened).
* `Entity/AerotelicDocumentSubsystem` is an engine subsystem, so the same
  document object serves the standalone app, the Editor host and the test
  commandlets.
* `Config/DefaultEngine.ini` -- starts in the engine's empty `Entry` map (no
  project map asset is needed), fixed exposure, no Lumen/bloom/motion blur,
  near clip 0.5 (models are a few units across), UI at 1:1 scale.
* Docking note (spike, 2026-10-09): Slate's docking system works in the
  standalone game target -- tabs stack, tear off into floating windows,
  re-dock into a tab well and split the column -- provided the tabs live in
  a private `FTabManager` (child of the global one). Tabs spawned from the
  global manager's nomad spawners can re-dock but may not split. Two more
  findings: a tab with `CanEverClose(false)` also pins its floating window
  open (the window asks every tab before closing); and after a tab is
  closed in a floating window, `TryInvokeTab` restores that window from the
  manager's collapsed areas, so the dock re-opens the tab by restoring a
  fresh primary area into the column instead.
* `tools/mouse.ps1` -- blind UI automation (click, right-click,
  double-click, drag, held drag, key presses, window list, close main
  window) used with `tools/screenshot.ps1` to verify the app without a human
  at the keyboard.

## Known limits of this prototype

* No new modelling functionality beyond WingDesigner's: this is a port.
* Transform dialogs open just to the right of the scene tree, so they do not
  cover the 3D view's centre; a second, third and later dialog cascade down
  and to the right. Drag any of them wherever you like.
* Not yet carried over from the Qt version: Show Intermediate Features and
  the STL dialog's mesh preview in the viewport. A section plane cuts without
  capping (see above), and the engine cannot rasterise SVG reference
  images.
* The core carries a higher-order panel method (Johnson, NASA CR-3079:
  curved panels, linear sources, quadratic doublets, closed-form influence
  coefficients, wakes) in `core/src/panel_integrals.cpp`,
  `panel_method.cpp` and `wing_panels.cpp`, checked against the report's
  cylinder, sphere, circular and rectangular wing cases
  (`tests/panel_method_check.cpp`, `wing_panels_check.cpp`), and drives
  Analysis -> High Order Panel. Not implemented from the report: the design
  networks (types 3-6) and the continuous doublet spline of its appendix
  B.3, so surface pressures on coarse thin wings read a few percent high
  (lift from the wake doublet strength is exact). A tip whose chord is
  under 2% of the root (`WingPaneling::collapse_tip_fraction`) is
  collapsed to a point -- one apex unknown under the potential condition,
  a column of triangular panels -- rather than paneled as a sliver of two
  dozen corner unknowns a millimetre apart (which gave the P-38 tip Cp of
  -260 and a negative tip load) or pulled in short of the point (which
  leaves the tube open at a finite chord, where the ending doublet sheet
  acts as a bound vortex: the tip strip then carried three times its
  neighbour's load). The collapsed thick tip is sound at the dialog's
  defaults and up to about 12 chordwise panels; at 16 or 20 chordwise the
  tiny leading-edge panels of the last strips still go wrong (Cp of -40
  to -2000 at the very tip), so refine a pointed-tip wing spanwise rather
  than chordwise. Bodies other than wings are networks built from their
  lofts, not from their triangulations (a triangle mesh has no structured
  grid for the method's splines), so boolean results and propellers
  cannot be paneled; a fuselage or a primitive is a closed source body,
  and a nacelle is a lifting annular sheet with a ring wake at its tagged
  rim unless that rim is buried in a body behind it (2026-11-13, *The
  lifting configuration*); a loft whose end ring has collapsed to
  a line (the P-38 boom's nose and tail: zero half-width, finite height)
  gets no cap there, since a fan on a line is a ring of panels of no area
  whose frames are NaN and took the whole solution with them; bodies that
  penetrate each other solve, with the junction panels inside the other
  body left as they are (the P-38's fin root inside its boom reads Cp
  -120 there, which is why the colour range is a percentile one).
  Sideslip is accepted as an input but must be zero for now: a non-zero
  angle would need the symmetry image dropped, the solver's zeroing of
  the mirrored side force and roll/yaw moments (`panel_method.cpp`, the
  `mirrored` branch of the loads) removed, and the wake lift integrated
  along the real span rather than |dy|.
* Conditions on the end columns of a wing under the potential
  (interior-potential-zero) formulation, 2026-10-27, after the P-38 wing
  showed Cp -30 on its root and tip columns with a smooth Î¼ and a root
  strip of three times its neighbour's load. The edge-midpoint and corner
  unknowns of a type-2 network only exist on its boundary, and under the
  potential condition they were collocated 1e-4 of a panel from the edge
  (`Options::edge_epsilon`), where the near-field potential of the
  neighbouring panel loses precision: the centre strengths hid it, the
  spline gradient -- the surface velocity -- did not. Now (a) those
  points are collocated half way from their lattice point to the owning
  panel's centre (`potential_edge_inset`; a fraction of the way, not of
  the diameter, which overshot the centre of a narrow column and landed
  by the opposite edge); (b) an edge on the symmetry plane or abutting
  another doublet network takes that edge's own exact condition -- zero
  normal gradient, continuity -- instead (`potential_edge_conditions`),
  since two potential conditions a fraction of a panel apart are nearly
  the same equation and the narrow root column's Î¼ oscillated at 12 x 16
  (Cp -800); a free edge keeps the potential condition (Î¼ = 0 is wrong on
  a thick body, whose Î¼ is the outer potential), and an apex takes it too
  even on a wake-shedding edge (a gradient condition where the surface
  pinches to nothing is meaningless; the wake column it heads carries the
  apex's zero jump, as a pointed tip should); (c) where the influence-sum
  velocity's interior side misses Vâˆž by more than
  `interior_velocity_tolerance` (1.0 Vâˆž -- a thin section's healthy
  panels miss it by a few tenths) the panel's velocities are taken from
  the identity V_lower = Vâˆž, V_upper = Vâˆž + Ïƒ n + âˆ‡Î¼ instead, which
  catches the tip panels sitting by tiny neighbours where the B.2
  spline's jumps act as vortex lines (the sum there was 3 to 6 Vâˆž with Î¼
  smooth); the sum stays the default because it is the more accurate
  where sound (the default wing's pressure lift lands 2% from its wake
  lift, against 7% by the identity throughout). With all of that the
  P-38 wing's loading is smooth and positive to the tip at the dialog's
  12 x 10, the pressure lift within 2% of the wake lift, the image
  within 1% of the explicit full wing. One residual: with the root
  station pinned to the plane the root strip reads 7% under its
  neighbour at 12 x 10 and 22% at 12 x 16 (the pinned root and the
  tilted next station make the root panels skewed; the solver's thin
  sheet, run in the core tests, shows no dip; without the pin the root is smooth at 10
  spanwise but blows up at 16), so take the root strip of a wing with
  root dihedral with a pinch of salt. `edge_epsilon` = 1e-4 still
  governs velocity-condition networks and wake heads (at 3e-3 and above
  the points no longer register on the wake abutment and the lift is
  lost).
* The post-processing widgets (the capture view, the colour bar, the
  plots) cannot be exercised by the commandlets (no Slate there). The one
  automated run is `run_aerotelic_dev.bat`'s switch
  `-AerotelicPanelSmoke` (with or without a project; an empty scene gets a
  default wing; no welcome screen): the High Order Panel dialog opens,
  solves at 0 and 4 degrees (or the list given by
  `-AerotelicPanelSmokeAlpha=<list>`; a single angle pictures the
  forces-and-moments table instead of the charts; `-AerotelicPanelSmokeRe=`
  sets the Reynolds number per unit length, e.g. 1e8 for a transition
  front on my_drone), steps through its three result tabs saving
  `Saved/Screenshots/panel_smoke_{surface,transition,cf,loads,polars}.png`
  (the transition and cf pictures only with a Reynolds number), and quits.
  Look at the pictures. With `-AerotelicProject=<path>\p38.yaml` it
  solves the whole P-38 (seven bodies, ~2400 unknowns, a few seconds a
  case) and the pictures show the multi-body views: the eye-lit Cp on
  every body, the wing's loading with cl, the per-body polars with the
  total.
* The wing Control Surfaces tab carries trailing-edge flaps only (a table
  of span extent, hinge chord fraction at each end, gap and side gap, drawn
  on a plan view). The cut is made in every section plane with no boolean
  operations (`core/src/section_cut.cpp`; the main element stays one closed
  body with a pocket per flap, `TriangulateLoftChain` in `mesh.cpp`); the
  pocket is the flap's span widened by the side gap at each end. The flap
  deflects about its hinge (2026-11-14: the body turned per section, the
  aero copy kinked, the FEA tying and pushrodding it to the main element;
  see the Hinges section). Not yet: dragging the hinge on the plan view,
  slats, a flapped wing's STEP export (still the one-piece wing), the gap
  flow in the aero model, and hinge brackets at the true hinge centre (the
  tied nodes lie on the nose and cavity arcs, the nose radius off it).
* A propeller blade's mesh is trimmed at the hub
  by its span range rather than a box cut (exact without rake). A nacelle
  with chevrons still goes through OCCT. (The lattice limits that stood
  here -- reconstructed strut cells, axis-aligned honeycombs, the cost of
  a thin wall on a large part -- went with the lattices on 2026-11-08.)
* Legacy project files: WingDesigner's older format keys entities by `id`
  with a display `label` (`Projects/cessna_172.yaml`); the label becomes
  the name and the raw `features` graph is ignored (the mirror nodes it
  holds are covered by the entity's own `mirror` flag; its booleans are
  not recovered -- only the current `booleans:` list is read).
* 3D PDF: **not yet opened in Adobe Acrobat.** The writer is checked
  against ECMA-363 and ISO 32000-1 clause by clause, and
  `pdf3d_check` validates every size and offset in both containers, but
  no structural check can tell whether Acrobat's U3D loader accepts the
  file -- in particular whether it honours the no-compression profile
  bit, which the specification requires of every reader but which few
  writers exercise. Open `core/build/aerotelic_3d_sample.pdf` (a sphere,
  a box and a half-transparent cylinder) before trusting the feature; if
  the model does not appear, the fallback is to implement the
  specification's arithmetic coder (ECMA-363 clause 10 and Annex A.3.1,
  about 120 lines) and write the compressed profile instead. Only
  Acrobat and Reader display 3D annotations at all; other PDF viewers
  show the page and the frame but no model, which is a property of the
  format, not of this writer. The PDF-side dictionaries were checked
  against a known-good SOLIDWORKS 3D PDF, which differs only in
  carrying PRC where this carries U3D.
* Build gotchas: a TArray must not be appended with a reference to its own
  element (`Pts.Add(Pts[0])` reallocates under the reference); if a crash
  leaves `CrashReportClientEditor.exe` running it holds the module DLL and
  the next link fails with LNK1104 -- kill it first.
* The packaged build is `Development` configuration (native file dialogs via
  the DesktopPlatform module are not available in `Shipping`).

## Section aerodynamics: conformal map, re-fit, sensitivities (2026-11-11)

**Analysis -> Section Aerodynamics** (and **Analyse section...** in the
Airfoil library) is the two-dimensional aerodynamics of one airfoil per
unit span, and the tool for re-representing a library airfoil with fewer
design variables while watching what that costs. Everything lives in the
core (`fft.hpp`, `fourier_periodic.hpp`, `periodic_spline.hpp`,
`conformal_airfoil.hpp`, `section_aero.hpp`, the `ApproximateCurve` in
`nurbs.hpp`, `Airfoil::Refit` / `CompareAirfoilFit`); the dialog is
`Dialogs/SectionAeroDialog`.

**The method registry.** `section_aero.hpp` fixes one request (the
contour, the angle of attack, the Reynolds number, the resolution) and one
result (surface distributions from the stagnation point, the coefficients,
the cues, diagnostics) that every analysis method fills; the dialog runs
every ticked method on the same closed section and overlays their pressure
distributions on one chart with a row per method in the table, so methods
are juxtaposed directly. The trailing-edge closure and the viscous cues are
layered on every method's inviscid result identically (`SolveSection`).
The first method is the conformal map; the next (a 2-D strip of the Johnson
panel method, a Kratos 2-D potential flow with a wake, XFOIL if installed)
are registry entries.

**The conformal map** is Theodorsen's (NACA TR 411; Theodorsen & Garrick
TR 452) in the form David Ives gave it in *A Modern Look at Conformal
Mapping, Including Multiply Connected Regions*, AIAA Journal 14(8):1006-1011,
1976. A Karman-Trefftz pre-map with exponent `n = 2 - tau/pi` (`tau` the
trailing-edge angle, measured by a least-squares quadratic through the
vertices within 1.5% of chord of the trailing edge so a cusp reads as a
cusp) takes the section to a near-circle; its second singular point sits
inside the nose at half the leading-edge radius. Theodorsen's map to the
exact circle is the fixed point of Garrick's conjugate-function relation
`eps = K[psi(phi + eps)]` -- `psi(theta)` a periodic cubic spline through
the near-circle's vertices, `K` the exterior harmonic conjugate evaluated
with the FFT each sweep (a 512-point grid converges to 1e-10 in about ten
sweeps, well under a millisecond). The circle flow at incidence with the
Kutta condition at the trailing edge's image gives the surface speed
`q = |w_circle| / (|dz/dzeta'| |dzeta'/dzeta|)`, with
`|dzeta'/dzeta| = exp(psi - psi0) sqrt((1 + eps')^2 + psi'^2)`. Cl comes
both from Kutta-Joukowski (exact) and from integrating Cp round the grid
polygon; the integrated pressure drag is the d'Alembert residual. The
checks: `conformal_check` reproduces the exact Cp of a Joukowski airfoil
(cusp) to 3e-5 and of a van de Vooren airfoil (10 deg trailing edge) to
3e-5 away from the trailing edge; `section_aero_check` gives NACA 0012 a
lift slope of 6.92/rad and `Cp_min = -0.414` (Abbott & von Doenhoff's
v/V = 1.196), NACA 2412 `alpha_0 = -2.11 deg` and `Cm_c/4 = -0.059`.

**The FFT is in-house and segregated on purpose.** FFTW was the first
choice and was withdrawn when its GPL licence turned out to be incompatible
with the application's distribution; `fft.hpp` is the only interface the
rest of core sees (FFTW's sign convention, in-place, power-of-two sizes)
and `src/fft.cpp` is a plain iterative radix-2 transform that an optimised
library (MKL's FFTW3 wrappers, pocketfft, KissFFT) replaces by swapping
the three function bodies and nothing else.

**Trailing edge.** Every section is closed before analysis in XFOIL's
manner: the gap vector between the two trailing-edge points is blended out
over the aft 30% of chord (half the gap each way, weight
`((x - 0.7)/0.3)^2`); the gap removed and the trailing-edge angle are
reported. A finite angle is an inviscid stagnation point (Cp 1 there); a
cusp keeps a finite speed.

**Viscous cues, Mach 0, Reynolds number the user's.** On each surface from
the stagnation point: the *transition cue* is the earlier of the station
where `Re_x = Re (V/U)(s/c)` reaches the dialog's "Inviscid: transition Re_x" field
and the first adverse pressure gradient (the suction peak). The field
defaults to 5e5 (`kDefaultTransitionReX` in
`core/include/aerotelic/transition.hpp`, shared with the Panel Method's
skin friction): the flat-plate engineering value of White, Anderson and
Schlichting's 3.5e5-1e6 range; natural transition in a very quiet stream
reaches 2.8e6 (Schubauer and Skramstad, NACA Rep. 909; e^N with N = 9) and
about 3.5e6 in flight, so raise the field for those conditions. The
*skin-friction drag* treats each surface
as a flat plate unwrapped from the stagnation point, at the local edge
speed and projected on the wind, computed twice over the whole surface --
laminar (Blasius, `Cf = 0.664 Re_s^-1/2`) and turbulent
(Prandtl-Schlichting, `Cf = 0.0592 Re_s^-1/5`) -- and averaged with the
transition location as the weight, the laminar fraction being the arc
length from stagnation to the transition cue over the surface's arc length
(since 2026-11-21, on Matt's instruction; until then the turbulent law
alone from stagnation, 0.0108 for NACA 0012 at Re 1e6 and 0 deg against a
plate's 0.0094). The surface carries the two estimates and the weight
(`cd_friction_laminar`, `cd_friction_turbulent`, `transition_fraction`).
The chart legend shows the cue markers as boxes of their colour (a line
swatch is for a curve). The *separation cue* is
Stratford's criterion (J. Fluid Mech. 5:1-16, 1959), fully turbulent from
stagnation given the transition cue's fidelity: from the suction peak,
`Cpbar = 1 - (V/Vmax)^2`, `x` from the equivalent flat-plate origin
`x_EL = integral (V/Vmax)^3 ds` over the favourable run, separation where
`Cpbar (x dCpbar/dx)^1/2 (1e-6 Re_x)^-0.1` reaches 0.39 (0.35 where
`d2p/dx2 < 0`), valid while `Cpbar <= 4/7` (the grey marker is where that
ends). Because an inviscid distribution recovers to stagnation at a
finite-angle trailing edge, the criterion usually trips in the last few
percent of chord at low incidence -- read that as "no separation ahead of
the trailing-edge recovery". Stratford's second expression for
`Cpbar > 4/7` is not implemented.

**Re-fit.** A library airfoil is a B-spline interpolating every one of its
points (one pole per point, 60-160 poles). `ApproximateCurve` is Piegl &
Tiller's least-squares approximation with a fixed number of control points
(9.4.1, A9.7: end points interpolated, normal equations over the interior
poles, dense Cholesky) followed by three rounds of Hoschek's parameter
correction (9.4.3), so the residual at the assigned parameters is the
normal distance. Knots by averaging over the data parameters (every span
holds data), uniform, or given (the dialog's "Keep current knots").
`CompareAirfoilFit` reports the largest and RMS normal distance of the
library points to the new curve (closest points by sampling plus
golden-section search), where the largest is, the change of maximum
thickness and camber, and the trailing-edge gap. Measured on NACA 2412
(161 points): 10 poles 1.1e-2, 20 poles 1.9e-3, 30 poles 5.8e-4, the worst
point always the leading edge, where the knot density by data count is
lowest relative to the curvature -- curvature-adapted knot placement is
the known improvement.

**The dialog.** Left, the section's control-point editor (the shared
`SCurveEditor`, free-x, equal aspect, the library contour as a grey
outline, the trailing-edge poles locked by default) over the
Representation group (degree, pole count, knot placement, Refit) and the
error read-outs; at each pole an arrow shows the central-difference
sensitivity of a chosen scalar (Cl, Cm c/4, friction drag, Cp at a probe on
either surface) to that pole, drawn through the editor's outline provider
(no editor change), the longest 0.08 c with its magnitude stated. Right,
the conditions (angle, Reynolds, points, methods), the Cp chart
(`SAerotelicLinePlot` with the new `InvertY`; upper solid, lower dashed;
yellow transition, red separation and grey range-end markers; Stratford's
S optionally on the right axis), the coefficient table and the cue notes.
A Polar tab sweeps -6..16 deg. Every edit re-solves at once (sub-ms); the
fit report, the sensitivities and the polar run on a ticker once the poles
have been still for 0.2 s. Apply clones the edited section into the
session's custom airfoil library under the given name, where every section
picker lists it; the library airfoil is never changed.

## Section aerodynamics: vortex panel method and integral boundary layer (2026-11-12)

Two more registry entries beside the conformal map, both in the core:
`vortex_panel.hpp` and `ibl_airfoil.hpp` with `ibl_closures.hpp` and
`dual.hpp`; the dialog gained what they need.

**Vortex panel (inviscid).** The streamfunction panel method of XFOIL as
documented in Fidkowski's mfoil paper (sections II-III, appendix A): N-1
airfoil panels each with a linear vortex sheet and a constant source sheet,
Nw-1 wake panels with source sheets linear over each half, flow tangency
as a constant streamfunction at the airfoil nodes, the Kutta condition
`gamma_1 + gamma_N = 0`, and for the (always) sharp trailing edge the
N-th row replaced by the extrapolation of the lower-minus-upper difference
`d_0 = 2 d_1 - d_2` (XFOIL's row `[1 -2 1 -1 2 -1]`; the paper's typeset
equation has that row's left-hand side with the opposite sign). The
solution is kept as the 0 and 90 degree reference vectors and the LU of
the augmented system. The wake is the inviscid streamline from the
trailing edge by predictor-corrector with geometric spacing. The influence
coefficients are derived in `vortex_panel.cpp` from the point kernels and
checked against 64-point Gauss quadrature in `vortex_panel_check`
(1e-16); the constant-source branch cut is placed along the outward normal
through each panel's midpoint so no node sees a cut, and at a panel's own
end points the angles take the exterior limits (pi, pi) / (0, 0), as
mfoil's `panel_info` does -- `atan2(0, 0) = 0` there was a real bug that
corrupted the transpiration coupling until found. On 200 cosine-spaced
nodes the method matches the exact conformal map on the same contour to
3-7e-3 in Cp and 4e-4 in Cl (NACA 0012 at 0 and 6 deg, 2412 at 2, 4415 at
4).

**Vortex panel + boundary layer (mfoil).** XFOIL's viscous analysis in
mfoil's form, sections IV-V and VII of the paper, incompressible: four
states per node on the airfoil and the wake (theta, delta*, n~ or
sqrt(c_tau), u_e); the momentum, shape-parameter, amplification and
shear-lag residuals as log finite differences with Hk-dependent upwinding
(eqs. 9-13); the stagnation point extrapolated from a surface's first two
nodes (IV.C); the wake started from the two trailing-edge states (IV.D);
transition by the e^N method inside its panel, the location from the
amplification residual and its derivatives through the implicit-function
theorem (IV.E), or forced at a chord fraction (the forced station moves
with its interval's end coordinates); the displacement effect as
transpiration sources, `u_e = u_e,inv + D (u_e delta*)` with the dense D
built from the panel influences (eqs. 23-27); initialisation by
direct/inverse marching on the inviscid edge velocity (V.A); then one
Newton system of 4(N+Nw) unknowns with mfoil's update limits, the
stagnation point moved and the transition interval re-marched after each
update, solved densely. Squire-Young total drag from the last wake node,
skin friction integrated from the stagnation point, pressure drag their
difference. The closures (appendix B) were taken not from the paper's
extracted text, which loses fraction bars, but from NFoil, the MIT-licensed
Numba port of mfoil that is numerically identical to it (the Michigan site
refuses automated downloads); the shear-lag constant is
`K_lag / (G_B (1 + U_s))`.

**Jacobians by automatic differentiation.** The closures and residuals are
templates over the number type (`ibl_closures.hpp`); evaluated with
`Dual<12>` (`dual.hpp`, forward mode) they give the exact Jacobian blocks,
which `IblJacobianCheck` confirms against central differences to 1e-6
for a general incidence, for the stagnation point on a node, and for a
forced transition. This replaces the hand-chained derivative code that
makes up most of XFOIL's and mfoil's boundary-layer source.

**Two robustness measures that the paper does not mention.** (1) A node
whose edge velocity is within 1% of its neighbour's is the stagnation
point itself: the point is pinned to it with zero sensitivity to that
velocity, and the first node then takes the extrapolated stagnation state
(mfoil's `i0 = 1` path); without this a symmetric section at zero
incidence flips the stagnation panel every iteration. (2) The boundary-
layer method resamples the section with LOW trailing-edge clustering
(`ResampleContour(n, te_cluster = 0.2)`): with the full cosine clustering
the tiny trailing-edge panels make the source strength dm/ds there
ill-conditioned and only 2 of 7 node counts converged; at 0.2 every case in
the sweep converges in 8-29 iterations (mfoil's own paneling has a low
trailing-edge resolution factor for the same reason).

**Numbers (Mach 0, Re 1e6, 200 nodes).** NACA 2412 at 2 deg: cl 0.439,
cm c/4 -0.046, cd 0.00572, cd_f 0.00408, transition at 0.528c upper and
0.954c lower, 12 Newton iterations, 0.21 s; the paper's Table 1 at Mach 0.4
reads 0.489 / -0.050 / 0.00617 / 0.00421 / 0.491 / 0.949, the differences
being the compressibility it includes. NACA 0012 at 0 deg: cd 0.00531,
transition at 0.688c, 8 iterations, 75 ms. NACA 4415 at Re 5e5, 8 deg: cl
1.25, cd 0.0123, 36 iterations. Forced transition at 10% chord raises the
2412's drag to 0.0083. Checks in `ibl_check` (which also has a `probe`
mode sweeping node counts and incidences).

**Cues from this method** replace the shared inviscid ones on its rows:
transition = the e^N (or forced) location; separation = the first station
where H_k reaches the laminar threshold (3.83, where the laminar c_f
closure vanishes) or after transition the turbulent threshold (2.8,
incipient detachment: Kline 2.7, Castillo-George 2.76 +/- 0.23), both
fields of the dialog; detachment (magenta) = where the solved turbulent c_f
falls to zero (the closure puts it near H_k 3.5). The surfaces carry
theta, delta*, H_k, c_f and the amplification / sqrt(c_tau), selectable
on the chart's right axis. The method is flagged slow (`Fast() = false`):
the dialog runs it on a worker thread once the poles have been still for
0.2 s, dims its row and curves as "(recomputing)" meanwhile, and keeps it
out of the sensitivities and the polar sweep; results of a superseded edit
are discarded by a generation counter. The result also carries
`converged`; an unconverged last iterate is shown in orange and said so.
Known limits: incompressible only; no blunt trailing edge (every section is
closed first, by the user's standing choice); a dense Newton solve (a
Schur-complement elimination of the banded boundary-layer block would make
it XFOIL-fast if ever needed); the paper's `d_w` wake of one chord.

**Polar tab (2026-11-12, later).** Two charts side by side with every enabled
method, one vertical axis each at Matt's choice: Cl (solid) and Cm c/4
(dashed) against the angle of attack from -6 to 16 deg on the left, Cd
(solid) and Cm c/4 (dashed) against Cl on the right, each series labelled
with its method and quantity. (`SAerotelicLinePlot` also gained an
`IndependentRightAxis` option on the way, unused here: its default right axis
shares the left axis's zero line, right for a load beside its coefficient.) The inviscid methods
are swept in place through the section layer, so their "Cd" is the
flat-plate friction estimate plus the pressure residual; the boundary-layer
method is swept on a worker thread from the Sweep button (23 solves, a few
seconds), only its converged angles drawn, as markers, and the polar dims as
[stale] after any edit until swept again. On the 16-pole NACA 2412 refit at
Re 1e6, 16 of the 23 angles converge; the misses are the post-stall angles
above about 10 deg, where the viscous Cl bends over while the inviscid
lines keep climbing.

## Composite laminates: plies, drape, Tsai-Wu (2026-11-12)

**What was asked.** Symmetric and general composite laminates as
materials, with the plies' orientation tracked as the cloth is laid over
a doubly curved body (the owner's confirmed choices: a parametric rosette
for the reference direction and a kinematic drape of each ply; the Skin
thickness read-only once a laminate is picked; Tsai-Wu margins).

**Two new kinds of material row** (`core/include/aerotelic/materials.hpp`).
A **lamina** (`Material::lamina`, category "Lamina") is ONE PLY's
orthotropic figures in the ply's own axes -- form UD or Woven, the cured
ply thickness, E1, E2, nu12, G12, G13, G23, the strengths T1, C1, T2, C2,
S12, S13, S23 (all five in-plane ones or none), a cloth's locking angle --
and its density; it weighs and is complete, but is not structural and the
picker never offers it to a body. A **laminate** (`Material::plies`,
category "Laminate") is a stack of plies, each an angle, a thickness (0 =
the lamina's nominal) and a COPY of its lamina's figures (the name is kept
too); `symmetric` says the listed plies are the outer half, mirrored, and
`symmetric_odd` that the last listed is the single centre ply. Plies are
listed from the OUTER face (the one the outward normal leaves) inward; a
positive angle turns counter-clockwise about that normal from the
REFERENCE DIRECTION. A laminate's four isotropic figures are COMPUTED from
the stack by classical lamination theory (`core/include/aerotelic/
laminate.hpp`: Q, Q-bar, A, B, D, the engineering constants with the
curvatures free -- A^-1 for a symmetric stack --, the flexural moduli,
`RefreshLaminate`): density the thickness-weighted mean, Young's modulus
Ex along the reference direction, Poisson's ratio nu_xy, and the allowable
the FIRST-PLY-FAILURE tensile strength along x by Tsai-Wu (plane stress,
F12 = -1/2 sqrt(F11 F22)), 0 when a lamina lacks strengths -- so every
consumer that weighs, sorts or displays by them keeps working, while the
analysis gets the plies. The stacking notation parses both ways
(`ParseStackingNotation` / `StackingNotation`: `[0/±45/90]s`, `[0/90]2s`,
`0_2` repeats, `~` on the last angle of a symmetric stack for an odd
centre ply, `+-` for the sign). `laminate_check` reproduces NASA RP-1351's
worked examples (Nettles 1994: the AS4/3501-6 lamina's Q and Q-bar, the
[0/45]s A and D and Ex = 11.333 Msi, the [0/45]T B, D and Ex = 5.839 Msi,
which also fixes the convention that the first listed ply is at +h/2),
the quasi-isotropic identities, Tsai-Wu's closed forms (T1 / sigma1 under
fibre tension...), the notation round trips and the library file.

**The library file and the presets.** `materials_presets.yaml` gained four
laminae from MIL-HDBK-17-2F (Composite Materials Handbook vol. 2, US DoD
2002, Distribution Statement A, no copyright notice -- AS4 12k/3502 tape
with B-basis strengths, T300 3k/934 plain weave, E-glass 7781/EA9396
8-harness satin, S-2 glass/SP381 tape; each row's source names the
section, tables, fibre volume and basis, and says which figures are
literature values where the handbook has none) and five laminates of them
(`CFRP AS4/3502 tape [0/±45/90]s`, `[0/90]s`, `CFRP T300/934 cloth
[0/45]s`, `GFRP 7781 cloth [0_2]`, `[0/45]s`), listed under `plies:` by
the lamina's NAME and resolved on reading (`ReadMaterialsYaml` takes the
presets as extra laminae for the user's file). The project file writes a
laminate's plies WITH the lamina's figures (`props:`), so it stands alone
(project_yaml `EncodeMaterial` / `DecodeMaterial`; a hand-written file
naming a preset lamina alone takes its figures). The two old isotropic
"quasi-isotropic" rows stay.

**The reference direction and the drape.** Every body plan now carries the
loft's parameters at the grid's vertices (`BodyStructurePlan::vertex_u /
vertex_v`, `AssignLoftParameters`, filled by the wing, fuselage and nacelle
models -- the plan goes out even without frames; the wing's port half
mirrors them with the station negated). `AerotelicFeaModelBuilder` takes
each skin triangle's reference direction as the GRADIENT OF u over the
triangle -- the along-the-loft direction, a wing's span, a fuselage's
length: a laminator's rosette -- falling back to the body's longest
bounding-box extent where u is unknown or constant (caps, pockets,
primitives, boolean results) and to its own longest extent for a layer (a
rib's chord, a spar's span); the directions ride in
`FBuilt::ShellAxes / RibAxes` and `FRequest::ShellAxes / RibAxes` (trimmed
with the faces when some float), and the script sets each element's
`LOCAL_MATERIAL_AXIS_1` before the elements initialise
(`ModifyInitialGeometry`), from which Kratos's shell takes its material
orientation. For a LAMINATE skin the builder then DRAPES each distinct ply
direction over the body (`core/include/aerotelic/drape.hpp`, `DrapeNet`):
a pin-jointed net of pitch diagonal/60 from a seed half-way along the
loft and half-way round the section (a wing's leading edge), its two
generators geodesics (a step-and-project walk), every other node the
surface point a pitch from its two placed neighbours (Newton in the
tangent plane, re-projected), stopping at free edges, where it would
overlap itself round a closed body, and where a cell would fold; each
triangle takes the nearest cell's warp, weft and shear (the angle warp and
weft have closed from 90). `drape_check`: no shear and the warp kept on a
plane and a cylinder (within the faceting), and on a sphere the diagonal
shear equal to K u v to first order (0.5785 vs 0.573, 2.284 vs 2.292, 5.17
vs 5.16, 9.18 vs 9.17 degrees at 2, 4, 6, 8 cells -- the Chebyshev net
equation), the four quadrants alike, the net stopping at a patch's edge
and not reaching the far skin of a thin box. The region's `SkinDrape` is
(deviation, shear) per face per ply, the deviation being the draped warp's
angle from the ply's nominal direction.

**The solver** (`tools/structural_fea.py`). A region whose material card
carries `plies` gets StructuralMechanicsApplication's layered section:
`SHELL_ORTHOTROPIC_LAYERS` (a row per ply: t, angle, rho, E1, E2, nu12,
G12, G13, G23 and, when every lamina has strengths, T1, C1, T2, C2, S12,
S13, S23) under `LinearElasticOrthotropic2DLaw`, which lives in
**KratosConstitutiveLawsApplication** -- installed in the WingDesigner
environment on 2026-11-12 (`pip install KratosConstitutiveLawsApplication`
at Kratos's version, 10.4.4); the script says so if it is missing. No
THICKNESS, YOUNG_MODULUS or POISSON_RATIO beside the layers (Kratos
refuses them); the plies' densities give the mass. Checked on Kratos
10.4.4: the first row lies on the +normal side and a positive angle turns
counter-clockwise about the normal, both as the application defines them
(a [0_4/90_4] strip in tension bends towards its stiff outer plies; a [30]
strip shears the way CLT's A16 says). With a `drape_file`, each face's
stack has its plies turned by their deviation and, WOVEN, thickened by
1 / cos(shear) (areal weight is conserved; a UD tape cannot shear and
keeps its thickness -- its shear is reported as the gap or overlap strips
would need); the stacks are binned to 2 degrees (coarsened until a region
has at most 400 distinct stacks) and one Properties written per bin, its
elements in a sub model part `Skin_<id>_b<k>`; the conditions take the
skin's Properties. A laminate region's margin is **Tsai-Wu's**:
`TSAI_WU_RESERVE_FACTOR`, the smallest over the plies and integration
points of every element, `per_material` reporting `criterion` "Tsai-Wu",
`reserve_factor` and `margin` = RF - 1 (no margin, and the criterion says
so, when a lamina lacks strengths); the VTK gains `reserve_factor`,
`ply_shear_max` and `fibre_deviation_max` per cell. `structural_fea_check`
adds a cantilever plate of eight AS4-class plies: the E1 beam's deflection
with the axes along it, the E2 beam's (fourteen times more) with the axes
turned 90 degrees or with a drape turning every ply 90, the longest-extent
fallback, a cloth sheared 60 degrees twice as thick and heavy and past its
locking angle, no margin without strengths, and the unsymmetric strip's
bend. NOT modelled, by design and said so: the non-orthogonality of a
sheared cloth's stiffness (Hofstee & van Keulen 2001), the mass change of
a draped cloth in the mass report (the FEA mass has it), and any in-
viewport picture of the drape -- the VTK has it.

**The application.** The Structure dialog's Skin thickness field locks
when a laminate is picked and shows the stack ("8 plies [0/±45/90]s = 1.118
mm, read-only"); `AerotelicFeaModelBuilder` sets a laminate region's
thickness to its stack's whatever the field says. The material picker
leaves laminae out and labels laminates with their ply count and
thickness. The Structural dialog's result lines read, for a laminate,
"laminate of 8 plies, 1.118 mm, in 3 stacks; Tsai-Wu reserve factor 2.4
(margin +1.40); von Mises ...; draped: cloth sheared up to 12 deg, fibres
turned up to 9 deg", with "PAST THE LOCKING ANGLE" when any face-ply is.
Model > Material Properties: the Custom tab has a KIND combo -- Isotropic
(the four figures), Lamina (form, ply thickness, E1, E2, nu12, G12, G13,
G23, the strengths, the locking angle) and Laminate (pick a lamina, type
the stacking notation, Build the stack; a live summary of plies,
thickness, Ex, Ey, Gxy, nu_xy, the flexural moduli, the first-ply-failure
allowable, and the warnings an unsymmetric (B != 0: extension-bending
coupling, warps on cure) or unbalanced (A16 != 0: shears under tension)
stack earns); the table shows a lamina's E1, nu12 and T1 in the modulus,
Poisson and allowable columns; the Help tab has the theory and the
sources. Tests: `laminate_check` (88 checks), `drape_check` (22),
`mass_properties_check` (123), `project_yaml_check` (145, with the
laminate round trip), the Python check, and the Document commandlet's
library (a user's laminate built from
a notation, saved by the lamina's name and resolved on reading) and FEA
(the box beam in the quasi-isotropic preset: eight plies, Tsai-Wu's
margin, the plies' mass, the reserve factor in the VTK) steps.

**References.** Jones, Mechanics of Composite Materials, 2nd ed., 1999,
ch. 4; Nettles, Basic Mechanics of Laminated Composite Plates, NASA
RP-1351, 1994; Tsai & Wu, J. Composite Materials 5 (1971) 58; MIL-HDBK-17-2F
(2002); Mack & Taylor, J. Textile Inst. 47 (1956) T477; Van Der Weeën,
Int. J. Numer. Meth. Eng. 31 (1991) 1415; Hancock & Potter, Composites A
37 (2006) 413; Boisse et al., Composites A 42 (2011) 1156 (locking angles);
Hofstee & van Keulen, Composite Structures 54 (2001) 179.

## TACS (FEA): a second structural solver, with the adjoint (2026-11-17)

The owner asked for a second finite-element solver beside Kratos -- TACS,
the Toolkit for the Analysis of Composite Structures
(https://smdogroup.github.io/tacs, Kennedy & Martins, Georgia Tech /
Michigan; Apache licence) through its Python layer pyTACS -- under an
Analysis submenu of its own, **Analysis > TACS (FEA)**, with the eventual
goal of adjoint-based gradients. His decisions: WSL as the runtime, a
dedicated submenu with the Kratos entry untouched, and ONE dialog with a
backend switch rather than a second dialog.

**Where it runs.** TACS has no Windows build (its conda packages are Linux
and macOS; the install page says so). The application therefore runs the
TACS script inside the Windows Subsystem for Linux: `wsl.exe -d <distro>
-e <python> -u tools/structural_fea_tacs.py /mnt/c/.../job`, the job
directory in `%TEMP%` reached through `/mnt/c`. The interpreter is found
by `AerotelicMeshLib::FindTacsInterpreter`: `AEROTELIC_TACS_PYTHON`
(`wsl:<distro>:<linux python>`, the distro optional; or a Windows
python.exe should one ever have tacs), else the default distribution is
asked once for `~/micromamba/envs/tacs/bin/python` (then miniforge3,
miniconda3, mambaforge) and the answer remembered. The job runner
(`AerotelicMeshLib::RunJob(FInterpreter, ...)`) maps the script and job
paths with `ToWslPath` and otherwise works as for every Python backend
(the pipe, the stage lines, Cancel -- which ends wsl.exe; whether the
Linux process dies with it is not guaranteed). Installing it, once WSL is
on (`wsl --install` as administrator, a reboot, `wsl --install -d
Ubuntu-24.04`):

    mkdir -p ~/bin && curl -Ls -o ~/bin/micromamba https://github.com/mamba-org/micromamba-releases/releases/latest/download/micromamba-linux-64 && chmod +x ~/bin/micromamba
    ~/bin/micromamba create -r ~/micromamba -n tacs -c conda-forge -c smdogroup python=3.11 tacs
    ~/bin/micromamba install -r ~/micromamba -n tacs -c conda-forge python-gmsh   # only for the check script's rib case

or, after that reboot, all of it in one go -- the distribution if missing,
micromamba and the `tacs` environment at `~/micromamba/envs/tacs`, gmsh,
then the check script on the TACS backend through WSL:

    powershell -ExecutionPolicy Bypass -File ue\tools\setup_tacs_wsl.ps1

(every step prints its command and is idempotent; first run for real
2026-11-18, which taught it three things: the stock Ubuntu WSL image has
no `bzip2`, so micromamba comes as the static binary from its GitHub
releases rather than the `.tar.bz2`; the shell text goes through a file
in `%TEMP%`, because double quotes inside one `wsl.exe` argument do not
survive the Windows command line; and gmsh is conda-forge's `python-gmsh`,
not the pip wheel, whose `libgmsh` dlopens the system `libGLU.so.1` that
the image lacks). Beware: PyPI's `tacs` is an unrelated TOML configuration library; never
`pip install tacs`. **Analysis > TACS (FEA) > Check Installation**
(`Dialogs/TacsCheckDialog.cpp`, `tools/tacs_check.py`) looks for the
environment again, prints the versions of tacs, mpi4py, pyNastran and
numpy, and solves a two-triangle cantilever through the real path.

**The same job, a second script.** `Entity/AerotelicStructuralFea.h` gained
`EBackend {Kratos, Tacs}` on the request; `Run` picks the script
(`FindScript(Backend)`: `structural_fea.py` or `structural_fea_tacs.py`),
the interpreter and the error texts by it, writes `solver.backend` into
the same `job.json`, and reads the same `result.json`. So every case the
Kratos solver takes can be run on TACS unchanged and the two compared.
`tools/structural_fea_tacs.py` imports `structural_fea.py` for the job
contract, the validation, the rigid-body bookkeeping (mass centre,
inertia, `inertia_relief`), the stack binning and the VTK writer
(`gmsh_common.py` now tolerates a missing gmsh for this). What it does
itself:

- *Components.* pyTACS groups elements by property id, one component
  each, and a component is where a thickness design variable lives. One
  component per region's skin and per region's ribs for an isotropic
  card (one thickness variable each); for a laminate one per distinct
  (draped stack bin, reference-axis bin) -- the stack binned as the
  Kratos script bins it, the axis to about six degrees -- with no design
  variable yet (TACS's laminate section has none; its smeared section
  would). The BDF is built with pyNastran (`GRID`, `CTRIA3`, a dummy
  `PSHELL` per component, `CONM2` + `RBE3` per mass item, `RBE2` 123 per
  hinge tie, `RBE2` 123456 per offset link, `CBUSH`/`PBUSH` per pushrod,
  `SPC1` 123456 on the fixed nodes) and handed to pyTACS as an object;
  the real sections are built in the element callback by property id:
  `IsoShellConstitutive` with `tNum`, or `CompositeShellConstitutive`
  from `OrthotropicPly`s under a `ShellRefAxisTransform` (TACS lists
  plies BOTTOM-first; the job lists them outer-first with the outer face
  on the +normal side, so the stack is reversed), or for a pushrod a
  `SpringElement` with `DOFSpringConstitutive(k = [E A / L, 0, 0, 0, 0,
  0])` -- TACS has no truss, and the spring has the rod's stiffness and
  resultant; the spring's local x is the element's own direction, and
  the reference axis handed to `SpringRefAxisTransform` (and written as
  the `CBUSH` x vector) is a PERPENDICULAR to the rod: TACS takes local
  z = x cross reference, so a reference along the rod would leave the
  frame undefined (`TACSSpringElementTransform.h`). The rod's mass is
  two `CONM2`s of half each on its ends. A GRID no element touches is
  refused by pyTACS outright (its unattached-node check), so a loose node
  gets a massless `CONM2` and sits in the `SPC1` set. The shell is
  `Tri3Shell`: first-order shear
  deformation, MITC tying, drilling penalty, six degrees of freedom a
  node (Kratos's default is the Kirchhoff thin triangle).
- *Loads.* Pressures as the consistent nodal loads of each face, the
  point forces on their nearest nodes (`addLoadToNodes`), and the whole
  inertial field -- gravity, or in free flight g - a0 - alpha x (r - cg)
  with -alpha on the rotations -- as M a through TACS's own consistent
  mass matrix (`assembleMatType(MASS_MATRIX)`, `addLoadToRHS`), the
  resultant logged against m (g - a0) as a check of the mass the elements
  carry. In free flight a0 and alpha are solved from that same mass
  matrix (`_assemble_mass_load`: with R the six rigid modes about the
  mass centre, R^T M R [a0; alpha] = R^T (F_ext + M g)), not taken from
  `structural_fea.py`'s analytic sums: the two differ by about 1e-6 in
  the inertia (the shells' through-thickness rotary inertia, which the
  triangles' analytic sum has not), and on the first real run that
  difference was the whole moment the reference node carried (8e-6 Nm
  against 148 N of load; now 1e-9 Nm). The result's `inertia_cg` is the
  mass matrix's, so alpha = I_cg^-1 M holds for the reader. Free flight
  fixes the reference node's six degrees of freedom in the BDF, exactly
  as the Kratos script does.
- *Reactions* are K u - F at the fixed degrees of freedom, with K u from
  `assembleRes(applyBCs=False)`; the balance and moment checks are the
  Kratos script's formulas.
- *Stresses and margins* are recovered here, not read from TACS's f5
  (whose shell "stresses" are the resultants N, M, Q): the constant
  membrane strain of each flat triangle from the in-plane displacements,
  the Mindlin curvatures from the linearly interpolated rotations
  (kappa_x = d theta_y / dx, kappa_y = -d theta_x / dy, kappa_xy = d
  theta_y / dy - d theta_x / dx, the director d = theta x n -- the field
  the element itself uses, so the recovery is its own strain up to the
  MITC shear terms), then the plane stress through the thickness: von
  Mises at the top, middle and bottom of an isotropic shell; for a
  laminate the ply stresses in each ply's axes and the Tsai-Wu reserve
  factor from a RF^2 + b RF = 1 with F12* = -1/2 (laminate.hpp's
  convention), the smallest over the plies and their faces -- the exact
  factor, where TACS's own failure output is an index. Checked on
  synthetic fields: a uniform strain and a uniform curvature come back
  exactly in any frame, the isotropic top-fibre von Mises to 1e-9, the
  uniaxial Tsai-Wu factors exactly, a [0]_8 tape in x bending stiffer
  than [90]_8 with the right top-ply stress.
- *Modes.* `createModalProblem` (Lanczos) on the same model; in free
  flight a second pyTACS without the reference node's conditions,
  `count + 6` asked and the six smallest |lambda| dropped as the rigid
  modes (not a fraction of the largest eigenvalue: the shift-invert
  Lanczos left one rigid mode at 0.014 Hz beside elastic ones from
  2.6 Hz, 5e-6 of the largest asked for, which a 1e-6 threshold kept). A
  note is logged when the seventh is not at least 100 times the sixth.
  *Airframe modes only (2026-12-12, Matt's decision).* A mode enters
  `natural_frequencies` -- what the sizing's f_1 >= f_min reads -- only
  when the skin's nodes and the mass items carry at least 5% of its
  kinetic energy (phi_S^T M phi_S / phi^T M phi with TACS's own mass
  matrix, `modal_participation_min`, `AEROTELIC_MODAL_PARTICIPATION`).
  Six extra eigenpairs are asked for so the count survives the filter.
  The modes left out are reported as `local_modes` (frequency,
  participation, the component whose shells move most) and in a warning.
  On my_drone with the core rib discs the first two eigenpairs, 4.97 and
  4.98 Hz, are a plate mode of the wing's root rib with the skin at rest
  (participation 0.0% and 0.2%); the list now reads 6.12, 6.60, 14.4 Hz
  (participation 99.8, 99.3, 100%), so the 6 Hz constraint measures the
  airframe's first bending and no longer a rib disc's mesh.
- *Node-coordinate derivatives (2026-12-12, for the gradient-based
  optimiser).* With the solver option `xpt_sens` (or `AEROTELIC_XPT_SENS`)
  the job also writes d(mass, every KS index, every frequency) / d(node
  position) over the structural nodes to `xpt_sens.bin` (float64
  [function][node][xyz]; `result.xpt_sensitivities` names the rows): TACS's
  derivatives at fixed loads plus the pressure and inertial loads' own node
  dependence in closed form with the projected adjoint (as the thickness
  term). `tools/tacs_xpt_check.py` checks them against differences of
  complete jobs (my_drone: mass exact, first KS 1e-3, first two frequencies
  1e-4). About 65 s per job instead of 19 on my_drone, so off by default.
- *The adjoint.* After the solve, `evalFunctionsSens` for the
  `StructuralMass` and for the `KSFailure` index (ksWeight 100, von
  Mises over the allowable, DISCRETE aggregation -- an upper bound on
  the peak index within ln(N)/100; pyTACS's default continuous form is
  area-weighted and read 1.00 on my_drone's skin where the recovered
  peak was 1.16) of every component that has an allowable,
  with respect to the thickness variables. The result carries them as
  `sensitivities {design_variables, functions}`; `FResult::DesignVariables`
  / `Sensitivities` read them; the dialog's Result lists d mass / d t
  (which must be rho A exactly -- the DocumentTest checks it) and d
  index / d t per component. This is the first piece of the
  gradient-based design TACS was brought in for; the next is d X /
  d parameter from the application's own parameterisation (the skin
  grid is a fixed-topology parametric grid, so a perturbation of a wing
  parameter moves nodes without remeshing; the gmsh rib discs are
  nondeterministic, so ribs stay out of geometric variables for now) to
  chain with TACS's d f / d X.

**The dialog.** `ShowAerotelicStructuralFeaDialog(Status, Backend)`:
Analysis > Structural (Kratos FEA) opens it on Kratos as before, Analysis
> TACS (FEA) > Structural Analysis... on TACS. `FeaCaseState::FState`
carries `Backend`; the title, the Solver group's options (TACS: one
GMRES/ILU solver, one Tri3Shell), the cost line (no single-thread budget
on TACS), the not-converged advice, the Help tab's TACS preface and the
Result's adjoint lines follow it; the model, the cases and the pictures
are the same. The submenu is `FillAnalysisMenu`'s `AddSubMenu` with the
commands `StructuralTacs` and `TacsCheck`.

**Tests.** `tools/structural_fea_check.py --backend tacs` runs every
closed-form case (sphere, box beam and its modes, patch, ribs when gmsh
is there, laminates, mass item, free flight, hinges) through the TACS
script -- the cross-check of the two solvers. `AerotelicDocumentTest`
gained "structural fea on TACS": the box beam on TACS (balance,
Timoshenko within 5%, M c / I, rho t A, four modes with the degenerate
pair at the beam's frequency, d mass / d t = rho A, the KS index below 1
and falling with thickness, the VTK's mode shapes and component ids),
skipped with the reason when the TACS environment is not there.
`Build.cs` stages the two new scripts and the two check scripts the
installation check imports.

**First run against a real TACS (2026-11-18, TACS 3.12.3, Ubuntu-24.04
under WSL 2).** After the reboot the Check Installation path solved its
plate in 0.04 s with the adjoint gradient, and the check script ran all
75 cases: 73 pass after the two fixes above (the rigid-mode filter and
the mass-matrix inertia relief). The pyTACS calls all held (`SPC1`
without case control, `applyBCs`, `propID`, the spring's reference axis).
The `tacs` package has no `__version__`; the version comes from
`importlib.metadata`. Two cases still fail, and both are differences
between the solvers rather than defects, left for the owner to rule on:

- *The linear triangle is stiff on coarse meshes.* TACS's `Tri3Shell`
  has a constant-strain membrane, and the check's box beam (4 x 40 x 4
  cells a face) comes out 5.3% below Timoshenko where the check allows
  2% and Kratos's thin triangle (an ANDES-type membrane with drilling
  rotations) passes. It is discretisation, converging at second order:
  2x20x2 cells -18.1%, 4x40x4 -5.3%, 8x80x8 -1.4%, 16x160x16 -0.3% (first
  mode 12.01, 11.10, 10.84, 10.77 Hz against the beam's 10.94). The
  DocumentTest's box is the 2x20x2 row, so its three TACS checks
  (deflection within 5%, M c / I, the 10.94 Hz pair) fail at -17.9%, 11%
  and +10%. The choice is between a finer skin grid for the TACS
  backend (four triangles per triangle quarters the error) and
  per-backend tolerances that record the gap.
- *A hinge tie across a gap.* The check ties the flap's leading-edge
  corners at x = 1.02 to the main plate's trailing-edge corners at
  x = 1.0. The Kratos script's tie equates the translations outright;
  the `RBE2` is a rigid link, u_dep = u_indep + theta_indep x (X_dep -
  X_indep) (`TACSRBE2.cpp`), so the flap corners also carry the main
  plate's edge rotation across the 20 mm: a "slip" of 4.3e-5 m against
  a 14 mm trailing-edge drop. pyTACS reads no `MPC` cards, so an exact
  translation-only tie would need coincident nodes or a different
  construction; or the rigid link is the better hinge and the check's
  expectation changes.

Also tightened for TACS alone: the stresses' independence of the
reference node is checked to 1e-7 instead of 1e-8 (GMRES at its 1e-12
residual leaves 1.2e-8 in them; Kratos's direct solver 1e-9). Cancel
killing the Linux process is still unverified.

**First use of the adjoint: minimum-mass thickness sizing
(`tools/tacs_thickness_opt.py`, 2026-11-18).** The owner asked for load
case 1 of my_drone sized for minimum structural mass on the internal
members' thicknesses, within the material allowables, on TACS's
gradients. The tool takes a job directory the application wrote (run a
case with `AEROTELIC_FEA_KEEP=1` and the directory stays in `%TEMP%`),
makes every "rib"-card component (the generated layers: ribs, spars,
frames, stringers; the skins stay as drawn unless `--kinds rib,skin`) a
design variable, and runs SciPy's SLSQP in millimetres on

    minimise m(t)   subject to   KS_c(t) <= 1 for every component c,  t_min <= t <= t_max

with m, every KS_c and all their gradients from one TACS solve plus one
adjoint per iterate (`result["sensitivities"]`), each evaluation in a
working copy of the job with modes off. `--fd-check <dv>` compares the
adjoint with a central difference on one variable. What the adjoint
leaves out: in free flight the inertial load M(t) a(t) depends on the
design, and the script hands it to TACS as a fixed vector, so the term
-psi^T (dM/dt) a is missing. Measured on my_drone (HT ribs variable):
mass exact, the two large KS gradients within 1% and 0.6%, the small
cross terms (which the adjoint reports as ~0) 0.05 to 15 per metre
against dominant terms of 500 to 4000 -- second order, but enough to
stall SLSQP's line search a tenth of a percent over the limit, so the
tool keeps and reports the best feasible iterate. The proper fix is
`addMatDVSensInnerProduct(MASS_MATRIX, psi, a)` added to each gradient.

Two things the first run taught. (1) pyTACS's default KS is the
CONTINUOUS (area-weighted) aggregate, which sits BELOW the peak index:
sized to KS = 1.00 on it, the recovered skin margin was still -0.137.
The script now asks for `KS_DISCRETE`, an upper bound within ln(N)/100,
and the sized margins came out +0.011 to +0.017. (2) The result depends
entirely on the case, and my_drone's Case 1 as the dialog trims it is
not the 4 g pull-up it claims: the one-step linear trim lands at
alpha = 17.5 deg with the HT flap at 9 deg, where the panel method gives
C_L = -0.60 against 1.24 required (lift -302 N against n W = 622 N),
so the mapped pressures put 151 N DOWN and 280 N of drag on the
airframe, nothing on the wing and a great deal on the tail. Sized to
that case (56,868 dof, 3.6 s an evaluation, 138 evaluations): mass
15.89 -> 12.31 kg (-22.6%); every wing and fuselage member to the
0.3 mm floor (margins +4 to +150 even there), the VT ribs 1.5 -> 1.14 mm,
the HT flap ribs 1.5 -> 4.29 mm (their hinge-bracket tie nodes: the
peak was 1.41 GPa) and the HT ribs 1.5 -> 9.59 mm, which is the
optimiser stiffening the tail to relieve a 1.03 GPa concentration in
the 1 mm skin at the HT / fin junction on the centreline -- the active
constraints at the optimum are that skin and the flap ribs. A sizing
worth building needs the case re-trimmed (or trimmed in more than one
step), the skins as variables or the junction detailed, and every V-n
case at once (the tool takes one job directory; several is the natural
extension, the constraints simply concatenated).

## A boolean result inherits its operands' skins (2026-11-20)

**The rule (Matt's).** A boolean result owns no structure. Every face of
it is a piece of one operand body's surface and keeps THAT body's skin
-- material and thickness -- fused to a different skin or not; the ribs,
spars, frames and stringers inside are the operands' generated layers
taken over (since 2026-11-10). There is no override on the result: to
change what a result is made of, change the operand. A cut's pocket wall
is the cutter's surface and keeps the cutter's skin, by the same rule;
`common` keeps each body's pieces with each body's skin.

**What was wrong.** From 2026-11-08, when the structure moved from the
parameterisation onto its bodies, a boolean result's bodies owned a
structure of their own -- one material and one thickness for the whole
fused shell, initially unset, with *Copy Structure From Operand* stamping
one operand's values onto every body. The internals had been regional
since 2026-11-10 (each operand layer keeps its kind, thickness, material
and mesh); the skin alone collapsed to one value. my_drone's `BoolOp 1`
carried none at all, so the application could neither weigh nor trim its
Case 1 (2026-11-19).

**Provenance, exact.** `MeshBoolean` takes `MeshBooleanLabels` (core
`mesh_boolean.hpp`): a label per input triangle of either body, and a
label per output triangle. Every output triangle is a piece of exactly
one input triangle -- kept whole, or re-triangulated in its own plane --
so the label is carried, not inferred; the seam pass keeps the labels in
step (a flip between two differently labelled pieces is refused, a
collapse re-attaches triangles that keep theirs). `FAerotelicBooleanModel`
labels each operand body with a `MeshFaceSource` (entity, body, mirror),
folds the labels through the chain `(A op B) op C` -- a boolean over a
boolean brings its own sources along, so the parameterised bodies are
always what a face names -- splits them with the shells
(`AerotelicMeshing::SplitShells`) and hands each result body its
`NamedMesh::face_source` / `sources`. Placement and mirroring keep the
triangle order, so the provenance rides with `GetPlacedMeshes` at any
tolerance. `mesh_boolean_check` checks every labelled face of a fuse, cut
and common of a sphere and a box lies on the surface its label names, the
sphere's pieces of fuse and common tile the sphere, and a chained fuse
keeps the first result's labels.

**Resolution** (`Entity/AerotelicSkinSources.h`): `AerotelicSkinSourcesOf`
turns a result body's sources into `FAerotelicSkinSource`s against the
scene -- the operand entity by name, its body's `BodyStructure` as it
stands, the faces and area of that piece, the operand's whole area (an
asserted mass is spread over it, the piece takes its share).
`AerotelicSkinSourceProblems` names the OPERAND body at fault, which is
where it is fixed.

**Consumers.**

* The mass report: a result body is one line per operand piece, `rho t A`
  over that piece's triangles with the operand's skin (or its share of
  the operand's asserted mass), then the operands' layers inside. A piece
  whose operand has no material, or is a solid, is left out by the
  operand's name.
* The structural model builder (`AppendBody`, `Describe`): one skin
  REGION per piece, each with that operand's material and thickness, the
  faces partitioned as the sources say (a laminate piece is draped over
  its own faces). Any piece without a structural skin refuses the body
  by the operand's name. The solver writers were regional already
  (`FShellFace::Region`, `FRegion`); nothing changed there.
* The structure's generation: a boolean body wants structure when its
  operands have layers AND at least one operand body gives it a skin
  (`WantsStructure`); its Skin row is the pieces -- one material and
  thickness when they agree, else `inherited (several)` / 0 with the
  pieces in the Note -- and its material volume `sum(area_i t_i)`. A
  change to an operand body's structure, material included, re-queues
  the results over it (no mesher runs for a boolean).
* The Scene tree: a result's row and body rows have *Inherited
  Structure* (a message with the pieces) in place of *Structure...*, the
  tooltips describe the inherited skin, *Copy Structure From Operand* is
  gone; the Structure dialog refuses a result the same way;
  `ApplyBodyStructure` / `SetBodyStructure` on a result return false and
  say to set it on the operand.
* The file: nothing is written for a result's bodies' structure, and one
  in an older file (2026-11-08 to 2026-11-20) is ignored on load.
* `GetEffectiveMassSpec` / `GetMassSpecSource` (the 2026-10-31
  first-operand rule) are gone; `IsDerived` stays.

**Consequence to expect.** A fuse of a 1 mm and a 2 mm skin puts a step
change in shell thickness at the seam ring, and the FEA will report the
stress concentration there -- which is what an unreinforced butt joint
does; a real joint carries a doubler, and there is no way yet to say "this
joint is reinforced".

**Checks.** `DocumentTest` step *boolean skin*: the fused fuselage +
sphere records two sources; the sphere's faces carry its 0.05 skin, the
fuselage's its asserted mass as a share of its surface; the pieces tile
the surface; nothing can be set on the result; the mass report has a line
per piece with `rho t A` and the asserted share; the analysis refuses the
result by both operands' names, then with a 1.5 mm and a 3 mm skin on the
operands builds a region per piece with those thicknesses on exactly the
sources' faces, the fuselage's frames taken over under an inherited Skin
row; the reopened result still knows its sources and carries no structure.
`RealProjectTest` p38a: the boolean's faces come from four or more
operand bodies, each piece with its operand's 5 mm 2024-T3; the airframe
builds as one skin region per piece plus the layers.

**Per-vertex provenance (2026-12-12, for the gradient-based optimiser).**
Beside the per-triangle labels, `MeshBoolean` can return a record per
vertex of the result (`MeshBooleanProvenance`): an operand's vertex, a
seam point (the edge of one body and the plane triangle of the other it
crosses, a rational formula of five operand vertices), or a refinement
midpoint. `MeshBooleanDerivative` carries the operands' vertex
derivatives through the operation by that record, exactly, so a design
change's effect on a fused airframe's mesh is known at every vertex,
seam included, at fixed combinatorics -- the piece the chain
MachLine/TACS sensitivities x geometry Jacobian needs for booleans. One
rule came out of the check (`core/tests/mesh_boolean_ad_check.cpp`, 33
checks): a loft's planar quads are coplanar to rounding, not to the
bit, so a crossing computed against both halves merges under whichever
came first; the record is now the plane of the triangle whose seam
segment ends at the point. The application does not request the
provenance yet (core/docs/geometry_ad_survey.md, sections 5 and 9).

## The scene order: Move Up / Move Down, and the largest wing's chord (2026-11-20)

**The scene order** (`UAerotelicDocumentSubsystem::GetEntities()`) is
what the Scene tree shows, what the file keeps and what the rebuilds
follow (a boolean after its operands). *Move Up* / *Move Down* on an
entity's row swap it with its neighbour when the dependencies allow
(`CanMoveEntity` / `MoveEntity`): an entity never passes a boolean built
on it, a boolean never passes an operand, and a boolean never rises above
a parameterised entity -- the file keeps `booleans:` after `entities:`,
so that order would not survive a reopen. A refused move is greyed with
the reason in its tooltip. Every move fires `OnEntityListChanged`, so the
tree, the design panel and the body pickers refresh, and the saved file
takes the new order. No keyboard shortcut: the tree view takes Up/Down
for navigation, with or without Alt.

**Why it mattered more than cosmetics.** Until today
`AerotelicAeroTrim::DefaultReferences` took the reference LENGTH -- and
with it the panel method's wake length (`WakeChords x L_ref`) and the
nondimensionalisation of every moment coefficient -- from the FIRST wing
in the chosen list, in scene order. A tailplane listed above the wing
shortened the wake to twenty tail chords and inflated C_m. It now takes
the LARGEST wing's root chord (by planform area), whichever is listed
first; the area is the sum over all wings as before. The order is
cosmetic again, and Move Up / Move Down is there for when the eye wants
the wing first anyway.

**Checks** (`DocumentTest` step *scene order*): the fuselage moves down
past the sphere and stops above the boolean built on it, by that boolean's
name; the boolean cannot rise above its operand; the wing moves to the
top and no further; every move fires the delegate; a second wing at 40%
span and half chord, listed first, does not take the reference length
from the larger one in either order; the reopened file keeps the order.

## Range optimisation: planform and structure for an electric aircraft (2026-12-01)

Matt: "perform an aerostructural optimization that attempts to maximize
the range of this electric vehicle ... this optimization will use the
simplex model already developed to modify the structures and outer mold
line of the BoolOp 1 solid body. The aero analysis comes from the panel
method, the structural analysis can come from TACS or Kratos ... The
load constraints are identified in the Vn diagram." Battery mass, the
propulsive efficiency and the fuselage's internal volume fixed.

**The objective.** For a battery-electric aircraft the Breguet range is
R = eta E_batt (L/D) / (m g); with eta and E_batt fixed it is (L/D) / m.
The driver minimises J = (m / (L/D)) / (m0 / (L/D)0), the inverse range
relative to the baseline, plus penalties (a case that will not trim, a
failure index above 1, a first elastic mode below 6 Hz, a variable past
its bound). m is the sized airframe plus the project's point masses; L/D
is the cruise lift over the induced drag of the configuration's span
loading in the Trefftz plane (Glauert's series fitted to the binned l/q
along y: C_Di = pi AR sum n A_n^2 -- the panel method's own pressure
drag carries the seam and junction artefacts and was not used) plus the
flat-plate skin friction at the cruise speed, the aircraft trimmed at 1 g
about its mass centre.

**Three programs.**

- `AerotelicRangeEval`, a commandlet (`-run=AerotelicRangeEval
  -RangeProject=<yaml> -Design=<json> -Out=<dir>`): one evaluation of a
  design. It applies the design (the wing's semi-span scale, chord scales
  at root and tip anchored on the quarter-chord line, twist pole
  increments; the tailplane's chord scale; skin thicknesses per body, a
  body without a material given another's with `{"thickness", "like"}`;
  the wings' rib and spar thicknesses; the fuselage's frame and longeron
  thicknesses), rebuilds the structure layers and the boolean, weighs the
  result with the point masses, RECOMPUTES THE V-n CASES for that weight
  -- Matt's rule: Case 1 at V_A and n_max (the positive stall line), Case
  2 at 1.5 V_A and n_max, Case 3 at 1.5 V_A and n_min, Case 4 at the
  negative stall line and n_min -- writes them into the document's load
  cases, trims each with the application's TrimDriver (synchronously, as
  the Boolean probe does) to |C_m| < 0.05 about the mass centre (Matt's
  tolerance; the lift tolerance stays 0.5%), builds each case's FEA model
  through the shared `FeaCaseState` engine (skins and layers, mass items
  on RBE3, hinge ties and pushrods, mapped pressures, free flight) and
  runs it on TACS, keeping the job directory (`FRequest::JobDir`, new),
  the first case with the natural frequencies; trims the cruise (n = 1 at
  the design's speed) and writes the span loading; saves `design.yaml`
  and `result.json`.
- `tools/tacs_range_sizing.py` (WSL, the TACS environment): minimum-mass
  thickness sizing over SEVERAL job directories at once, the variables
  GROUPS of components (a groups file: label patterns and kind), every
  component's discrete KS <= 1 in every case, and f_1 >= f_min from the
  modal problem -- `structural_fea_tacs.py` now writes
  `frequency_sensitivities` (TACS's eigenvalue derivatives, d f / d t =
  d lambda / d t / (8 pi^2 f)) beside the static adjoint. SLSQP in
  millimetres, best-feasible reporting, as `tacs_thickness_opt.py`.
- `tools/range_opt.py` (the WingDesigner environment): the driver. Nelder
  & Mead's simplex exactly as `span_load_optimizer.cpp` runs it, over
  seven variables (span scale, root and tip chord scales, mid and tip
  twist increments, tailplane chord scale, cruise speed), each evaluation
  = the commandlet + the sizing (+ a second pass when the sized weight
  moves the trims' weight by more than 2%); cached in
  `evaluations.json`, resumable, `history.csv`, `best/`, `report.md`.

**One file per optimisation process (2026-12-07, Matt).** The driver no
longer takes `--project`, `--groups`, `--config` and `--extra-design`: it
takes ONE standalone YAML, `python range_opt.py <project>_optimization.yaml`,
which Model > Optimization writes and edits (several may sit beside one
project -- Open... / Save as... / New... -- and none touches the project).
The schema is `core/include/aerotelic/optimization_spec.hpp` (read, write,
validate; `optimization_spec_check`): `design_variables` (project-YAML paths
with absolute bounds, `active`, and for a thickness its sizing `group`),
`constraints` (the tail-volume bands, `structure: {ks_limit, f_min_hz}`, an
optional `trim: {cm_tolerance}`), `load_cases` (which of the project's
cases run, which is the `cruise`, which carries the `modes`) and `run` (the
output folder, budget, passes, sizing on/off and its iterations). WHICH LOOP
a variable belongs to is not a choice: a path ending in a shell thickness
(`skin_thickness`, or `thickness` under a structure's ribs / spars / frames /
stringers) is sized by the inner TACS adjoint -- the adjoint has
sensitivities for thicknesses and nothing else, and a thickness left to the
simplex would be overwritten by the sizing in the same evaluation -- and
every other path is the simplex's. The sizing's component patterns are
DERIVED from the paths (`range_opt.derive_groups`, verified against a real
job: 40 of 40 components to exactly one group), and the sized values are
written back into each evaluation's project copy by the same paths, so
`design.json` carries no thickness any more and nothing can override them.
The `groups.json` regexes and the extra file's `skins`/`trim_start` are
gone: the booms and cowlings now carry their material IN `my_drone.yaml`
(the extra file was patching a project defect), and the trim warm starts
were always run state (`state.json`). The driver copies the file into the
output folder as `optimization.yaml`, refuses to resume into a folder whose
`state.json` lists other variables, and `--plan` prints the resolved
variables, groups, cases and settings without running anything. The
dialog's Run button now reports every refusal in the status line AND the
log (its 2026-12-07 silence: the default groups path did not exist).

**Diagnosing a run with a language model (2026-12-07, first cut).** `python
tools/diagnose.py <run folder>` asks Claude to investigate a run the way a
person would: `run_summary` first (the run's MANIFEST -- `diag_manifest.py`
renders the artefacts in labelled terms with observations such as "the
as-drawn mode is 7.1 Hz, the sizing spent that margin to 6.07 Hz, every
neighbour is below the floor"), then the file that would confirm a hypothesis
(`eval_detail`, `sizing_detail`, `project_summary`, `compare_runs`,
`driver_log`, a bounded `read_text`), all read-only and sandboxed to a root
(`diag_tools.py`), under a versioned briefing of the pipeline, its
conventions and the verified failure patterns (`diag_briefing.md`). It ends
with a structured report (findings with evidence and options) printed,
written beside the run as `diagnosis_<time>.md`, and stored as an EPISODE in
a local SQLite library (`diag_store.py`, per-user `diagnostics.sqlite`)
together with the tool trace and cost. The user then records a verdict
(`diagnose.py verdict <id> correct|partial|wrong`) and, after the next run,
the outcome (`diagnose.py outcome <id> --next <run> --remedy "..."`); the
agent retrieves similar past episodes by run SIGNATURE (which penalties
dominated, which constraint was active, whether the baseline was feasible)
and by words, verdicts and outcomes included. That retrieval loop -- not a
trained model -- is how it improves with every diagnosis; a pooled library
across users is the same schema. Needs `pip install anthropic` and
`ANTHROPIC_API_KEY`; `--dry-run` and `diagnose.py tools <run>` work without
either. Two conventions the manifest had to learn the hard way: the as-drawn
structure is PASS 1's sizing baseline (a second pass starts from the thinned
one), and a relaunch into the same folder re-copies `optimization.yaml`, so
the copy's time is compared with evaluation 1's and flagged when later.

**What the first runs taught.** my_drone's booms and motor cowlings
carry no material in the file, so the fused Body 1 was left out of the
FEA and the weight (the inherited-skin rule); the optimisation gives them
the wing's 2024-T3 at 1 mm and sizes them. The V-n diagram's CL_max 1.2
is referred to the chosen wings' planform including the fin (S_ref 1.34
m^2), so Case 1 trims at alpha 22.5 deg with 44 deg of elevator --
potential flow has no stall, and the case sits at the edge of the
method; V_S is 19.9 m/s, so the cruise speed lives in 22-50 m/s. At the
baseline planform the sizing takes the structure from 17.1 to 11.2 kg
(skins to their 0.4 mm floor, ribs and fuselage internals to 0.3 mm,
wing spars 1.3 mm, the fin skin UP to its 3 mm bound to relieve the
fuselage skin at the T-tail junction, the active constraint) and the
first mode from 14.2 to 8.8 Hz. Cruise at 32 m/s: C_L 0.48, Trefftz
C_Di 0.0126 (e 0.86), C_Df 0.0089, L/D 22.3 (the panel's own pressure
drag would say 9.9). The run's figures are in the driver's `report.md`.
## Authoring a wing from an English description (2026-12-08)

The question was whether the application could produce a wing
parameterisation from a paragraph of English -- "an elliptic planform
wing with an aspect ratio of 6, washout of 2.5 degrees at the tips, 13%
thick airfoils at the root blended to 6% at the tips". It can, and it
proves what it built. Four pieces, bottom up.

**Build and measure (`core/include/aerotelic/wing_measure.hpp`).**
`MeasureWing` reads a `WingModel` back the way a designer reads a
three-view: span, area (both halves), aspect ratio, root/kink/tip chords,
taper, the mean aerodynamic chord and its station, the sweep of each
STRAIGHT PANEL at the leading edge, quarter chord and trailing edge (a
cranked wing has two panels; a polyline planform one per segment; a
curved edge is one panel with a note), the kink, twist at root and tip
(washout), dihedral, each section's thickness and camber ratios from the
airfoil curves, each flap's extent, hinge, chord share and area, the
bodies the mesh builder made (closed or not, volume), and the rms
distance of the chord law from an ellipse and from a trapezoid. The
planform outline is returned as arrays so a plot needs no application.
`WingMeasurementToJson` writes it. `wing_measure_check` holds the known
answers: the cranked wing of aspect ratio 10 (chords 1.672 / 1.217 / 0.487
on a 10 m span), the constant-chord wing of aspect ratio 7 with two flap
pairs and 3 degrees of dihedral, and an exact elliptic planform (rational
quadratic edges, middle weight sqrt(2)/2) whose area is pi/2 s c_r.

Headless, `-run=AerotelicMeasure -MeasureProject=<yaml> -Entity=<wing>
-Out=<dir> [-Panel] [-Alpha=4]` opens the project as the application does
and writes `measure.json`; with `-Panel` it adds one panel-method solve of
the wing alone at alpha and alpha + 2 (C_L from the pressures and from the
wake, the lift slope, the zero-lift angle, C_m about the origin, the span
loading binned along y). `tools/wing_measure.py <project> <wing> [--panel]
[--plot]` runs it, fits Glauert's series to the loading for the Trefftz
span efficiency (the range driver's own fit), draws `planform.png` (plan
view both halves with the flaps and the MAC, the chord law against an
ellipse and a trapezoid, twist and dihedral along the span) and prints a
one-screen summary. Two gotchas: `-Project=` is Unreal's own switch, hence
`-MeasureProject=`; and `FJsonObject` keys are case-insensitive, so the
roll moment is written as `C_roll`, not `Cl`, which would overwrite `CL`.

**The translation layer (`core/include/aerotelic/wing_author.hpp`).** A
language model should not do the geometry arithmetic, so it fills in a
small INTENT form of design quantities and `AuthorWing` does the algebra:
`kind` trapezoid / double_trap / elliptic; any two of span, area, aspect
ratio, root chord (with a taper) -- the span prevails, then the chords,
then area and aspect ratio, an over-determined set is honoured in that
order and noted, and with no dimension at all the root chord is 1 and
that is recorded; a sweep at a chord fraction; for a cranked wing the kink
station, the leading-edge sweep, the inboard trailing-edge sweep and the
tip (chord, outboard taper or taper ratio) -- the root chord is solved
from the area in closed form; for an elliptic wing the chord law
c_r sqrt(1 - eta^2) as exact rational quadratics on a straight line at a
chosen chord fraction, the tip capped at 4% of the root so the loft has a
section to end on; twist by root/tip or washout, dihedral by an angle;
sections as "NACA 2412", as {thickness, camber} or {thickness, design_cl}
rounded to the nearest four-digit code (the design C_l becomes camber by a
thin-airfoil estimate, noted), or as a Selig `.dat` file; controls by
chord fraction (the hinge at 1 - fraction), each getting its port copy on
a symmetric wing. The result is the materialised `WingModelSpec` (built
once through `WingModel`, so the model's own refusals -- overlapping
flaps, a negative chord -- are the errors), the project entity with its
bodies carrying the named material as a skin, and three lists: assumptions
(what was filled in), notes (what was rounded or approximated), errors.
`core/build/Release/wing_author_cli.exe author <intent.yaml> --project
<out.yaml> --measure <out.json>` writes the project file and the
measurement in well under a second, no application needed;
`wing_author_cli measure <project> <entity> --measure <out.json>` measures
an existing wing. `wing_author_check`: the three descriptions above as
intents, a sized variant, refusals, the file round trip.

**The agent (`tools/wing_author.py`, `wing_author.bat`).** Claude with the
briefing `wing_author_briefing.md` and five tools: `author_wing` (the CLI
above, returning the measurement summary, assumptions, notes and errors
and writing `intent_N.yaml` / `wing_N.yaml` / `measure_N.json` /
`planform_N.png` in the session folder), `find_airfoil` (a name search of
the Selig library the application caches -- 1,665 sections including the
NASA SC(2) family), `panel_check` (the commandlet above with `-Panel`, one
to two minutes, for a low-speed claim), `ask_user` (one concrete question
when a user is present; in batch mode it answers "proceed with your
default and record it"), and `submit_wing` (the iteration to keep, a
summary, the claims VERIFIED with their measured numbers, the claims NOT
VERIFIABLE here and why, every assumption). The briefing's central rule is
that split: geometry is verified by the measurement, low-speed lift by the
panel method, and transonic behaviour, wave drag, stall and structural
adequacy are not verifiable with these tools and must be said so rather
than implied. `wing_author.bat "<description>" --out <wing.yaml>` writes
the accepted wing as a one-entity project; `--into <project.yaml>` appends
the entity to an existing project (a `.bak` is kept); `--interactive` lets
the agent ask and takes follow-ups ("make it 12 m") on the same
conversation. Each session is logged to `transcript.json` and one line in
the per-user `wing_author_sessions.jsonl`. First runs: the elliptic wing
above in one authoring call, 25 s, $0.08 (Opus 5), aspect ratio measured
6.001, chord law 1.3% rms from the ellipse (the tip cap), washout 2.50,
sections 0.130 / 0.060. `wing_author.bat tools` exercises the tools
without a model or a key.

**In the application: Model > Agent... (2026-12-08 late).** A chat window
(`Dialogs/AgentDialog.cpp`) over the same agents: a transcript, an input
box (Enter sends, Shift+Enter breaks a line), two modes -- Author a wing,
Diagnose a run (the run folder defaults to the Optimization dialog's
output; that dialog's new Diagnose... button opens the window on it) -- a
model choice, Start and Stop. The window launches
`tools/agent_server.py` as a child process with pipes on both ends and
exchanges JSON lines: the server emits `ready`, `assistant`, `tool`, `log`
(every print the tools make, so the stream stays parseable), `authored`
(the measurement, assumptions and notes), `question` (the agent asks; the
next thing typed is the answer), `submission`, `report` (a diagnosis), `turn`
(the running cost) and `error`; the window sends `user`, `answer` and
`stop`. Nothing in the repository wrote to a child's stdin before this; the
pump is a 0.1 s ticker over `FPlatformProcess::ReadPipe`. An accepted wing
is added to the open document at once through the new
`UAerotelicDocumentSubsystem::AddEntityFromSpec` (the per-entity path of
OpenProjectPath for one entity: built, placed, bodies' skins applied and
their layers generated, selected), so it appears in the scene tree and the
3D view under a unique name; a follow-up typed into the same window
changes it and adds the revision. The python is the diagnostic venv's
(`AEROTELIC_AGENT_PYTHON`, else `..\..\aerotelic_opt\diag_venv` beside the
repository); without the Anthropic SDK the server says so in the
transcript. Two things the first pipe test taught: the tool definitions
are built from docstrings, so a replacement `ask_user` needs one; and with
the stdin reader thread alive, `import matplotlib` deadlocked at zero CPU
while Windows loaded numpy's native library (OpenBLAS starting its thread
pool at load), so the server imports numpy and matplotlib on the main
thread before that thread exists, with `OPENBLAS_NUM_THREADS=1`. Verified
over the pipes with a scripted client (ready, author, question, answer,
submission, exit; $0.08); the window itself was not hand-driven.

**What it cannot do yet.** A wing is placed at the origin; placement and
anchors are the Transform dialog's. Twist and dihedral are linear or a
given polyline; no spanwise camber or thickness law beyond the section
blend. Nothing here evaluates a section above Mach 0.3. The diagnose mode
runs one diagnosis per message (each a new episode) rather than a
continuing conversation.

## The general assistant: Model > Agent..., General mode (2026-12-09)

The two narrow agents above were a first slice; the designer wanted what he
has in a coding session: a general agent that can be asked anything about
the application, read the repository, run the tools, diagnose, author, and
-- the part a command line cannot do -- see the live scene. That is the
Agent window's General mode, now the default, built on the Claude Agent
SDK (the Claude Code harness as a Python library: the file and shell tools,
sessions, permissions; `pip install claude-agent-sdk` in the diagnostic
venv; the Windows wheel bundles the runtime it needs).

**What the agent knows.** The working directory is the repository, and
`tools/agent_briefing.md` is its standing briefing: what Aerotelic is and
where its knowledge lives (this README, section by section, with a line
index generated at every start; `SESSION_LOG.md`; the core headers; the
commandlets; the Python tools; the project and run folders), how things
run (the headless commandlet line, the two interpreters, the OCCT path, the
snapshot workflow), the designer's rules (confirm before changing anything;
shells only; booleans inherit skins; thickness bounds are manufacturing
floors; the panel L/D is noise; keep the log), and how to answer (lead with
the answer, cite `path:line`, say what is verified). It reads the rest on
demand with Grep and Read, which is cheap because the briefing is cached
and a question touches a few files. No copy of the code goes into the
prompt: the README alone is 70,000 tokens and the sources run to millions;
retrieval, not recall, is how it knows the code, the same way a coding
session does.

**Tools.** The built-in Read, Glob, Grep, LS and web tools run freely. Bash
runs freely for the project's own commands (the two interpreters, the
commandlet, the check executables, read-only git, listings) and asks for
anything else; Edit and Write always ask; the question appears in the
transcript and the next thing typed is the answer. An in-process MCP server
(`tools/agent_general.py`) adds the domain tools: `list_runs`,
`run_summary`, `diagnose_run` (the whole diagnostician as one tool),
`author_wing`, `measure_wing_file`, `panel_check`. When the application
hosts the session, eleven LIVE-SCENE tools exist as well, each answered by
the Agent window from the document on the game thread over the same pipe
(`app_request` / `app_response`): `scene_summary` (units, scale, path,
every entity with placement, anchor, bodies, materials and skins, booleans
with their operands, the selection, mass items, load cases, the
optimisation's state), `scene_yaml` and `entity_detail` (the document, or
one entity, as it would be saved -- through the new
`UAerotelicDocumentSubsystem::BuildProjectFile`, which is what Save now
calls), `measure_entity` (a wing as it stands, with its built bodies),
`mass_report`, `load_cases`, `aero_results` (the trims stored this
session), `optimization_status`, `select_entity`, and two that change the
scene and ask first, `add_entity_from_project` and `save_project`. From a
plain command line (`agent_server.py --mode general` without `--hosted`)
those eleven are absent and the agent reads project files instead.

**What the first sessions showed.** Asked what is in the scene and which
load cases the project defines, with a scripted client standing in for the
window, the agent called `scene_summary`, was refused `load_cases` by the
client, and answered from what it had, naming the refusal: 12 s, $0.19 on
Sonnet 5. One SDK rule learned on the way: a tool named in `allowed_tools`
is pre-approved and never reaches the permission callback (the SDK warns
"shadowed"), so Bash, Edit, Write and the scene-writing tools are
deliberately NOT listed there. A session's spending is capped
(`--max-budget`, the window passes none by default; the transcript shows
the running cost). The author and diagnose modes remain as they were.

**Not yet.** Running an analysis from the agent (a trim, an FEA case) is
not exposed; the document's asynchronous analysis paths would carry it
through the same bridge. The agent cannot drive the GUI. Sessions are not
yet resumable across window openings (the SDK supports it; the window
starts fresh).

**One assistant, no modes (2026-12-09, later).** The designer asked what
the modes were for: "in your current form, you don't have a state machine
that changes depending on the context or question". They were an artefact
of the build order -- the narrow agents came first -- and the first day's
use showed their cost: the window opened in the wing-author mode by a stale
default argument, and a general question got a wing-author answer. The
mode selection and the run-folder box are gone. The window always runs the
general assistant; authoring a wing and diagnosing a run are tools it calls
when the request calls for them, reading `wing_author_briefing.md` or
`diag_briefing.md` on demand as a coding session reads a specialist
document. The Optimization dialog's Diagnose... button now opens the window
with "Diagnose the optimisation run at <folder>..." placed in the input box
for the designer to send or edit. `wing_author.bat` and `diagnose.bat`
remain as command lines for scripts and tests, and `agent_server.py`
keeps `--mode author|diagnose` for them.

## MachLine as a second panel-flow solver (2026-12-11, a spike)

Matt's observation on the in-house code: a constant doublet per triangle
makes the potential discontinuous at every edge, and a panel-based method
carries about twice the unknowns of a vertex-based one (Euler: F = 2V - 4).
MachLine (USU AeroLab, github.com/usuaero/MachLine, MIT) is a vertex-based
linear panel method on unstructured triangles -- doublets at the vertices,
linear over each panel, constant sources on the panels, the Dirichlet
(Morino) formulation, wakes shed automatically from every edge sharper
than a set angle with a panel facing downstream, GMRES -- on the
Prandtl-Glauert equation, subsonic and supersonic. He asked for it as a
spike inside the application, configured and run through the existing
dialogs, sensitivities later.

**The binary.** Fortran, no dependencies beyond gfortran. Built on Windows
with the Kratos environment's gfortran 15 (`micromamba/envs/Kratos`),
after one source patch: twenty format strings of the form `'(a i7 a)'`
lack the commas gfortran 15 requires between descriptors (a runtime abort
at the first `write`); a regex adds them. The result is
`ue/tools/machline/machline.exe` with the five gfortran runtime DLLs
beside it, 800 KB plus 18 MB, self-contained on a clean PATH; the spike
tree stays in `devel_1\machline_spike\MachLine`. Its own tests: the sphere
(2,400 panels) in 0.34 s, the half wing with its mirror (1,336 panels, 19
shedding edges, 1,408 unknowns, GMRES 313 iterations) in 0.67 s, a
4,080-panel fuselage in 2.2 s.

**The contract** (from the source, since the wiki is the only
documentation): one JSON argument, paths relative to the process's working
directory; the mesh a legacy VTK polydata of triangles (or ASCII STL, or
Cart3D tri), outward normals by vertex order, one shared point list; the
free stream as a VELOCITY VECTOR (no angle keys); `mirror_about: xz` for a
half mesh; `reference.area`, `.length`, `.CG`; the wake's shedding angle
and Trefftz distance; the formulation and matrix solver. Out: `report.json`
(mesh counts, system size, iterations, residual, timing, Cp range, Cx Cy Cz
over `S_ref`, CMx CMy CMz over `l_ref` alone) and a body VTK with `C_p_inc`
per cell, `sigma`, `v`, `dC_f`, and `mu` per POINT. Three traps: a mesh
path with a dot anywhere before the extension is misread (the reader takes
the first dot), output directories are not created, and there is no exit
code -- success is the stdout line `MachLine exited successfully`. The
sensitivities Matt mentioned are not in this checkout (an unread
`calc_adjoint` key only).

**The integration** (`ue/Source/AerotelicUE/Entity/AerotelicMachLine.h/.cpp`).
The application has exactly one call into the in-house solver,
`SolveCaseNow` in `AerotelicAeroTrim.cpp`, reached from six places (the
Panel dialog, the Load Cases trim runner, the range-evaluation, measure
and boolean-probe commandlets, the document test). `FSetup` gained
`Backend` (`EAeroBackend::InHouse | MachLine`); `SolveOptions` copies it
into a new `tripanel::Options::backend_tag`, which `Solve` ignores, so the
six callers pass it through unchanged and `SolveCaseNow` dispatches. The
adapter writes the case's bodies (fused, placed, as the in-house solver
would take them) as one polydata into a dot-free temp folder with the JSON
beside it, runs the executable with that folder as its working directory,
and pours the result into the in-house `Solution`: per body the same
triangles with centre, normal, area and `C_p_inc`; the doublet strength per
panel as the mean of its vertices' `mu`; the surface speed from Cp along the
stream's tangential part (MachLine's own `v` per cell could replace this);
force and moment coefficients re-summed from the panels over the setup's
reference area and about its moment reference, with the image when the
plane is on (MachLine's own Cx Cy Cz go into the notes for comparison).
Everything downstream -- `Derive`, the pressure and loading tabs, the
trims, the load mapping onto the FEA, the commandlets -- reads it
unchanged, the wake strips included (below), so the trim's
pressure-versus-wake lift gate runs as with the in-house solver. The
bodies go through the in-house preparation (`tripanel::PlanWakes`:
vertices snapped onto the plane, a straddling body cut there and its y < 0
side dropped, in-plane triangles left out; a body wholly on the far side
is the image of one on this side and is dropped) and the y >= 0 half is
given with `mirror_about`.

**The wake is the in-house plan, handed over** (2026-12-11, after the
fused my_drone airframe came out of MachLine as C_L 423 -- the diagnosis
is in SESSION_LOG under that date). Three things in MachLine's own wake
model did it: its shedding rule (an angle between adjacent normals, 90
degrees by default, with a panel facing downstream) fired on the front
cowling's flat nose rim, a disc meeting a cylinder at exactly 90, and the
sheets ran back through the cowling (Cp -3e4); it names the "top" panel
of a shedding edge by TRIANGLE FILE ORDER, so where the boolean had
emitted the wing's trailing-edge pairs in alternating order consecutive
strips carried opposite sign conventions and every vertex whose two edges
disagreed was driven to zero circulation (the wing lost its lift
entirely); and its sheets are always straight, so the aft boom's root
sheet ran through the fuselage tail (Cp -1.6e5 once it carried strength).
So the adapter now (1) plans the wake with the in-house solver's own code
-- `tripanel::PlanWakes`, everything `Solve` does before the influence
matrix: the mesh edges on the tagged trailing edges, the rim, centreline
and buried-edge rules, the routing around bodies downstream -- and hands
the strips to MachLine as a PRESCRIBED WAKE through a patch of ours
(`wake_model.wake_edges_file`, the shedding edges by vertex pair with the
two rails of each sheet as polylines; `ue/tools/machline/PATCHES.md`
item 3), every strip with as many points as the longest routed path (24
segments at most); (2) writes the two triangles of every shedding edge
lower side first (the one whose normal points less along the lift
direction, or less along +y for a fin), which fixes MachLine's top/bottom
convention along every chain; (3) reads MachLine's `mu` back at both
sides of every shed edge (the vertex and the clone MachLine makes there)
for each strip's circulation, so `lift_from_wake` is filled. MachLine's
own rule stays available (the dialog's checkbox off, or
`AEROTELIC_MACHLINE_WAKES=sharp`) with its angle, defaulting to 120
degrees rather than its 90 (`AEROTELIC_MACHLINE_WAKE_ANGLE`). One more
patch caps MachLine's control-point reflection loop at 50, which could
cycle for ever on a re-sorted mesh.

On my_drone's fused airframe at alpha 4 this gives C_L 0.397 from the
pressures against 0.393 from the wake circulation, Cp within -1.6 to 0.95
over the 2nd to 98th percentiles, 62 strips of which 7 are routed around
the fuselage, the wing's share 0.30 -- where the in-house solver on the
same mesh gives 0.65 (wake 0.66) and the wing 0.51. The gap is the one
the refinement study below found on the wing alone (the coarse
constant-panel result sits high on this cambered, twisted section; the two
converge near 0.80 to 0.82 at four times the panels), not the wake model.

**In the dialogs.** The Panel Method dialog's set-up tab has a Solver
combo (In-house panel method / MachLine); the choice is the document's for
the session (`UAerotelicDocumentSubsystem::Get/SetAeroBackend`), so the
Load Cases trims follow it, and the commandlets read
`AEROTELIC_AERO_BACKEND=machline` for a headless run -- which is how the
range optimiser would use it. With MachLine chosen two more rows appear:
the wake checkbox (the tagged trailing edges, routed, as in-house; off =
MachLine's own rule) and MachLine's sharp-edge angle for that rule
(`AerotelicMachLine::SessionOptions()`, session-wide like the solver
choice). The executable is found at `AEROTELIC_MACHLINE` or
`ue/tools/machline/machline.exe`; the dialog says what to install when it
is missing. `AEROTELIC_MACHLINE_KEEP=1` keeps the job folders
(`bodies.vtk`, `wakes.txt`, `input.json`, `result.vtk`, `report.json`).

**What the first comparison showed.** Same meshes, same references, alpha 4
degrees, incompressible, the symmetry plane on:

| case | panels (half) | in-house C_L | MachLine C_L | lift slope /rad |
|---|---|---|---|---|
| hershey_bar Wing 1 (AR 20, NACA 0012, +4 deg twist) | 932 vertices | 0.646 | 0.653 | 5.25 / 5.35 |
| my_drone Wing, coarse (automatic grid) | 1,712 tris | 0.903 | 0.651 | 4.51 / 4.54 |
| my_drone Wing, 44 x 70 grid | 6,508 tris | 0.823 | 0.799 (rim edges excluded) | 4.98 / -- |

On the plain wing the two agree within 1.2% on lift and 2% on slope, with
MachLine's own Cz matching the re-summed force to four figures and the
mirrored half giving the same lift as the whole wing solved without a
plane. On my_drone's wing -- a 20% FX 66-S-196 section with 3.8% camber and
a quadratic twist bump -- they disagreed by 28% on the coarse grid, and the
refinement says why: the in-house answer fell from 0.903 to 0.823 at four
times the panels, so the coarse constant-panel result was not converged on
this cambered, twisted section, while MachLine rose from 0.65 to 0.80 once
its wake was shed from the trailing edge alone. The two are converging on
about 0.80 to 0.82. MachLine solves the coarse half wing in 0.14 s against
the in-house 5 s on the whole wing (463 unknowns against 1,712).

**Three MachLine findings on the way.** (1) Its automatic wake rule, a
90-degree angle between adjacent normals with a panel facing downstream,
flags a lofted wing's TIP-CAP RIM as well as the trailing edge (42 shedding
edges against the 32 trailing-edge segments the in-house solver tags from
the loft), so wakes come off the tips; at 120 degrees only the trailing
edge sheds, but the uncloned tip edge then carries a pressure spike (Cp -26
coarse, -2e4 fine, on ten tip panels; the lift changes by 0.1% with them
excluded). On the fine mesh the rim edges also broke its clone placement
("Failed to find t_p"), so 120 degrees was needed there. Tagging the
shedding edges from the loft as the in-house solver does was the right
fix, and is what the prescribed wake above now does (its own rule keeps a
120-degree default when chosen). (2) A fixed-size array in its vertex cloning (20 panels per
vertex) overflowed on a lofted tip vertex with 24; patched, see
`ue/tools/machline/PATCHES.md`, with the format-string fix gfortran 15
needs. (3) Its `higher` singularity order blew up on the coarse wing (Cp
-118) and a control-point offset of 1e-3 instead of 1.1e-5 moved the lift
12%, so the lower order with the small direct offset is what the adapter
uses.

**Not done, and next.** The optimiser can run on MachLine today through
the environment variable, with the Trefftz loading from the binned
pressures, but no run has been made yet. Shedding-edge control, a tip-cap
treatment, and MachLine's adjoint sensitivities (not in this checkout) are
the three things to take up if the spike goes further; a Johnson-code
reference on my_drone's wing would settle the converged lift. The Load
Cases trims under MachLine are untested by hand.
