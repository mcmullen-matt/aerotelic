# Aerotelic session log

A record of what was asked, what was done, what was decided and what was left open, one entry per working
session, newest last. Started 2026-11-19 at Matt's request ("keep a log of our communications"). Work before
that date is recorded in the assistant's memory index rather than here.

Versioned with the repo since 2026-12-05 (it was untracked before that).

---

## 2026-11-19 / 20 (evening into night) — PANAIR spike, then the trim iteration

### 1. Opening instruction

Matt: yesterday felt like a slog and got derailed into details. Keep track of the issues discussed but NOT
addressed, we will come back to them. The priority now is finishing the panel-code studies, because the panel
method is essential to the vehicle's aerodynamic analysis and has implications for gridding and optimisation.

Four instructions for the day:

1. Download PANAIR from pdas.com and build it as a spike.
2. Run a test case with control surfaces that are GEOMETRICALLY RESOLVED, not the gap-sealing approach in use.
3. Compare with the in-house low-order panel method, which seals the gap.
4. Assess whether the close-proximity problem shows up in PANAIR at these gap levels.

The parked-issues list was written to memory (`aerotelic-open-issues-2026-11-18`): boom/cowling seam Cp,
Case 1 re-trim and an off-target flag, panel-dialog controls, boolean degenerate-contact detector,
fuse-checkbox wording, the mass model, the TACS sizing follow-ups, the Tri3Shell and RBE2 rulings.

### 2. PANAIR spike — done

Built in WSL with conda-forge gfortran 16.2 at `-O0 -g -std=legacy -w -fno-automatic`. The `-O2` build
aborts in PANAIR's own abutment processor on its own shipped sample; the `-O0` binary reproduces `swb.out` to
every printed digit. Everything lives in `C:\Users\Matt\devel_1\panair_spike` with `results.md` holding the
full tables, the deck conventions and the reading.

Case: the `tri_panel_check` wing (NACA 0012, 20 degree sweep, quarter-chord flap over 30-70% span at 15
degrees) built from Aerotelic's own `SectionLoop` geometry, gap and side gap 0.004. The same structured quads
went to PANAIR and, split into triangles, to the in-house solver, so both see identical panels.

C_L at alpha 0 / 4 degrees:

| configuration | PANAIR | in-house, same panels |
|---|---|---|
| sealed (current approach) | 0.418 / 0.794 | 0.389 / 0.745 |
| resolved slot, gap 0.004 | 0.289 / 0.611 | 0.307 / 0.649, 28-68 panels capped |
| Kutta at the lower lip | -0.016 / 0.093 | 0.169 / 0.536 |
| Kutta at BOTH lips | -0.086 / 0.229 | 0.204 / 0.624 |

Findings:

- PANAIR does NOT show the close-proximity problem in the loads. Refining the slot four times over (gap per
  panel 0.29 to 2.33, up to 5788 panels) moves C_L by 2%. The Cp spikes that do appear are at genuine
  geometric singularities (the lower lip without a Kutta condition, the lip/pocket-face corner) and they
  deepen with refinement as a singularity should, carrying no lift.
- The in-house code DOES show it, at every gap smaller than a panel, and not only in the slot: the SEALED
  wing collapsed to C_L 0.011 when cosine clustering put 0.004-long panels on the trailing-edge wedge.
  Uniform spacing on the same mesh gives 0.362. Facing constant-doublet panels within a fraction of a panel
  give nearly dependent Dirichlet rows.
- The resolved slotted flap is ill-posed in potential flow without a cove model: the answer flips sign with
  the Kutta choice.

### 3. Matt's questions on the results

- "Why would a symmetric 0012 produce lift at alpha 0? Is it the 15 degree flap?" Yes. The plain-wing runs
  give zero (PANAIR C_L -0.00008), so the alpha 0 column isolates flap effectiveness.
- "Do you have solutions with the Kutta condition on BOTH lips?" Not at the time; ran them (table above).
  Both sheets enclose the slot in dead air, the flap's own lift goes to about zero, and the in-house answer
  did not move when the lower sheet was routed around the flap, so it is the enclosure and not the piercing.

### 4. "Describe all of the options" — the solver inventory

Matt was confused about how many flow solvers exist. Verified against the repo:

1. Panel Method on the body triangles (`tri_panel.hpp`) — the production solver, drives the trim and the FEA
   pressures.
2. Potential Flow (Kratos) — a tetrahedral field solver for the velocity potential, no wake so no lift.
3. DUST (vortex particle method) — a case WRITER only, nothing runs in-app.
4. Johnson higher-order panel method (`panel_method.hpp`) — the pre-November-15 production code, now reachable
   only from core tests, kept as a validation reference. PANAIR is the mature implementation of the same theory.
5. PANAIR — today's spike, not integrated.

Plus the 2-D section methods (conformal map, mfoil-style IBL) in Section Aerodynamics.

My recommendation was to retire the Johnson port and keep PANAIR as the validation harness.

### 5. DECISION

Matt: "Lets leave the code base as is - ignoring the PANAIR spike - and continue to use our low order
triangle based potential flow code."

So: PANAIR is NOT integrated, the Johnson port stays as it is, the sealed aero copy remains the flap model.
No repo change was made during the spike. Two usage limits to respect: keep every gap the solver sees larger
than a panel, and avoid trailing-edge clustering much finer than about 1% chord.

### 6. "Go on the re-trimming issue" — built and committed (77dce22)

The trim took ONE Newton step and stored the verification solve as it came out. Case 1 of my_drone had been
stored at C_L -0.60 against the 1.24 it needed, and a thickness optimisation was run on it.

Built:

- `core/aero_trim.hpp`: `TrimJacobian`/`JacobianFrom`, a residual measured in units of its own tolerance
  (`ResidualNorm`, 1 or less is trimmed), `StepFrom` with a trust region, and `TrimDriver` — the loop as an
  object the caller drives, so the asynchronous runner and the synchronous tests exercise the same logic. It
  re-measures the derivatives when the state wanders or the residual stops falling, and reports the iterate
  with the smallest residual rather than the last.
- `FRunner` rewritten to drive it. A converged trim is stored; one within 5% of the required lift is stored
  WITH A WARNING shown in the Load Cases row and before a structural solve; beyond that nothing is stored.
- A new guard: a state whose lift from the pressures disagrees with its wake circulation by more than 10% is
  not an operating point, which is exactly the signature Case 1 showed, so the iteration stops there and
  keeps the best healthy state instead of trimming on it.
- `AerotelicBooleanProbe -Trim=<case>` for headless re-trimming, printing every solve, Jacobian and verdict.

Tests: `aero_trim_check` 42/42 including a nonlinear aircraft where one step lands 10% under target and the
iteration closes to 0.01%; DocumentTest 352 passed with the 3 known TACS Tri3Shell failures; RealProject 46,
Licence 42, tri_panel 43, wing_panels 42.

### 7. Re-trimming Case 1 — the results

A blocker first: the case names `BoolOp 1`, whose six bodies carry NO MATERIAL in the current project, so the
mass report weighs nothing and the application refuses the trim for want of a weight. The operands do carry
Aluminium 2024-T3 at 1 mm. The probe falls back to weighing the operands (17.58 kg) and says so.

With that substitute weight (n = 3.99 at 26.4 m/s, C_L 1.134 required):

| start | best state | verdict |
|---|---|---|
| alpha 2, delta 0 (the dialog's default) | alpha 15.91, flap 28.8, C_L 1.048 (-7.6%), C_m +0.002, 25 solves | refused |
| alpha 17, delta 12 | alpha 17.44, flap 37.0, C_L 1.114 (-1.8%), C_m -0.002, 16 solves | stored with a warning |

The moment trims well from anywhere; the lift will not close. The obstacle is derivative noise, not the
iteration: dC_L/dalpha measures 0.047, 0.052, 0.102 and 0.112 per degree at different states. The solution is
not smooth. Reproducible example: alpha 13.739 with the flap at 16 degrees gives C_L 1.363 and C_m -0.642,
while alpha 14.739 at the same flap gives 0.940 and +0.055.

### 8. Question on boolean skin thicknesses

Matt asked whether a boolean over two solids of different skin thickness uses one thickness or keeps each
operand's. Verified answer: skin thickness is a BODY attribute, a boolean result owns its own bodies (one per
disjoint shell after `SplitShells`), and nothing is inherited from the operands. So two overlapping solids
fused give one shell, one body and exactly one skin thickness, initially unset. Disjoint pieces each get their
own. The structural analysis refuses a body with no skin thickness by name. The alternative is to put the
operands in the load case instead of the result, at the cost of double-counting mass at the junctions
(17.58 kg against the 15.89 kg the structure weighed on 18 November).

### Open at the end of the session

1. my_drone's `BoolOp 1` bodies carry no material, so the app cannot weigh or trim Case 1. Matt's call: a
   material per boolean body, or list the operands in the case.
2. Case 1 only trims to -1.8%, and needs about 37 degrees of HT flap to get there, where the panel model
   degrades.
3. The solution discontinuity around alpha 13.7 to 14.7 degrees. Next step is to compare
   `-Panel=BoolOp 1 -Alpha=13.74` against `-Alpha=14.74` and find what switches; most likely a wake sheet
   changing which body it routes around, or the boom/cowling fuse seam.
4. Whether to tighten the operating-point band from 10% to 5%: it would catch the outlier above but would
   also reject the -4.9% state that is currently the best Case 1 answer. Left at 10% deliberately.
5. Everything still on the parked list from 18 November.

---

## 2026-11-20 (afternoon) — the boolean result inherits its operands' skins

### 1. Opening

Matt asked where we left off; the log answered (Case 1 trim at -1.8%, the `BoolOp 1` "no material" blocker, the
alpha 13.74/14.74 discontinuity, the parked list).

### 2. The correction

Matt: the point of the boolean operation was that the result INHERITS the material properties of its inputs --
a body's skin thickness and material carry into the boolean even where that skin is fused to a different body's
skin of a different thickness and material. "This does not seem to be what we have implemented."

Verified: it was not. Since 2026-11-08 a boolean result's bodies owned a structure of their own (one material and
thickness for the whole fused shell, unset by default; *Copy Structure From Operand* stamped one operand's values
on every body). `MeshBoolean` returned a bare `TriMesh` with no record of where a face came from. The one thing
that already worked the way Matt described was the INTERIOR: since 2026-11-10 a result takes over its operands'
generated layers, each keeping its kind, thickness, material and mesh. Only the skin collapsed to one value -- and
my_drone's `BoolOp 1` had none, which is the blocker that stopped the Case 1 trim on the 19th.

My first answer last session described the implementation as the design; Matt's correction stands.

### 3. Decisions (Matt)

- No overrides on the result. To change what a result is made of, change the operand.
- Nothing else needed his decision; I applied one rule uniformly: GEOMETRIC PROVENANCE. A face keeps the skin of
  the operand body whose surface it was cut from, for fuse, cut (the pocket wall is the cutter's surface and keeps
  the cutter's skin) and common alike.

### 4. Built

Core:
- `NamedMesh` gains `face_source` (per triangle) and `sources` (`MeshFaceSource`: entity, body, mirror).
- `MeshBoolean` gains `MeshBooleanLabels`: a label per input triangle, a label per output triangle, carried
  exactly -- every output triangle is a piece of one input triangle; the seam pass keeps labels in step and refuses
  a flip between two differently labelled pieces.
- `mesh_boolean_check` "labels" case: every labelled face of a fuse, cut and common of a sphere and a box lies on
  the surface its label names (0 wrong of 3364 / 3382 / 250); the sphere's pieces of fuse and common tile the
  sphere; a chained fuse keeps the first result's labels. Green.

UE:
- `FAerotelicBooleanModel` labels each operand body, folds the labels through `(A op B) op C` (a boolean over a
  boolean brings its sources along), splits them with the shells, and hands each result body its sources.
- New `Entity/AerotelicSkinSources.h`: resolves a result body's sources against the scene (operand entity by
  name, its body's structure as it stands, the faces and area of each piece, the operand's whole area for an
  asserted mass's share); problems are named after the OPERAND body.
- Mass report: one line per operand piece (`rho t A` with the operand's skin, or its share of an asserted mass),
  then the operands' layers inside.
- Structural model builder: one skin region per piece with that operand's material and thickness, faces
  partitioned by the sources; a laminate piece is draped over its own faces; refusal by operand name.
- Generation: a boolean body wants structure when its operands have layers and at least one gives it a skin; its
  Skin row is the pieces (one material/thickness when they agree, else per piece in the Note); any change to an
  operand body's structure, material included, re-queues the results over it.
- Scene tree / dialogs: *Inherited Structure* replaces *Structure...* on a result (a message with the pieces);
  *Copy Structure From Operand* is gone; `SetBodyStructure` / `ApplyBodyStructure` on a result refuse and say to
  set it on the operand. The file writes no structure for a result's bodies and ignores one from an older file.
- Removed: `CopyStructuresFromOperand`, `GetEffectiveMassSpec`, `GetMassSpecSource` (the 2026-10-31
  first-operand rule).
- Tests rewritten to the rule: p38a (every piece of the fused airframe carries its operand's 5 mm 2024-T3; the
  airframe builds as one skin region per piece plus the layers); DocumentTest new step *boolean skin* (two
  sources, the sphere's 0.05 skin and the fuselage's asserted share, the pieces tile the surface, the mass
  report's per-piece lines, refusal by both operands' names, then 1.5 mm and 3 mm regions on exactly the sources'
  faces, the fuselage's frames taken over under an inherited Skin row, the round trip keeps the sources).
- README section *A boolean result inherits its operands' skins (2026-11-20)*; Material Properties Help text.

Editor build: succeeded. Tests: `mesh_boolean_check` green with the new labels case; the mesh/boolean-adjacent
core checks all green (`project_yaml_check`'s fail-fast exit after its last "0 failures" line is the
pre-existing crash from the 15th); DocumentTest 369 passed / 3 failed (the three KNOWN TACS Tri3Shell fails; 17
new checks), RealProjectTest 47 / 0, LicenceTest 42 / 0.

### 5. Said to Matt, worth remembering

A fuse of a 1 mm and a 2 mm skin now puts a step change in shell thickness at the seam ring, and the FEA will
report the concentration there. That is what an unreinforced butt joint does; a real joint carries a doubler,
and there is no way yet to say "this joint is reinforced".

### Open at the end of the session

1. DONE at the end of the session: the probe's `-Trim=Case 1` (one correction, to test the weighing only) now
   weighs `BoolOp 1` through its operands' skins with no substitute: 16.05 kg, cg (0.343, 0, -0.021) m, so C_L
   required 1.035 at n = 3.99 (the 19th's operand-weighing substitute gave 17.58 kg and 1.134, double-counting
   the skins at the junctions; the structure weighed 15.89 kg on the 18th). The full re-trim of Case 1 against
   the new weight is still to run. (Probe gotcha: never pass `-Project=` to the commandlet -- UE takes it as
   its own uproject switch and then cannot find the commandlet class; the probe defaults to my_drone.)
2. The alpha 13.74 / 14.74 discontinuity (unchanged from the 19th).
3. A joint-reinforcement concept (doubler) for the fused seams, if the FEA concentrations there matter.
4. Everything still on the parked list from 18 November.
### 6. While Matt tested: Move Up / Move Down in the scene graph, and the largest wing's chord

Matt asked for moving scene items up and down relative to one another, where the dependency tree allows it, and
explained why it is not cosmetic: the panel method's wake options are set from the first wing in the graph. Asked
whether it was complicated -- no. I proposed the move with the dependency rule plus a sturdier fix for the
reference length (the largest wing's chord, so the order is cosmetic again); Matt: "Do both".

Built: `CanMoveEntity` / `MoveEntity` on the document (an entity never passes a boolean built on it, a boolean
never passes an operand or rises above a parameterised entity -- the file keeps `booleans:` after `entities:`),
*Move Up* / *Move Down* on the Scene tree's entity menu (greyed with the reason), the file follows the order;
`DefaultReferences` takes the LARGEST wing's root chord (area-weighted choice) instead of the first's -- until now
a tailplane listed above the wing set L_ref to the tail chord, shortening the wake and inflating C_m. No keyboard
shortcut (the tree view owns Up/Down). DocumentTest step *scene order*; README section.

The link was blocked while Matt tested from the main tree (the DLL open in his UnrealEditor.exe); he stopped
it on request. Then: build succeeded; DocumentTest 380 passed / 3 failed (the three known TACS Tri3Shell; the
11 new scene-order checks pass), RealProjectTest 47 / 0, LicenceTest 42 / 0. Snapshot refreshed. Committed.

---

## 2026-11-21 — Case 1 re-trimmed on the corrected weight; the 13.74-degree outlier narrowed to the HT; section friction drag made laminar/turbulent

### 1. Opening

Matt: "continue". The log's open items from the 20th were the full Case 1 re-trim against the inherited-skin weight and
the alpha 13.74 / 14.74 discontinuity, both headless, so the session started on those. Matt's message later in the
session redirected it: the intended "continue" was the Section Aerodynamics work (sections 5 and 6 below).

### 2. Case 1 re-trimmed against 16.05 kg (C_L required 1.035, was 1.134 on the operand-weighing substitute)

| start | best state | verdict |
|---|---|---|
| alpha 2, delta 0 (the dialog's default) | alpha 15.77, HT flap 25.9, C_L +0.01%, C_m -0.0027, residual 1.36 tol, 25 solves | stored WITH A WARNING (the C_m tolerance 0.002 unmet) |
| alpha 17, delta 12 | alpha 15.57, flap 32.1, C_L +0.24%, C_m -0.010, residual 5.1 tol, 25 solves | stored WITH A WARNING |

The lower required lift took the flap out of the 35-40 degree zone where the panel model degrades, and the lift now
closes. What is left is the moment: in the last seven corrections of the default run the state limit-cycles between
flap 25.6 and 26.0 degrees with C_m alternating +0.003 / -0.003, because the local dC_m/ddelta is about 2.6 times the
measured Jacobian's. The panel solution's C_m noise floor on this model is about 0.003, above the 0.002 tolerance. The
second run went astray on a Jacobian measured at flap 32-33 degrees where dC_L/ddelta read 0.0002 per degree: the flap
mesh changed between those two states (9017 to 9053 unknowns), which is a discretisation jump, not aerodynamics.

Matt's call (not made): a C_m tolerance of 0.005 would have closed the default run; left at 0.002.

### 3. The alpha 13.74 / 14.74 discontinuity (HT flap 16 degrees), reproduced and narrowed

Full-model panel probes at flap 16 (set by a temporary `deflection_deg: 16` on the HT flap in my_drone.yaml, backed up
byte-exact and restored, hash verified):

| alpha | C_L | HT share C_L | HT panels below Cp -2 | capped panels |
|---|---|---|---|---|
| 13.0 | 0.859 | – | – | 3 |
| 13.70 | 1.360 | 0.628 | 432 | 62 |
| 13.7393 | 1.359 | 0.626 | 396 | 64 |
| 13.80 | 1.120 | 0.396 | – | 26 |
| 14.0 | 0.906 | 0.185 | 96 | 7 |
| 14.7393 | 0.938 | 0.186 | 99 | 8 |

Established: (a) it is entirely the HT share -- every other share is unchanged to three figures; the worst Cp is at the
HT root leading edge over the VT, (1.469, 0.049, 0.434); (b) it is a band of roughly half a degree, not a knife edge;
(c) it needs the deflected flap -- at flap 0 the same two alphas are smooth (0.805 vs 0.867); (d) the HT ALONE with its
flap at 16 is smooth (C_L 1.706 vs 1.766 on its own reference area). So it is an interaction between the deflected HT
and the upstream wakes. Suspects: the front-boom and wing-root seam strips carry doublet strength of the wrong sign
(mu -0.15 beside neighbours at +0.165, the known TE-ending-on-a-body Kutta problem) and their sheets arrive at the
T-tail at z 0.40-0.46, the HT's height; at alpha 13.70 the probe flags one front-boom strip THROUGH the HT despite
routing. Not pinned: the probe does not print a share's own wake strips' doublet strengths, which is the next thing to
look at. The wake-check guard (10%) does catch the 13.74 state (-6.5%) in a trim.

Probe gotchas learned: PowerShell 5.1 splits an unquoted `-Alpha0=13.7393` into `-Alpha0=13` and `.7393` (the first run
measured at alpha 13 and saw nothing) -- quote decimal switches; the `-Panel=` probe has no flap-deflection switch.

### 4. Matt's redirection

"The last request should have been close to the following: (1) for the sectional aerodynamics analysis, compute the drag
coefficient for a panel method or conformal mapping analysis as the weighted average of a flat-plate turbulent drag
coefficient with a laminar flat-plate drag coefficient, weighted by the transition location on the upper or lower
surface; (2) change the legend labels: use boxes (not lines) for the legend symbols that identify the transition and
separation locations."

### 5. Built: the inviscid methods' friction drag

`AddBoundaryLayerCues` (core/src/section_aero.cpp) now integrates both plate laws over the whole surface from the
stagnation point at the local edge speed, projected on the wind -- laminar Blasius `Cf = 0.664 Re_s^-1/2` and turbulent
Prandtl-Schlichting `Cf = 0.0592 Re_s^-1/5` -- and takes the weighted average with the transition cue's arc fraction
`f = s_tr / s_TE` as the laminar weight (f = 1 when the surface is laminar to the trailing edge). `SectionSurface` gained
`cd_friction_laminar`, `cd_friction_turbulent` and `transition_fraction`. The boundary-layer method is untouched (its
drag is its own, Squire-Young). Said to Matt: this is the weighted average he named, not the plate composite with the
virtual origin, `C_D,turb(L) - (x_tr/L)(C_D,turb(x_tr) - C_D,lam(x_tr))`, which would be a one-line change.

Numbers (conformal map, NACA 0012, alpha 0): Re 1e6 friction Cd 0.00971 (was 0.0108 turbulent-only), per surface
0.00486 = 0.131 x 0.00136 + 0.869 x 0.00538, transition at the suction peak x/c 0.117; Re 5e7: 0.00464, laminar weight
0.061 (the Re_x rule fires at x/c 0.048). NACA 0012 at 8 degrees: lower surface laminar weight 0.626 (transition cue at
x/c 0.632), friction 0.00187 against 0.00352 turbulent-only.

### 6. Built: legend symbols

`SAerotelicLinePlot` draws a marker-only series' legend entry as a box of the marker's own size and colour (the
transition, separation, range-end and detachment cues); curves keep their line swatch. The label texts are unchanged
("transition cue (Re_x / adverse)", "separation (Stratford)", "Cpbar > 4/7: criterion ends"; "transition (e^N /
forced)", "separation (H_k threshold)", "detachment (c_f = 0)"). Help text and README updated.

### 7. Verification

`section_aero_check` rebuilt and green (0 failures; six new checks: laminar below turbulent, the weight is the arc
fraction, the average, the drag between the plates, the sum of the surfaces, smaller weight at Re 5e7). Editor build
succeeded. DocumentTest 380 passed / 3 failed (the three KNOWN TACS Tri3Shell fails, unchanged), RealProjectTest 47 / 0,
LicenceTest 42 / 0. The `-AerotelicSectionAeroSmoke` session ran and its Section-tab screenshot shows the legend boxes
(yellow transition, red separation, grey range end, magenta detachment) and Cd frict. 0.01039 for the conformal map on the
16-pole NACA 2412 refit at 2 degrees. Snapshot refreshed. Committed a082506 (Matt's my_drone.yaml / p38.yaml edits left
uncommitted, as before; my_drone.yaml was restored byte-exact after the probe runs).

### Open at the end of the session

1. The friction-drag weighting is the plain weighted average Matt asked for; the plate composite with the virtual origin is
   the stricter formula if he wants it (one line).
2. The legend label texts were left as they were; only the symbols changed. If Matt meant different wording, say which.
3. Case 1: closes in lift, limit-cycles in C_m at the 0.003 noise floor against a 0.002 tolerance. A C_m tolerance of
   0.005, or a larger delta step for the Jacobian, is Matt's call. The flap mesh changes at delta 33 (9017 -> 9053
   unknowns), which spoils a Jacobian measured across it.
4. The 13.7-13.8 degree HT outlier: an interaction of the deflected HT with the upstream wakes; the probe needs to print a
   share's own wake strips' doublet strengths (and a `-Delta=` switch) to pin it.
5. Everything still on the parked list from 18 November.

## 2026-11-21 (later) — scope assessment: macOS build and installation

Matt asked what supporting macOS for the build and installation would involve. Assessment only, no code changed.

Findings (file references in the chat answer): nothing in the repo targets a second platform today. The core C++ is
portable except `/fp:strict` on predicates.c and `.lib` link paths; OCCT and yaml-cpp are found by absolute Windows paths
in both `core/CMakeLists.txt` and `AerotelicUE.Build.cs`; the OCCT DLL staging relies on the Windows loader rule (macOS
needs @rpath/install_name_tool); every launcher/build/test script is a .bat/.ps1 (robocopy, findstr, dumpbin, wsl.exe);
FindPython probes `python.exe` under USERPROFILE; the TACS path runs through WSL, which on macOS collapses to a local
conda env (smdogroup channel has osx builds); the licence machine ID reads the registry with a Linux `/etc/machine-id`
fallback and no macOS branch; STEP export spawns `aerotelic_step_writer.exe` from `Binaries\Win64\StepWriter`; two
commandlets hard-code `C:\Users\Matt\devel_1\WingDesigner\projects\p38.yaml`. No installer exists on either platform; the
packaged folder is the deliverable. Kratos macOS wheels need checking before committing to a plan. The snapshot/Live
Coding workaround is Windows-only and would simply not be needed on macOS.

Recommendation given: three tiers (build-only port of core + UE target; app features that shell out; installation /
signing / notarisation). Awaiting Matt's decision on whether and how far to go; a Mac to build on is a prerequisite
(UE for Mac needs Xcode and cannot be cross-compiled from Windows).

## 2026-11-28 — where we left off; the forces-and-moments table transposed

### 1. Opening

Matt: "Look through the logs, tell me where we left off." Answered from this log and the memory index: nothing in the
repo had changed since 21 November; the three decisions waiting on him were the trim C_m tolerance (0.002 vs 0.005),
the friction-drag formula (plain weighted average vs the virtual-origin plate composite) and whether to start the macOS
port; plus the parked list of 18/19 November.

### 2. Ask: transpose the Panel Method forces-and-moments table

Matt: "Transpose the forces and moments table in the Panel Method dialogue. The components of the coefficients should
be columns the components should be rows." Read as: coefficients across, bodies down (it was bodies across,
coefficients down).

Built in `HighOrderPanelDialog.cpp` `UpdatePolars` (the single-solution table of tab 4): a header row of the six
coefficients, each head the bold symbol over its description ("C_L" / "lift", split at the double space of the
existing names), then one row per body (`Shares` x `ByBody`) and a bold Total row; with one body only the Total row.
Widths 178 (body label) + 6 x 102 = 790 in the 820-wide window; the first picture clipped "Front Motor Cowling
(mirror)" at 130, hence 178. The sentence above the table now says "One row per body". README's tab description
updated. The six charts for a sweep are untouched.

Also added, to picture the table without a hand-driven session: `-AerotelicPanelSmokeAlpha=<list>` overrides the smoke
run's "0, 4" (documented in the README's testing notes).

### 3. Verification

Editor build green (Matt's dev-tree session was open from 11:12 with -LiveCoding=0, and the link still went through).
Snapshot refreshed; the smoke run from the snapshot on my_drone.yaml at alpha 4 wrote `panel_smoke_polars.png` showing
the transposed table: 12 body rows + Total, C_L 0.29684 (wake 0.29511), C_D 0.00189, C_m -0.25566. Committed with the
README.

Observation, not touched: the three "(mirror)" rows (Front Boom, Front Motor Cowling, Aft Motor Cowling) read 0.00000
in every column, as their columns did before the transpose. The table's note says a mirrored body carries both halves,
so either the mirror shares are empty by design (the image side folded into the parent's sums) or something is not
being attributed. Worth a look if Matt cares about per-body shares of mirrored bodies.

Run: `ue\run_aerotelic_snapshot.bat ue\Projects\my_drone.yaml` (the snapshot is refreshed; his open dev-tree session
from run_aerotelic_dev.bat predates the build and shows the old table until relaunched).

### 4. Ask: a viscous drag estimate in the table

Matt: "Add a viscous drag estimate as a column to this table. Initially, the skin friction coefficient for every point
in the surface triangulation of the selected body will be based on a simple Reynolds number calculation. The length
scale for the Reynolds number will be the distance from the leading edge of the component constrained in the xy plane.
A laminar or turbulent estimate can be used based on a Reynolds number criteria -- this methodology should be
equivalent to what is used in the Section Aerodynamics dialogue. With skin friction estimates at every point in the
mesh, the drag estimate for each triangle can be summed for each component and reported in the table, and the overall
drag for the vehicle derived from the sum of the components."

Proposal put first (confirm-before-implementing): Re input on the Set-up tab, running length = x minus the component's
leading-edge x at the panel's station, per-panel laminar/turbulent switch at Re_x 3.5e6 with the Section dialog's
plate laws at the local edge speed, shear along the surface velocity resolved on the stream, one new column and a
laminar-fraction note, a core routine with a flat-plate check. Open choices offered: Re on the reference length vs per
unit length; whether to add a total-drag column.

Matt's decisions: "The user input required should be a Reynolds number per unit length -- so there should be no
assumption as to which component's length scale should be used. I want two extra columns in the table... a viscous Cd
and the total Cd, which is the sum of the inviscid and viscous components."

### 5. Built

- Core `tripanel::FlatPlateFriction` (tri_panel.hpp/.cpp): per panel, the tangential surface velocity's magnitude q
  (relative to V_inf) and direction; running length s = x_centroid - x_LE along +x (aft); Re_s = (Re/L) q s; laminar
  cf = 0.664 Re_s^-1/2 below the transition Re_x, turbulent cf = 0.0592 Re_s^-1/5 at or above; force += t_hat cf q^2 A
  (the image about y = 0 added when asked, as Derive adds the pressure image); the mask selects a share's panels. The
  leading edge: with a span axis (wings), the foremost vertex of each band about 1.5 panels wide along the axis, the
  edge interpolated linearly between bands (a swept edge sampled at the grid's stations is exact); without (bodies),
  the component's foremost point for every panel. s floored at a tenth of the panel size. Returns force, wetted area,
  laminar area, panel count, the running-length range.
- `tri_panel_check` section 8 (thin box 1 x 1 x 0.004, nx 60, free stream on every panel): laminar plate 0.00814 vs
  Blasius 0.00843 on the wetted 2.008 (3.4% low: the centroid rule under-reads the leading-edge cell, which holds 13%
  of the laminar drag; tolerance 8%), turbulent 0.00590 vs 0.00592 (3%), transition fraction 0.350 at Re_tr 3.5e6
  and Re/L 1e7, image doubles, mask halves, swept plate per band 0.00814 = straight plate (from the nose it reads
  0.00543 with s to 1.49), no Re -> nothing. 56 / 0.
- UE: FSetup/FCase carry ReynoldsPerLength (per PROJECT length unit) and TransitionReX; FCoefs gains CDf, CDtotal,
  LaminarFraction; Derive fills them per share (span axis for bWing shares, mirror_y = bImagedSolve, the share's mask)
  and sums CDf over shares into the case. Dialog: Set-up rows "Reynolds number per unit length" (default 1.37e6 per
  metre = 20 m/s at sea level, scaled to the project's unit) and "Transition Re_x" (3.5e6); table columns now C_L,
  C_D,p (pressure/induced), C_D,f (skin friction), C_D (total), C_Y, C_l, C_m, C_n; a note under the table with each
  component's laminar share of its wetted area and the modelling caveats; window widened to 1040. Help and README
  sections written; the hint says the potential solution does not depend on the Re.
- Picture: my_drone at alpha 4, Re 1.37e6 per m: every component 100% laminar (chords ~0.3 m: Re_c ~4e5, far below
  3.5e6); wing C_D,f 0.00230, HT 0.00076, total C_D,f 0.00579 against C_D,p 0.00189, C_D 0.00768. Sanity: a laminar
  plate at the wing's Re gives ~0.0045 on the wing's own planform; S_ref counts the HT and VT planforms too, so the
  wing's share on S_ref comes down to about what is shown. Not independently verified against another code.

Verification: tri_panel_check 56 / 0; editor build green; DocumentTest 380 / 3 (the three KNOWN TACS Tri3Shell fails,
unchanged), RealProjectTest 47 / 0, LicenceTest 42 / 0; smoke picture from the snapshot. Committed 8081c3d (Matt's
my_drone.yaml / p38.yaml edits still uncommitted). Snapshot refreshed: `ue\run_aerotelic_snapshot.bat
ue\Projects\my_drone.yaml`.

### 6. Ask: L/D in the table

Matt: "Add a lift / drag (based on the total (inviscid + viscous) component) to the force and moments table in the
Panel Method dialogue." Built straight away (a column, no design choice): FCoefs/FCase `LoverD` = CL / CDtotal, NaN when
the total drag is zero (shown as a dash: the empty mirror shares); column "L/D  on the total drag" after C_D, two
decimals, per body row and Total; window 1120 wide (178 + 9 x 100). Help/README/table sentence updated. my_drone
alpha 4: Total L/D 38.65 (0.29684 / 0.00768); Wing 30.19, HT 22.62; the booms' negative pressure drag gives negative
ratios (Front Boom -84.94), as the Help says. Editor build green, smoke picture checked; the three commandlets NOT
rerun for this step (arithmetic on existing fields only). Committed after 8081c3d.

### 7. Debug ask: "Aft Boom (mirror)" not selectable for the boolean, yet apparently in it

Matt: in my_drone he fused all the non-spinning parts; "Aft Boom (mirror)" was not offered as an operand, the result
looks to include it, and the Forces and Moments table's component list does not show it.

Findings (the working my_drone.yaml, saved 13:17 today, 7490 lines changed against HEAD, and a headless
`-run=AerotelicBooleanProbe -Panel="BoolOp 1" -Alpha=4` on it):
- "Aft Boom" is a WING entity with `symmetric: true` (built tip to tip, semi-span 0.48, chord 0.10, at x 0.5) and
  `mirror: false`. Both halves are ONE body of one entity, so the picker rightly offers no "(mirror)" row (a mirror
  row exists only for an entity whose Mirror flag is on, BodyPicker.cpp SceneBodyChoices). "Front Boom" is the
  other way round: a half wing (no `symmetric`) with `mirror: true`, hence its two rows.
- BoolOp 1's operands: Wing, Fuselage, VT, HT, Aft Boom, Front Boom, {mirror: Front Boom}, Front Motor Cowling,
  {mirror}, Aft Motor Cowling, {mirror}. The fused body's trailing edges 5 and 6 run from (0.600, 0, 0) to
  y = -0.48 and +0.48: both halves of the Aft Boom are in the boolean, through the one operand.
- The panel shares on BoolOp 1: 'Aft Boom' = body 0, 842 panels, "wing (tip to tip)": one row carrying both
  halves (with the plane on, its y < 0 half is the image). 'Front Boom' 1074 panels and 'Front Boom (mirror)'
  0 panels: with the symmetry plane ON the mirror copy's panels are dropped at the cut and the image stands in, so
  every "(mirror)" row reads 0 panels and zeros, and the parent row holds both halves. Solved: 7538 unknowns,
  C_L 0.2909 (wake 0.2923).
Verdict: no defect in the boolean or the table; two booms modelled two different ways (symmetric wing vs mirrored
half wing). The table's "(mirror)" rows with the plane on are confusing, though: they always read zero.
Proposed (awaiting Matt): with the plane on, drop the empty mirror shares from the table and the charts, or label
them "(image of <name>, counted in its row)"; alternatively model the Front Boom like the Aft Boom (symmetric) so the
two read alike. No code changed.

Matt: "Shelve any changes on this issue. I don't want to make any changes at this time." Shelved; the empty
"(mirror)" rows with the plane on stay as they are. Added to the parked list.

### 8. Ask: surface fields -- Cp, transition front, skin friction; rename the tab

Matt: "To the panel method dialogue, when visualizing the solution, allow the user to select between the pressure
coefficient, transition front location (a two color contour based on being in front of or behind the transition
location), or the skin friction coefficient. Change the name of the tab to accommodate a broader capability."

Built (commit after 25caa46): `FlatPlateFriction` gains `per_panel` (SkinFriction::cf / laminar per panel of the
body); Derive stores them per solved body in `FCase::PanelCf` / `PanelLaminar` (shares merged by mask; empty without
a Reynolds number). The tab is now "Surface Fields": a combo at the top right picks Pressure coefficient Cp /
Transition front / Skin friction coefficient cf; FCpMesh carries cf and the laminar flag per vertex; the transition
field is two fixed colours (laminar #3a7bd5 blue, turbulent #d56b3a orange, grey = no estimate) with a legend in the
colour bar's place; cf uses the colour map with its own scale, auto 0 to the cf below which 98% of the WETTED AREA
lies (by count the small leading-edge panels, cf ~ 1/sqrt(s), gave 0.065 and left the surface one colour; area
weighting gives 0.0028 at Re 1e8/m). The colour-bar popup edits the active field's range; the hint says to give a
Reynolds number when a field has no estimate. Help/README rewritten for the tab. The smoke run now also saves
panel_smoke_transition.png and panel_smoke_cf.png, and `-AerotelicPanelSmokeRe=` sets the Reynolds number (my_drone
at the default 1.37e6/m is laminar everywhere, so 1e8/m was used for the pictures: laminar strips behind every
leading edge, Wing 14% laminar area, Fuselage 2%, HT 18%, booms/cowlings 32-38%; C_D,f 0.0062, L/D 25.6).
Verification: tri_panel_check 56/0, editor build green, the three smoke pictures checked; the three commandlets not
rerun for this step.

### 9. Ask: a body-of-revolution primitive (proposal put, awaiting Matt)

Matt: "Add a body of revolution parameterization to the set of primitives that can be created. Use as much of the
spinner dialogue as possible. Allow the user to specify a length scale which is the length along the axis of rotation."

Survey: primitives are PrimitiveModel (sphere/box/cylinder; core/primitive_model.cpp, PrimitiveSpec in project_yaml,
SPrimitiveDialog with a Shape combo and per-shape rows, MeshTab by shape, Add menu commands AddSphere/AddBox/
AddCylinder). The spinner is PropellerModel's revolved NurbsCurve (x/R, r/R, both end poles held on the axis, length
spinner_length x R), edited in PropellerDialog's Spinner tab: SCurveEditor with one FCurveEditorSlot (FixedPoles 0
and -1 on the axis, YClampLo 0, EqualAspect, XScale = length), a Length field, MakeDegreeSpin, Reset Knots, Reset to
Default (PropellerSpec's ogive poles), a reference-image bar; meshed as a LoftSource of rings with apexes
(apex_tolerance 1e-5); OCCT solid by revolving the NURBS edge.

Proposal (details in the chat answer): a fourth PrimitiveShape::Revolution with `rev_length` L (the one length
scale, along +x) and `rev_curve` (r/L against x/L, ends held on the axis), built centred on the origin like the
cylinder; the Primitive dialog gains a Profile tab that is the Spinner tab's editor and controls verbatim with L for
R; loft/solid/volume/area/extents/yaml/mesh-tab/Add-menu/README/tests; default profile = the spinner ogive scaled to
fineness ratio 4. Open for Matt: centred vs nose at the origin; default fineness; reference image on the profile.

Matt: "Yes to the first two choices. No to the last choice -- do not include the reference image on the profile
editor. Go."

### 10. Built: the body-of-revolution primitive

- core: `PrimitiveShape::Revolution`; PrimitiveModel gains `rev_length` (L, along x) and a NurbsCurve `rev_curve_`
  (x/L, r/L; `SetRevolutionCurve` pins the end poles to (0,0) and (1,0) and refuses a periodic curve;
  `DefaultRevolutionCurve` = the spinner's ogive poles with r scaled 0.18 -> 0.125, fineness ratio 4); the model got a
  copy constructor / assignment that clone the curve (mesh_check copies models). Mesh: `RevolutionLoft`, the
  spinner's ring loft centred on the origin (x from -L/2 to L/2), LoftOptions min_v 16 / min_u 6 / apex 1e-5 under
  mesh.Apply; BuildLofts hands the same loft; BuildSolid revolves the B-spline edge as `SpinnerSolid` does. Volume =
  pi int r^2 dx, area = 2 pi int r ds on the curve sampled 4000 times; Extents L x 2 r_max x 2 r_max; Validate: L > 0
  and the profile above the axis between its ends. ParseShape takes "revolution" and "body of revolution".
- yaml: PrimitiveSpec gains rev_length / rev_curve with a constructor filling the default (an old file without the
  keys reads the defaults); encode/decode; the three spec<->model copies (DocumentSubsystem x2, span_load_optimizer).
- UE: Primitive panel -- Shape combo "Body of revolution", a "Length L (X)" row + hint, and a PROFILE tab = the
  Spinner tab's SCurveEditor (end poles fixed, r >= 0, equal aspect, both scales L so the picture is in model units),
  Length L, Degree, Reset Knots, Reset to Default, an info line; no reference image (Matt). RefreshReadouts now
  validates first. MeshTab: the revolution is a lofted shape (the Grid rows apply). Add menu / toolbar: "Body of
  Revolution" (REV), AddPrimitive parses the label. Help text and README written.
- Tests: mesh_check 13 new checks (mesh vs OCCT's revolved solid 0.28%, Volume() vs mesh, extents, centring, a
  rectangular profile = the cylinder's exact volume and area, end poles held, a copy owns its profile, an
  axis-crossing profile refused) -- green; project_yaml_check round trip + old-file defaults -- green;
  DocumentTest step "AddPrimitive (Body of Revolution)" (built by its menu label, closed outward mesh, volume within
  2% of the model's -- the display-tolerance mesh reads 0.24704 against 0.25001, 1.2% low, so the first 1% bound
  tripped and was loosened with the reason in the source; x from -1 to 1, radius L/8). Full run: DocumentTest 386 / 3
  (the three KNOWN TACS fails), RealProjectTest 47 / 0, LicenceTest 42 / 0. Snapshot refreshed. Committed.
- Pictures: %TEMP%\aerotelic_rev\rev_main.png (the ogive pod in the viewport, REV button on the toolbar),
  rev_panel.png (Shape tab: Body of revolution, L 2, volume 0.25, extents 2 x 0.4956 x 0.4956), rev_profile.png
  (the Profile tab). Blind drive: double-click the scene row at (593,324) opens the Design panel; Profile tab at
  (1786,348) in a 1600x1000 window at (480,196); `-unattended` skips the welcome screen.
- Cosmetic: the Profile editor's equal-aspect fit in the tall narrow Design column shows r up to 2.5 for a 2-long
  body, so the curve sits low in the pane (the wheel / Fit View zooms in). The spinner's pane has the same rule but
  its x span is short. Left as is.

### 11. Matt: "This is not what I wanted" -- redone in dimensionless space

Matt: "I wanted the body of revolution to be defined in dimensionless space -- the first control point constrained
to x/L = 0, and the last control point constrained to x/L = 1. In a manner similar to the control point manipulation
dialogues used for the fuselage etc."

What was wrong: the Profile picture was drawn in model units (both editor scales = L) and both end poles were pinned
to the axis as the spinner's are. The fuselage editors draw x/L across (XScale 1) with the END POLES HELD AT x = 0 AND
x = 1 BY THE EDITOR'S OWN RULE (SCurveEditor::ConstrainPole: pole 0 -> x 0, last -> x 1, y free), not by FixedPoles.

Redone: the editor is XScale 1 / YScale 1 (x/L, r/L), equal aspect, labels "Axial fraction (x/L)" / "Radius (r/L)",
nose/tail names, no FixedPoles (so the end poles' radii are free, r clamped >= 0); Length L is a plain number that
does not rescale the picture. In the model SetRevolutionCurve pins only x (0 and 1) and clamps r >= 0; an end radius
above zero now gets a FLAT END DISC: RevolutionLoft follows the cylinder loft (u in [0,1] front disc, [1,2] the
profile, [2,3] aft disc, a disc omitted when that end is on the axis), BuildSolid closes the wire down to the axis
and along it, SurfaceArea adds pi r0^2 + pi r1^2, Validate requires end radii >= 0 and the interior > 0. mesh_check:
the end-pole check now "held at x/L 0 and 1, radii kept, a negative one clamped", plus an open-ended two-pole
profile at r/L 0.2 = a capped cylinder r 0.4 x 2 (exact volume and area; the mesh and the OCCT solid agree). Help,
hints and README rewritten. The default profile (ogive, ends on the axis) is unchanged, so the DocumentTest step and
the saved file format are unaffected.
Verification: mesh_check 0 failures (the axis-touching check now uses a degree-1 run along r = 0, since a negative
pole is clamped on the way in); project_yaml_check no FAIL lines (its harness prints failures only; the fail-fast
crash after "load cases: done" is the pre-existing one); editor build green; DocumentTest 386 / 3 (known TACS);
picture %TEMP%\aerotelic_rev\rev_profile2.png: x/L 0..1 across, r/L up, nose/tail names, Length L 2 below. Snapshot
refreshed. Committed.

### Open / caveats

1. Transition is the Re_x rule alone (Matt specified a Reynolds criterion); the Section dialog also fires at the
   suction peak (first adverse gradient). On small models at 20 m/s the whole airframe reads laminar, which the Re_x
   rule says and which is optimistic; the adverse-gradient cue or a lower Re_x would change it. Matt's call.
2. The running length starts at the planform leading edge, not the stagnation point.
3. No base drag, no interference, no roughness; blunt cowling faces get the plate law.
4. The Boolean probe commandlet does not print CDf (its setup has no Re).
5. The booms' negative pressure drag (Tail Boom -0.0041, Aft Boom -0.0019) is the known seam/wake artefact, untouched.

## 2026-11-28 (later) -- transition Re_x threshold: literature check

Matt: "This threshold value [3.5e6] seems to be larger than criteria that I have seen in the literature. Can you conduct a
brief study, and confirm this value?" Answer: NOT confirmed as a default. 3.5e6 is the quiet-flow upper bound of natural
flat-plate transition, not the typical value.

- Textbook engineering value (White, Anderson, Incropera, Fox & McDonald): Re_x,tr = 5e5 "typical", quoted range 3e5-3e6.
- Schlichting (Boundary-Layer Theory, ch. XVI): Re_x,crit = 3.5e5 to 1e6 for a flat plate at zero pressure gradient,
  depending on free-stream turbulence. Possible origin of 3.5e6: Schlichting's 3.5e5 lower bound, one decade out.
- Schubauer & Skramstad (NACA Rep. 909, 1947): transition Re_x saturates at about 2.8e6 once Tu < ~0.08%; this is the
  classic "very low turbulence" value and what the e^N method with N = 9 reproduces on a Blasius plate (Smith &
  Gamberoni 1956, van Ingen 1956; XFOIL Ncrit = 9 = "average wind tunnel").
- Michel (1951) Re_theta = 1.174 (1 + 22400/Re_x) Re_x^0.46 against Blasius Re_theta = 0.664 sqrt(Re_x) crosses at
  Re_x ~ 2.0e6.
- Linear-stability indifference point (Tollmien): Re_delta* = 520, Re_x ~ 9e4 -- the lowest possible natural value.
- Mack's N = -8.43 - 2.4 ln(Tu): 3.5e6 ~ N 10 (Tu ~0.05%, flight/quiet tunnel); 5e5 ~ N 3 (Tu ~1%).

Effect: my_drone at Re_c ~4e5 stays laminar under either 3.5e6 or 5e5; a 1 m chord at 20 m/s (Re_c 1.4e6) goes from
all-laminar to ~35% laminar. Proposal (no code until Matt confirms): default 5e5 in both section_aero.hpp and
tri_panel.hpp (or 1e6 as a middle value), Help text to quote the range and the Tu dependence, keep the field editable.

Correction (same session): the Section Aerodynamics dialog does NOT expose the Re_x threshold. RequestFor() in
SectionAeroDialog.cpp sets alpha, Re, n_points, ncrit, xft, h_sep only; transition_re_x stays at the header default and
the Help text (line ~837) states 3.5e6 as fixed. Only the Panel Method dialog has the "Transition Re_x" spin row
(HighOrderPanelDialog.cpp:1517). If the default changes, add a Section-dialog row beside "Reynolds (chord)" and reword Help.

### Built (Matt's go: "The new default of 5e5 is fine - make sure the default is consistent ... Add a Transition Re_x entry")

- One constant `aerotelic::kDefaultTransitionReX = 5.0e5` in NEW core/include/aerotelic/transition.hpp (with the
  literature summary as its comment); SectionAeroRequest::transition_re_x and tripanel::SkinFrictionOptions::transition_re_x
  both default to it, as do FAerotelicAeroTrim FSetup/FCase::TransitionReX and the Panel dialog's FState. No other copy of
  the number remains in code (grep 3.5e6: only the tri_panel_check case that sets it explicitly).
- tri_panel_check: new checks that both request structs share the constant (= 5e5), that the default leaves 0.05 of the
  Re 1e7 plate laminar (the 0.35 case now sets 3.5e6 explicitly), and that the earlier transition drags more. 59 / 0.
  section_aero_check 0 failures: NACA 0012 Re 1e6 alpha 0 unchanged (suction peak first, cd_f 0.00971); at alpha 8 the lower
  surface now transitions by Re_x at x/c 0.542 (was the peak at 0.632), laminar weight 0.535; Re 5e7 Re_x rule at x/c 0.005.
- Section Aerodynamics dialog: FState::TransitionReX, RequestFor passes it, new row "Inviscid: transition Re_x" [110 px
  entry] + subdued note under the alpha/Re/Points row (first put on that row: pushed the Points combo off the window, moved).
  Help INVISCID CUES paragraph rewritten with the range and citations; SectionAeroDialog.h comment; README (Panel Method
  skin friction + Section cues) updated.
- Verification: core builds; build_editor green (Matt's -game session from the main tree did NOT block the link this time);
  run_tests 386 / 3 (the three known TACS Tri3Shell fails) / 47 / 0 / 42 / 0; -AerotelicSectionAeroSmoke screenshot shows
  the new row with 500000 and the same NACA 2412 numbers as before (cl 0.4964, cd_f 0.01039: transition still at the peak
  at Re 1e6 alpha 2). Snapshot refreshed. Committed.
- For Matt: his running app is the main tree's run_aerotelic_dev.bat session and will not show the row until relaunched
  (the DLL on disk is new); run_aerotelic_snapshot.bat also has it.

## 2026-11-28 (late) -- Scene header right-click menu

Matt: right-click on the scene tree's "Scene" label -> Expand All, Collapse All, Show All, Hide All. Proposal accepted
("I like what you proposed... leave the body and layer flags alone"), go given.

Built (MainShell/AerotelicSceneTree.{h,cpp}): the header STextBlock sits in a borderless SBorder with OnMouseButtonUp;
a right button pushes an FMenuBuilder menu at the cursor (tooltip on the label says so). SetAllExpanded(bool): every
entity row and every body row with layers (collapse: all body rows too); the live state is what RefreshItems already
snapshots, so it holds through model edits. SetAllVisible(true): SetEntityVisible + SetBodyVisible/SetMirrorBodyVisible
+ SetLayerVisible/SetMirrorLayerVisible on everything; SetAllVisible(false): SetEntityVisible(false) ONLY, body/layer
flags kept (the asymmetry Matt chose). Status-bar lines for each. README scene-tree paragraph updated.

Verified live (my own -game instance on Projects/p38.yaml, mouse.ps1 at the header's screen position, screenshots in
%TEMP%\aerotelic_tree): menu opens with the four entries; Collapse All -> 9 entity rows only; Hide All -> empty
viewport, "All 9 entities hidden."; Show All -> everything back INCLUDING the BoolOp 1 operands that p38 loads hidden
(they then z-fight with the boolean result -- inherent in "show all objects"); Expand All -> full hierarchy. Note for
the blind drive: -AerotelicProject= needs an ABSOLUTE path (a bare p38.yaml resolved against Engine\Binaries\Win64),
and the window opened on the second monitor (3040,196) the second time -- read the window rect from mouse.ps1 windows.
Tests after the build: DocumentTest 386 / 3 (the three known TACS Tri3Shell fails), RealProjectTest 47 / 0, LicenceTest
42 / 0. Snapshot refreshed 22:11. Committed. Matt's 20:56 -game session was gone by 22:11 (not stopped by me: I stopped
only my own two instances, pids 28888 and 24556).

## 2026-12-01 -- aerostructural range optimisation of my_drone (autonomous run)

Matt: "Using the drone model in the project folder, perform an aerostructural optimization that attempts to maximize the
range of this electric vehicle. Assume that you cannot change the efficiency or battery energy parts of the Breguet range
formula for an electric vehicle. Rather this optimization will use the simplex model already developed to modify the
structures and outer mold line of the BoolOp 1 solid body. The aero analysis comes from the panel method, the structural
analysis can come from TACS or Kratos (your pick). The load constraints are identified in the Vn diagram. You can change
any of the planform variables, or structural variables -- to improve L/D or the structural weight respectively. Assume
battery mass is fixed." Process changes: (1) the V-n cases follow the weight: Case 1 at the nose-up stall line and n = 4,
Case 2 at n = 4 and 1.5 V_A, Case 3 at that speed and n = -2, Case 4 at the nose-down stall line and n = -2; (2) trim
convergence |C_m| < 0.05 about the cg, the lift tolerance as it is; (3) a constraint: first structural mode > 6 Hz.
Mid-task: "Assume that you cannot change the internal volume of the fuselage."

---

## 2026-12-03 (continued) — five design proposals, NO code (point-driven placement, opt menu, constraints, viz, pinning)

### 1. The ask

Matt, no code development, a written proposal for each of five issues:
1. Expand the design variables so that intersection between solid bodies is NOT guaranteed. The translation of a solid
   body must stop being a hard-coded value; the change in position of a POINT on one body should drive the placement of
   a DIFFERENT body. Propose a mechanism.
2. An optimization menu that lets the user select which design variables can change over a single optimization process,
   with a min and max per variable.
3. The constraint functions -- what are they.
4. How to visualise the set of solutions, show the evolution of the optimization, and visualise the efficacy of the
   routine in finding the solution.
5. How to pin two different pieces of structure together.

### 2. How it was worked

Ultracode is on, so this was grounded with a Workflow (`vn-design-proposals`, 5 codebase-survey readers + 3
placement-mechanism design agents, 8 agents, no errors) before writing. The survey covered: placement / scene-order /
point addressing; the optimiser VARIABLES table; the two-tier constraint structure; the plot widgets + recorded run
data; the FEA attachment primitives. The three placement approaches (assembly-mates / association-graph /
named-parameter-expressions) are persisted at the tool-results path in this session dir.

### 3. The delivered recommendations (prose only; NOTHING built)

1. **Point-driven placement** = an optional `PlacementDriver` on `ProjectEntity` (NOT in core's pure-geometry
   `Placement`), serialised under `placement:`. Anchor is a scene reference by name, resolved by the DOCUMENT (the actor
   has no FeatureTree), reusing the `DependsOn` scene-order relation wholesale (move-ordering, cycle rejection,
   QueueDependentRebuilds, second load pass all fall out free). Point addressed PARAMETRICALLY (eta, chord-fraction via
   AirfoilCoordsToXyz / station+around) -- the remesh-stable scheme -- or nearest-vertex snap (MassItem.attach_point)
   for a boolean result. `T_driven = A_full + offset`, worked full-scale so model scale cancels. Intersection handling
   is two-tier: HARD = the existing degenerate/non-manifold C++ throw -> flat +10 non-buildable penalty (zero new code);
   SOFT = a NEW connected-component count on the fuse result -> a graded gap penalty in range_opt.measure(), because the
   silent two-piece-airframe case passes IsClosedManifold and then floats in the FEA. Recommend soft for the gap (the
   simplex needs a gradient back to contact), hard for degeneracy. Effort ~3-5 days headless, +1-2 for an authoring tab.
2. **Optimization menu** = the min/max ALREADY exist as the lo/hi columns of the 7-row VARIABLES table in
   range_opt.py; what's missing is a per-variable ACTIVE flag and any UI. Proposal: a Model > Optimization dialog
   (active checkbox + editable min/max/baseline per row) writing an opt-config block that range_opt reads instead of
   the hard-coded table; frozen rows pinned at baseline (shrinks the simplex dimension). Caution: the evaluations cache
   re-scores on resume, so a changed active-set/bounds should start a FRESH --out.
3. **Constraints** = two tiers. INNER (tacs_range_sizing.py, SLSQP, HARD, uses the TACS adjoint): KS failure <= 1 per
   component per case, f1 >= 6 Hz floor, thickness box bounds. OUTER (range_opt.measure(), Nelder-Mead has no constraint
   concept, all SOFT additive penalties): non-buildable +10 (how the hard C++ throws resurface), trim lift error, trim
   |C_m| > 0.05, bound-violation term, proposed disconnected-airframe gap. Only genuinely hard refusals = the C++
   geometric throws, and even those resurface as a penalty not an un-scored point. The FEA force-balance residual is
   computed but UNREAD -- a candidate soft constraint/diagnostic.
4. **Visualisation** = history.csv + evaluations.json + best/ + report.md already hold the data. Lowest-effort:
   matplotlib figures in write_report (best-so-far convergence trace, per-variable traces, 2D design-space scatter
   coloured by J) -- zero UI risk. In-app next: feed SAerotelicLinePlot the convergence + per-variable traces; a
   scatter/parallel-coords fork for the design cloud; a stacked penalty-breakdown plot is the highest-value efficacy
   view (shows whether the optimiser is fighting trim/buildability/bounds). Single-objective = no Pareto front; show the
   trajectory + sampled cloud; a true Pareto plot only if a 2nd objective (range vs mass) is added later.
5. **Pinning structure** = separate bodies NEVER auto-merge in the FEA (AppendBody = disjoint node block per body; only
   intra-body coincident nodes merge), so two touching structures float unless tied. Primitives exist (wired for flap
   hinges today): FTie (123, pinned/ball), FLink (123456, rigid weld), FBar (CBUSH, compliant), RBE3 (distributor).
   Proposal: a generic "Structural Join" (two entity/body refs + a region on each + a joint type) resolved into those
   primitives + region addressing by parametric patch / nearest-node (never raw indices); plus an opt-in GLOBAL
   cross-body coincident-node merge pass for continuous shared boundaries. No solver-side code, only a resolver.

Through-line: 4 of 5 reuse existing machinery (the DependsOn relation for 1 and 5, the bounds/penalty wiring for 2 and
3, the LinePlot + recorded history for 4). The one genuinely-new piece worth care is the silent-gap detector, because a
disconnected airframe is the failure mode that passes silently today. Awaiting Matt's GO before any implementation
(confirm-before-implementing). The range optimisation continues in ue\Projects\range_opt in the background, untouched.

### Matt's verdict and the build

Matt: (1) DISAGREES with proposal 1's two-scheme addressing -- wants, for wings AND fuselages, to MOUSE-PICK a point and
record two parametric (u,v) surface coords that are invariant to the length scale, saved in the YAML and used as the
anchor instead of xyz. Asked for my thoughts (a discussion, not a build). (2) LIKES proposals 2 (optimization menu) and
4 (visualisation): "implement these". (3) UNSURE on 3 (constraints) and 5 (pinning): "delay".

Grounding workflow `opt-menu-viz-grounding` (4 general-purpose survey agents, 0 errors): confirmed Matt's (u,v) is
sound -- both surface families already have a full-surface 2-param map (wing (s~eta, airfoil-curve t); fuselage/nacelle
(x_frac, around)) evaluated FULL-SCALE, so scale-invariant by construction; per-vertex (u,v) is ALREADY stored on every
loft body (BodyStructurePlan.vertex_u/vertex_v via AssignLoftParameters, reachable through LastStructurePlans). The
genuinely-new pieces: pick->(u,v) inversion (barycentric interp of the hit triangle's vertex (u,v); SceneView pick +
Moller-Trumbore today returns world xyz + body only, like MassPropertiesDialog), ONE public SurfacePoint(entity,body,u,v)
resolver, and an anchor schema. Honest hard parts: BOOLEANS have no parameterisation (vertex_u/v empty) so a fused-body
anchor must fall back to xyz+nearest-node or anchor an operand; airfoil TE seam / nose+tip+flap-end caps are NaN
(nearest-vertex fallback); symmetric-wing u sign (port negated, u in [-1,1]); barycentric (u,v) is tessellation-dependent
at PICK time, but the stored (u,v) RESOLVES exactly through the parameterisation (density-independent) -- so pick
approximate, store exact-resolving.

IMPLEMENTED proposal 2 + 4 (Python verified; C++ compiles, link blocked by Matt's live session):
- ue/tools/range_opt.py: `--config <json>` (Model > Optimization's sidecar). New resolve_variables() merges the config
  over the built-in VARIABLES: {"variables":[{"name,active,min,max,baseline"}]}; active:false = frozen at baseline,
  dropped from the simplex vector (its baseline still fed to every design via var_baseline so design_json never
  KeyErrors). Evaluator now takes the resolved variables, derives var_names (active, vector order) + var_baseline (all);
  REFUSES to resume a run whose variable count or names changed (length guard on the cache + variable_names in
  state.json) -- a changed set needs a fresh --out. x0/lo/hi/step built from the active rows; no-active-vars path writes
  a baseline-only report. design_json / evaluate / append_csv / write_report / final log all use var_names now.
  Verified: import OK, resolve_variables (freeze 2, retighten bounds, ignore unknown) OK, no-config default == 7 active.
- ue/tools/range_opt.py write_figures() (matplotlib Agg; WingDesigner env has mpl 3.10.9/np 1.26.4): 5 PNGs beside
  report.md, embedded in it -- fig_convergence (J per eval + best-so-far, log-y, feasible green/penalised amber/
  not-buildable red, best starred), fig_drivers (L/D left + mass right, the two Breguet factors), fig_variables (small
  multiples, each active var vs eval with bounds dashed / baseline dotted / best starred), fig_design_space (two
  most-varied vars scattered, coloured by J, colour capped at 90th pct), fig_penalty (summed penalty per eval). Each
  figure try/except-guarded so a plot fault never sinks the report. VERIFIED by rendering all 5 against the real 80-eval
  run, then generated them INTO ue\Projects\range_opt (non-destructive, PNGs only): best eval 79, J 0.5016, L/D 14->28,
  mass 35->34 kg -- the range gain is almost all L/D.
- ue/Source/AerotelicUE/Dialogs/OptimizationDialog.{h,cpp} (NEW): modeless SWindow cloned from the LoadCasesDialog
  idiom; a table of the 7 variables, per row an active SCheckBox + name + min/max/baseline type-and-enter fields (the
  V-n NumField pattern); Reset-to-defaults / Vary-all buttons; Help. Writes <project>_optimization.json beside the
  project (DustDialog::DefaultCaseDir idiom; UserDir fallback) via the Json module on every edit; loads it back on
  reopen. YAML untouched. Menu wired: AerotelicCommands.h/.cpp (Optimization UI_COMMAND) + AerotelicMainShell.cpp
  (MapAction + FillModelMenu entry after Load Cases + include).
- BUILD: build_editor.bat compiled OptimizationDialog.cpp / AerotelicCommands.cpp / AerotelicMainShell.cpp CLEANLY;
  only LNK1104 at the final link because Matt's live -game devel session (UnrealEditor.exe pid 25720, uproject
  C:\Users\Matt\devel_1\aerotelic\ue, -LiveCoding=0) holds UnrealEditor-AerotelicUE.dll. Did NOT kill it. TO DEPLOY:
  close that session, then build_editor.bat -> run_aerotelic_dev.bat (or refresh_snapshot.bat -> run_aerotelic_snapshot.bat).
Proposals 3 and 5 deferred at Matt's request. The background range run is FINISHED (pid 52704 gone, 80 evals).

### 2026-12-03 (cont.) REDESIGN: YAML-path variables + (u,v) in Transform (Matt: "both now")

Matt rejected the fixed 7 scaled-knob list. New: the Optimization dialog lists EVERY alterable variable from the project
YAML as a HIERARCHY dropdown; pick a leaf; min/max are ABSOLUTE constants (either may be blank). And the (u,v) link
belongs in the Transform dialog (hardcode a value OR toggle + mouse-pick a surface (u,v)). Grounding workflow
`yaml-variable-opt-grounding` (3 agents): yaml-cpp is a walkable/mutable node tree (no path abstraction, but mutating a
Node before Decode is trivial); the commandlet opens whatever -RangeProject names and never re-reads, so a PYTHON
preprocess (load baseline YAML, set absolute fields, write per-eval project) applies arbitrary fields with ZERO C++
commandlet change; ~9000 numeric leaves but ~8700 are airfoil/NURBS coordinate bulk (~150-200 meaningful); yaml-cpp is
statically linked into the UE module so the dialog can walk the YAML directly; the Transform dialog
(MainShell/AerotelicTransformDialog.cpp) edits a draft placement, has NO 3D view, and the existing pick returns world
xyz + body not intrinsic (u,v).

BUILT + VERIFIED (Python side, Part 1): ue/tools/range_opt.py now supports PATH variables addressed by a grammar shared
with the dialog: dotted keys + `[name=Wing]` (robust to reordering) / `[0]` / nested `poles[1][1]`. path_get/path_set/
apply_overrides; resolve_variables(config, base_project) returns entry dicts {kind name|path, key, label, lo, hi, step,
baseline, active} -- a 'path' entry's baseline is READ from the project, bounds are absolute constants (blank -> +-inf),
step derived; a 'name' entry is the old scaled knob (backward-compat; no config -> 7 names active). Evaluator.write_project
deep-copies the baseline project, applies the active + frozen path overrides, dumps a per-eval project.yaml (PyYAML
safe_dump), and runs the commandlet on IT; design_json drops the wing/ht geometry block when there are no name-vars
(geometry comes from the overridden YAML) and keeps skins/structures (the inner sizer) + cruise. Figures/report/CSV use
var_labels/var_names. INTEGRATION TEST PASSED: one baseline eval, semi_span override 1.5->1.8 => the commandlet's
yaml-cpp loaded the PyYAML file, built wing_span 3.6 m, result ok=true, mass 42.2 kg -- the whole mechanism works with
NO commandlet change. Offline tests green (path round-trip, frozen, no-wing-block, name-mode backward-compat).
BUILT + COMPILES (Part 1 C++ dialog): ue/Source/AerotelicUE/Dialogs/OptimizationDialog.cpp REWRITTEN as a YAML-hierarchy
tree picker -- serialises the live project (SaveProjectToPath to a temp) and walks the yaml-cpp node tree (yaml-cpp is
statically linked into the UE module) into an STreeView; numeric leaves are selectable (Add), non-numeric scalars and
empty branches pruned, spline weights/knots hidden behind a toggle (poles kept). Each picked variable gets ABSOLUTE
min/max text fields (blank = unbounded) + its current value shown; the path grammar (dotted keys, [name=X]/[i], nested
indices) matches range_opt.py exactly. Writes/loads <project>_optimization.json (path-format). Menu wiring already in
place. build_editor.bat Result: Succeeded, no errors; snapshot refreshed (DLL 19:14). Part 1 DONE + DEPLOYED.

PART 2 ((u,v) in the Transform dialog) -- BUILT (Matt: "both now") + HEADLESS-VERIFIED; the mouse-pick needs Matt's live test.
- CORE: PlacementAnchor{entity, body, u, v} + std::optional on ProjectEntity (project_yaml.hpp); Encode/DecodeEntity
  write/read placement.anchor (project_yaml.cpp:1441/1479). core REBUILT (cmake VS18 Release, aerotelic_core target).
- ACTOR: FAerotelicPlacementAnchor + TOptional member + Get/SetPlacementAnchor (AerotelicEntityActor.h). UE-side mirror
  of the core type (no yaml-cpp in the actor header).
- DOCUMENT (AerotelicDocumentSubsystem): SurfaceAnchorPoint(src,body,u,v)->full-scale point (MESH-based: find the uv-
  triangle via Bary2D over GetLastMeshes + GetLastStructurePlans vertex_u/vertex_v, barycentric-interpolate the model
  xyz, map by the source EntityTransform R*x+T; nearest-uv fallback); PickSurfaceUV(ray)->(body,u,v) (Moller-Trumbore
  over GetPlacedMeshes, barycentric of the hit tri's vertex (u,v)); ResolveSurfaceAnchor(driven)->sets translation +
  ApplyPlacement; CanAnchorToSource = a built wing (only wings carry per-vertex (u,v) on the actor). Save writes the
  anchor (actor->ProjectEntity); load sets it (ProjectEntity->actor) + a RESOLVE PASS after all entities built, before
  the booleans. So a reopen and EVERY optimiser per-eval reload re-resolve the anchor -> a driven body tracks the wing.
- TRANSFORM DIALOG (AerotelicTransformDialog.cpp, now 470x760, scrollable): Translation tab gains "Anchor the origin to
  a point on a wing's surface" (enabled only when a built wing exists); when on -> a wing-source combo, a Body field, u
  (span, -1..1) + v (round, 0..1) fields, a resolved-point read-out, and an embedded SAerotelicSceneView showing the
  source (SetShownActors, no spawned copies) where a CLICK picks the surface (u,v) and a miss orbits; the xyz fields
  disable while anchored. Apply stores the anchor on the actor + ResolveSurfaceAnchor; unticking clears it.
- VERIFIED HEADLESS: added a Front Boom anchor {Wing, Main, u 0.073, v 0.5} to a copy of my_drone, ran the commandlet
  (-NoFea): no resolve failure, result ok, Front Boom translation RESOLVED (-0.30,0.11,0)->(-0.0033, 0.1095, -0.0022)
  -- 0.073*semi_span 1.5 = 0.1095 exactly (u IS the span fraction), the point sits on the wing surface; the anchor
  round-tripped in the saved project; the fuse still closed. The typed-u/v path uses the SAME SurfaceAnchorPoint, so it
  is covered. ONLY the GUI mouse-pick (PickSurfaceUV via the embedded view) is unverified -- needs Matt live. Known
  risks to watch: GetPlacedMeshes(false,0) vertex order vs GetLastStructurePlans (the pick's (u,v) mapping assumes they
  align); fuselage sources not yet supported (no per-vertex (u,v) cached on the actor) -- wings only for now.
All builds Succeeded; snapshot refreshed. Live in-editor propagation-on-wing-edit is a follow-up.

### 2026-12-03 (cont.) two Transform edits (Matt) + the blank-view confirmation

Matt: (1) the anchor checkbox must be PER-AXIS -- separate X/Y/Z checkboxes at the top; a checked component follows the
(u,v) surface, the rest stay typed. (2) add more source parameterisations, START WITH THE FUSELAGE. (confirm) the empty
rectangle under the u/v fields = the embedded 3D pick view; it was blank because the source was not defaulted.

BUILT + HEADLESS-VERIFIED:
- PER-AXIS: PlacementAnchor gains std::array<bool,3> axes (default all true; an older anchor with no `axes` key anchors
  all three -- back-compat); serialised as `axes: [x,y,z]` (flow). Actor FAerotelicPlacementAnchor.Axis[3]+AnyAxis();
  ResolveSurfaceAnchor sets translation[i] only for checked i. Transform dialog: three X/Y/Z SCheckBoxes at the top of
  the Translation tab, each typed field disabled only when ITS axis is anchored; the anchor panel+view show when ANY is
  checked; the draft is bAnchor[3]+AnyAnchored().
- FUSELAGE SOURCE: the fuselage model already fills vertex_u/vertex_v (AssignLoftParameters, fuselage_model.cpp:351) and
  the actor caches Model->LastStructurePlans() unconditionally (AerotelicEntityActor.cpp:874) -- so the mesh-based
  resolver/pick already work; CanAnchorToSource now accepts Wing OR Fuselage. (The header "empty for anything but a wing"
  comment was stale.) u = length fraction, v = around; dialog labels/hint made body-generic ("On body:", "u:"/"v:").
- BLANK VIEW FIX: Draft->AnchorEntity defaults to the first source at open (was empty until the user touched the combo,
  so FindSource returned null and the view showed nothing); UpdateSourceView runs when an axis is ticked.
- core REBUILT (cmake Release); UE rebuilt (full, header changed, 342 s); snapshot refreshed (DLL 22:06).
VERIFIED HEADLESS (one commandlet, -NoFea, result ok): Front Boom anchored Wing axes [X off, Y on, Z on] -> X stayed
-0.300, Y 0.1095 (0.073*1.5), Z -0.0022, axes round-tripped [false,true,true]; Aft Boom anchored FUSELAGE axes all on
-> [0.5,0,0] resolved to [0.55, 0, 0.068] on the fuselage surface, axes [true,true,true]. The GUI mouse-pick is still
the only unverified-blind piece. NEXT parameterisations after fuselage: nacelle/lofted-nacelle/primitive as wanted.

### 2026-12-03 (cont.) BUG: anchored entity's free-axis edit lost on Apply (Matt: HT Y won't go to zero)

Matt found his HT (anchored to the VT, axes [X on, Y OFF, Z on]) would not let him type Y=0. DIAGNOSED: a bug I added in
the per-axis Apply. The anchored branch did SetPlacementAnchor + ResolveSurfaceAnchor; ResolveSurfaceAnchor reads the
ACTOR's current GetPlacement() for the non-anchored axes, so the draft's typed Y was never applied and the field snapped
back on Apply. FIX (AerotelicTransformDialog.cpp Apply): ApplyPlacement(Draft->P) FIRST (lands all typed components incl.
the free Y), THEN SetPlacementAnchor + ResolveSurfaceAnchor (overwrites only the anchored axes over it). Load-time resolve
was already correct (the file carries the free axis; resolve keeps it). UE rebuilt (dialog-only, 32 s), snapshot refreshed
(DLL 23:51). GUI Apply is blind-untestable; the underlying per-axis keep-free-axis behaviour is already verified headless
(Front Boom un-anchored X stayed -0.300). Note: Matt is anchoring the HT to the VT tip (u 1, v 0.25) -- the feature in use.

### 2026-12-04 THREE fixes (Matt: make the changes, decide questions yourself, note them)

Grounding workflow `three-fixes-grounding` (3 agents). All BUILT + regression green (386/3 same pre-existing TACS, 47/0,
42/0 -- RealProjectTest confirms the rewritten DependsOn did not break booleans); snapshot refreshed (DLL 01:01). UE
rebuilt (no core change). Python verified by unit tests; one commandlet run confirmed the gap field live.

1. LIVE ANCHOR PROPAGATION (the dependency issue): DependsOn (AerotelicDocumentSubsystem) is now a NON-static const
   instance method + DependsOnImpl(visited set): a boolean depends on its operands (iterated through the same walk, so a
   boolean over an anchored operand is covered) AND an anchored entity depends on its source by name, transitively.
   QueueDependentRebuilds prepends a guarded forward re-resolve pass: every entity transitively anchored to the moved
   Entity is ResolveSurfaceAnchor'd (in build order, source-before-driven) BEFORE the booleans over them are queued, so
   a fuse rebuilds from the moved geometry. OnEntityGeometryChanged is a no-op while bPropagatingAnchors (ResolveSurfaceAnchor
   -> ApplyPlacement re-fires it; the guard stops recursion). RemoveEntity SPLIT: boolean results still cascade-destroy,
   but an entity anchored into the removed set keeps its placement and only loses the link (SetPlacementAnchor cleared) --
   NOT destroyed. ResolveSurfaceAnchor + the Transform dialog Apply both refuse a cycle (DependsOn(Source, Driven)).
   Load resolve pass wrapped in a fixpoint loop (handles a legacy file whose driven precedes its source). SceneTree
   delete-confirmation lists only booleans as cascading, Doc->DependsOn. Live in-editor MOVE propagation is GUI (Matt to
   confirm); load-resolve + no-regression verified headless.
2. FUSE GAP DETECTION: DECISION -- I did NOT add a new core ConnectedComponents() (a naive index-only one mis-counts raw
   boolean seams); the boolean ALREADY splits its result into shells via the position-welded SplitShells union-find, and
   NBodies == the component count. Surfaced it as result.json airframe.n_components (commandlet). DECISION -- the gate is
   BASELINE-RELATIVE not absolute: my_drone's airframe is normally 8 disconnected pieces (checked), so ">1" would reject
   everything; range_opt stores the baseline count in state.reference and in evaluate() (EARLY, before the costly sizing)
   treats n_components > baseline as infeasible with +10, so the simplex ignores it. Verified the field live (a boom
   pulled onto the wing -> 6 pieces vs 8, correctly NOT flagged; a physical >8 case was not reliably constructed because
   my_drone's topology merges when a boom moves onto the wing -- the gate/field are verified in parts + unit test).
3. CRUISE via the picker: the right field is load_cases.vn_diagram.v_c_k (my_drone HAS it + its band). The bridge already
   reaches design.json cruise.k. The ONE real gotcha was the commandlet clamping k to the project's v_c_k_min/max
   (0.9-1.3), silently truncating a wider picker range. FIX: write_project, when a path variable drives v_c_k, widens the
   per-eval project's v_c_k_min/max to the variable's [lo,hi] bounds, so the clamp tracks the picker. Verified headless
   (k 1.45 stays in the widened 0.6-1.6 band, bridge carries it). Older files lacking v_c_k fail fast at resolve_variables;
   remedy = round-trip once through the Load Cases dialog (encode always emits the keys).

### Build finished (Matt closed his session)

Matt closed pid 25720. build_editor.bat -> Result: Succeeded (DLL linked, 17:57). run_tests.bat: DocumentTest
386 passed / 3 failed, RealProjectTest 47/0, LicenceTest 42/0. The 3 fails are the KNOWN pre-existing TACS coarse-mesh
convergence checks (tip deflection -17.9%, peak von Mises, degenerate first bending pair 12.01 vs 10.94 Hz) -- identical
to the 386/3 baseline before this change, in the TACS shell path my change does not touch. NO regression from the
optimization dialog or the Python work. refresh_snapshot.bat -> snapshot at devel_1\aerotelic_snapshot\ue has the new
DLL (17:57) + the updated range_opt.py (--config/resolve_variables present). Ready: launch run_aerotelic_snapshot.bat,
Model > Optimization.

### Decisions I took (no one to ask; stated here so they can be overruled)

1. Objective: electric Breguet R ~ (L/D) / m. J = (m / (L/D)) relative to the baseline + penalties. m = sized airframe +
   the 24 kg of point masses (fixed). L/D at a 1 g trimmed cruise whose SPEED IS A DESIGN VARIABLE (so the optimiser
   flies each design at its best L/D). The induced drag is the Trefftz-plane drag of the configuration's binned span
   loading (Glauert series), not the panel method's pressure drag (0.039 at C_L 0.48 against a Trefftz 0.0126: the seam
   artefacts are three times the physics); friction is the flat-plate estimate at the cruise Reynolds number.
2. Solver: TACS (the adjoint gradients make the inner sizing cheap; Matt's stated goal for TACS).
3. Nested: the simplex (Nelder-Mead, the span-load optimiser's parameters) drives seven OML variables -- wing span scale,
   root and tip chord scales (quarter-chord line kept), mid and tip twist pole increments, HT chord scale, cruise speed
   -- and inside every evaluation the structure is sized by SLSQP on TACS gradients over 12 thickness groups (wing skin,
   wing spars, wing ribs, HT skin, HT internals, VT skin, VT internals, fuselage skin, fuselage internals, boom skin, boom
   internals, cowling skins) to KS <= 1 in all four cases and f1 >= 6 Hz. A simplex over 19 variables at 7-13 minutes an
   evaluation would need several hundred evaluations; the nested form needs tens. Fuselage geometry untouched (volume).
4. The booms and cowlings have NO material in my_drone.yaml, which left the fused Body 1 out of the FEA and the weight
   (the inherited-skin rule). The run gives them the wing's 2024-T3 at 1 mm (then sized). Baseline weight becomes
   41.16 kg instead of 39.77.
5. The V-n CL_max 1.2 is referred to the chosen wings' area INCLUDING the fin (S_ref 1.3446 m^2 by DefaultReferences), so
   Case 1 = alpha 22.5 deg / elevator -44 deg: potential flow has no stall and the case sits at the method's edge. Left
   as specified; flagged. (The Load Cases dialog's own S_ref had read 1.4206 on 11-20; not chased.)

### Built (this session; editor build green; suites run while the optimisation ran -- see the end)

- `AerotelicRangeEvalCommandlet.{h,cpp}`: one evaluation headless (design JSON -> apply -> weigh -> V-n cases -> trims ->
  FEA jobs on TACS kept -> cruise + span loading -> design.yaml + result.json). `FRequest::JobDir` (kept job directory).
- `structural_fea_tacs.py`: `frequency_sensitivities` (ModalProblem.evalFunctionsSens, d f/d t).
- `tools/tacs_range_sizing.py`: multi-case grouped SLSQP sizing with the frequency floor.
- `tools/range_opt.py`: the simplex driver (caching, passes, report). Inputs in `devel_1\aerotelic_opt\range\`:
  groups.json, extra_design.json (boom/cowling materials, trim starting points, 16 corrections / 8 Jacobians).
- README section "Range optimisation: planform and structure for an electric aircraft (2026-12-01)".

### Numbers from the end-to-end test (baseline planform, 32 m/s cruise)

UE evaluation 390 s (66 panel solves of ~5.5 s; FEA 12,283 nodes / 73,788 DOF, 7-17 s a case), sizing 375 s (12 SLSQP
evaluations of 31 s). Structure 17.15 -> 11.17 kg (total 41.15 -> 35.17 kg): wing skin 1.0 -> 0.4 mm (floor), wing ribs
2.0 -> 0.3, wing spars 2.0 -> 1.29, fuselage skin 1.0 (ACTIVE, KS 1.000 under Case 2), fuselage frames/longerons -> 0.3,
VT skin 1.0 -> 3.0 (its upper bound; it relieves the fuselage skin at the T-tail junction), HT skin 0.4, HT internals
2.44, boom skin 0.4, cowlings 1.5. f1 14.2 -> 8.8 Hz (floor 6 inactive at the baseline). Cruise: alpha 7.3, elevator
-7.0, C_L 0.479, Trefftz C_Di 0.0126 (e 0.86), C_Df 0.0089, L/D 22.3 (panel pressure drag would give 9.9). Case 1 from a
cold start (alpha 2) wandered into a non-operating point and stopped at -26% lift; with the warm start it trims
(alpha 22.5 / elevator -44.0, 21 solves). Case 3 oscillates at +1% lift (0.5% tolerance), 25 solves.

Optimisation run launched 22:50 (run1: 80 evaluations or 11 h, 2 passes, weight tolerance 2%). Best before I stopped
it to rebuild: eval 77, range x1.235 (+23.5%), span +30%, L/D 28.0. Results appended below.

### 2026-12-04 (cont.) Matt's own config run + commandlet honours the project cases + the --no-sizing restart

Matt authored `Projects/my_drone_optimization.json` (10 UNBOUNDED geometry variables via the YAML-path picker: Wing
translation x/z, semi_span, le_curve.poles[1][1], three twist poles, two dihedral poles, Fuselage length) and asked me
to run it. First launch used the WRONG load cases -- Matt had trimmed the V-n set down to 3 and eased the panel-method
trim tolerances, but the commandlet HARD-CODED 5 cases (Case 1-4 + Cruise) and `extra_design.json` was overriding his
vn/tolerances. Matt: "Make both". BOTH fixes:
- `AerotelicRangeEvalCommandlet`: case-building now reads the project `load_cases.aero` when non-empty (dynamic bodies
  via an AirframeBodies lambda, per-case control fallback, IsCruise detection on anchor.speed=="VC"/name=="Cruise",
  FirstNonCruise for the modes) and only falls back to the built-in Case 1-4 + Cruise when the project has none.
- A fresh `Projects/my_drone_extra.json` was written WITHOUT the vn/tolerances blocks (boom/cowling skins + trim_start
  only), so the project's own eased cases survive.
- `my_drone.yaml` v_c_k_max 2 -> 1.9 (the save guard refuses k_max == V_D ratio == 2). Matt approved via "relaunch now".

Slow-run diagnosis (Matt: "This is going far too slowly"): the inner TACS thickness sizing (~4 min) dominated every
eval and SLSQP was burning its 12-iteration cap for a <0.5% mass change. Matt: "Restart with --no-sizing". Relaunched
geometry-only: ~70-80 s an eval (UE panel+trim only, sizing skipped). With --no-sizing, f1/worst_KS are nan and rows
read feasible=False at penalty 0 (the structural constraints are simply not evaluated) -- expected, not a fault.

### 2026-12-04 (cont.) IN-APP optimisation launcher (Matt: "Build it")

Matt: "Is it possible to launch the optimization process from the application... menus for all of the command-line
switches." BUILT. The Optimization dialog (Model > Optimization) gained a "Run the optimiser" group under the variable
picker:
- Subsystem run-state (`AerotelicDocumentSubsystem`): `StartOptimization` (FPlatformProcess::CreateProc, detached +
  really-hidden, stores the FProcHandle + out dir), `IsOptimizationRunning` (IsProcRunning; tidies the handle when the
  run ends), `StopOptimization` (TerminateProc KillTree + CloseProc), `OptimizationOutDir`. One run owned by the
  document, not the dialog.
- Dialog Run group: output-folder / groups-file / extra-design rows with Browse buttons (DesktopPlatform dialogs);
  numeric fields for max-evals, budget-hours, passes, sizing-max-iter (SAerotelicNumericEntry); a "No sizing" checkbox;
  Run / Stop buttons; a status line; and a live SAerotelicLinePlot convergence chart (best-so-far line + feasible/
  penalised markers) refreshed every 1.5 s by an FTSTicker that parses `<out>/history.csv` by column name. Launch builds
  `cmd /c "<WingDesigner python> -u range_opt.py --project ... --config <project>_optimization.json [--extra-design ...]
  --max-evals ... --no-sizing > driver_log.txt 2>&1"`. Closing the dialog stops the ticker but LEAVES the run going;
  re-opening reconnects (RefreshPlot + StartTicking if IsOptimizationRunning). Window grown to 980x1040.
- Build gotcha + FIX: the new DesktopPlatform/HAL includes drag in <windows.h>, whose `GetEnvironmentVariable` macro
  rewrote `FPlatformMisc::GetEnvironmentVariable` -> `...VariableW` (C2039 on all four uses). `#undef GetEnvironmentVariable`
  after the includes. Second build: Result: Succeeded (DLL linked 17:30). refresh_snapshot.bat -> snapshot has the new
  DLL. To use it: run_aerotelic_snapshot.bat, Model > Optimization, fill the Run group, Run. GUI drive not hand-tested
  (needs Matt live); the subsystem launch path and the history.csv parser are the same ones the standalone run uses.
- To build, I had to pause the live run (its per-eval UnrealEditor-Cmd holds the module DLL mapped -> link sharing
  violation). range_opt caches every eval in `<out>/evaluations.json` keyed on the design vector (evaluate() calls
  find(x) before spawning UE), so I tree-killed the driver (was eval 36, best J 0.7608 = range x1.314), built, refreshed,
  and relaunched with the SAME --out. It re-drove the simplex through all 35 cached evals in seconds and resumed live at
  eval 36 -- nothing lost but the one in-flight eval. New driver PID 57972; stdout -> driver_log_resume.txt.
  RUN FINISHED (later): 124 evals, best J 0.6968 (eval 118) = range x1.435, span pushed to its 2.0 m semi-span cap;
  report.md + 5 figures in my_drone_opt.

### 2026-12-04 (cont.) OPTIMIZATION DIALOG -> 4 TABS + a Constraints tab with tail volume coefficients (Matt)

Matt: make the Optimization page tabs -- (1) design variables, (2) optimization process, (3) help, (4) a NEW Constraints
tab to pick predefined functions bounded by user thresholds, starting with the HORIZONTAL and VERTICAL tail volume
coefficients. Grounded with a 5-agent read-only workflow (dialog idiom, commandlet geometry/mass, driver penalty
mechanism, geometry APIs, aircraft-design literature) before writing code; confirmed the two real forks with Matt (he
chose CG-based coefficient only; threshold UI left to me -> category presets + editable fields). Regression green
(386/3 known-TACS, 47/0, 42/0); both verification evals pass.

DECISIONS (literature-grounded, Raymer/Nicolai/Roskam/Etkin): follow Matt's CG-based moment arm (the Etkin/Roskam
stability convention), arm = x_tail - x_cg, x_tail = the quarter-chord of the tail MAC (its aerodynamic centre).
    V_H = (x_HT - x_cg) * S_HT / (mac_wing * S_wing)     (horizontal, MAC-normalised)
    V_V = (x_VT - x_cg) * S_VT / (b_wing  * S_wing)       (vertical, SPAN-normalised -- confirmed across all refs)
A single centreline fin's area is halved (PlanformArea() always doubles; a fin has no mirror image), keyed on the
span-axis orientation so it generalises. Tails resolved by name (Wing/HT/VT) with a span-axis geometric fallback.
Evaluated at the one nominal airframe CG. The CG-based value reads a few % below Raymer's wing-AC-arm tables (noted in
the tab Help).

BUILT (core + commandlet + driver + dialog):
- core: aerotelic::ComputeMacGeometry(Planform) (wing_model.hpp/.cpp) -- MAC = integral c^2 / integral c over eta plus
  the chord-weighted mean quarter-chord point, model-local; works for trap/double-trap/NURBS via the base virtuals.
  aerotelic_core.lib rebuilt (the UE module links it, not compiles it).
- commandlet (AerotelicRangeEvalCommandlet.cpp): FSurfaceGeom helper (area with the vertical halving, MAC, span, placed
  quarter-chord x in project units), resolve Wing/HT/VT, x_cg from MassAndCentre, a new result.json "tail_volumes"
  object (v_h, v_t + every raw SI term), and wing_mac_si on the airframe block.
- range_opt.py: CONSTRAINT_FUNCTIONS registry (ht_volume/vt_volume read tail_volumes), resolve_constraints(config)
  reading a sibling "constraints":[{function,min,max}] array, Evaluator.constraints, a soft penalty in measure()
  (normalised by band width, ~5 weight, baked into m["penalty"] so the feasible-best gate excludes violators), a
  history.csv column per function, a report Constraints table, and a 6th figure with band lines. Changed set = soft note
  on resume (no cache invalidation).
- OptimizationDialog.cpp: reused SAerotelicTabStrip (like MaterialLibraryDialog) -> 4 tabs; the Constraints tab lists
  the functions (enable + min/max), a row of Raymer-Table-6.4 class buttons that fill both bands at the class value
  +-20%, and Help; persists the "constraints" array in the same <project>_optimization.json. GUI not hand-driven.

VERIFIED end-to-end on my_drone (two headless baseline evals): commandlet emits V_H 1.621, V_V 0.0835 (hand-checked:
arm 1.709 m, S_HT 0.182, mac 0.254, S_wing 0.753 -> 1.62; VT arm 1.590, S_VT 0.119 halved, b 3.0 -> 0.0835). my_drone's
V_H is high because the tail arm (1.7 m) dwarfs the wing MAC (0.25 m) -- real geometry, not a bug. Wide bands -> penalty
0, in band; a tight [0.3,0.8] -> penalty EXACTLY 8.214 (= 5*(1.6214-0.8)/0.5), J 9.214, range ratio suppressed, note
recorded. NOT done: VT/HT summation for twin-fin / V-tail (single named surface); a canard reads a negative arm. GOTCHA:
cmake not on PATH -- use "...\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe".

### 2026-12-04 (cont.) BUG: Design-variables tree showed bare "[0]" leaf labels (Matt)

Matt: the Design Variables tab shows a "[0]" label where he expects the wing's variables. DEBUGGED with a standalone
yaml-cpp probe (compiled against core/third_party/yaml-cpp with /MD + legacy_stdio_definitions.lib, run on
my_drone.yaml): BuildNode's ENTITY-level name detection is correct (renders Wing/Fuselage/VT/HT by name, path
entities[name=Wing]). The "[0]" was the SEQUENCE-INDEX LEAF labels -- a wing's first addable variables are the placement
translation components and the NURBS pole coordinates, which displayed as bare "[0]"/"[1]" with no context. FIX
(OptimizationDialog.cpp BuildNode, one line): an unnamed sequence element's DISPLAY now carries the parent key --
Disp = Segment + "[i]" -- so a leaf reads "translation[0]" / "rotation_axis[1]" / "poles[1][1]" (the Path/Sel is
unchanged; named entities still show just their name). Probe confirmed the new labels before the rebuild. Editor built
green (UE-only change, core untouched), snapshot refreshed. (Side find, not fixed: the commandlet's end-of-eval
SaveProjectToPath(design.yaml) logs "could not be saved" headlessly -- a separate minor issue; the GUI save works.)

### 2026-12-04 (cont.) THE ACTUAL bug: the tree rooted at the raw-YAML "entities" wrapper, not the entities (Matt)

Matt clarified: he wants the Design Variables tree to match the SCENE GRAPH (and the YAML's intent) -- the first row
should be "Wing", not an "entities" wrapper. My earlier leaf-label fix was real but orthogonal. ROOT CAUSE: BuildTree
set Roots = project-node's children, so the top-level rows were the raw YAML keys (entities, load_cases). FIX
(OptimizationDialog.cpp BuildTree): promote the "entities" (and "booleans") node's children to the top level, so the
roots are the entities themselves -- Wing, Fuselage, VT, HT, ... in Doc->GetEntities() order, identical to the scene
graph (AerotelicSceneTree builds its top-level Items the same way) -- with every other top-level section (load_cases)
kept as its own group below. Auto-expand the first entity (the wing) only. Editor built green, snapshot refreshed.
NOTE for Matt: close + relaunch the snapshot app to load the new DLL.

### 2026-12-04 (cont.) THE REAL ROOT CAUSE: YamlPathGet mutated RootYaml (yaml-cpp operator= alias trap)

After the promotion, Matt saw "project[0]" at the top (not Wing). Static reasoning hit a contradiction (LoadProjectTree
gates on IsMap, yet "project[0]" requires a sequence root), so I captured the EXACT YAML the dialog parses: instrumented
LoadProjectTree to persist it to Saved/ + log the root shape. (Finding along the way: the snapshot's Projects/ is a
READ-ONLY robocopy, so writing a debug file there failed -- the same reason the commandlet's end-of-eval
SaveProjectToPath(design.yaml) fails headlessly.) The log said RootYaml was a MAP with the right keys, but BuildTree's
first root was 'project[0]'. A standalone yaml-cpp probe on the captured file rendered Wing correctly -- UNLESS it first
replayed Load()'s path navigation. ROOT CAUSE: FDialog::YamlPathGet did `YAML::Node Node = Root; ... Node = child;`.
yaml-cpp's Node is a shared handle and operator= assigns CONTENT THROUGH THE ALIAS, so `Node = child` overwrote Root
itself -- the first config-path lookup in Load() turned the project MAP into the entities SEQUENCE. BuildTree (which runs
after Load) then walked the corrupted root as a sequence -> element 0 became "project[0]". It also meant every selected
variable after the first read its "current" as 0 (the corrupted root failed the rest of the lookups). FIX: rebind the
cursor with Node.reset(child) instead of operator=, and index a CONST node so the non-mutating operator[] is used.
Confirmed with the probe (replaying all 10 config paths now leaves the root a map, entities[0]=Wing, no crash). Debug
instrumentation stripped; LoadProjectTree restored to the UserTempDir temp. One build gotcha: a local `Cur` shadowed the
tokenizer's `FString Cur` -> C4456 is an error under UE warnings-as-errors; renamed to CNode. Editor built green,
snapshot DLL refreshed (22:00). The earlier "[0]"->"translation[0]" leaf-label fix and the entities-promotion are both
still in and correct; THIS was the bug behind all three of Matt's reports.

### 2026-12-04 (cont.) Ran the optimization headless on Matt's dialog config

Matt set up the dialog (saved to Projects/my_drone_optimization.json): 14 path variables (Wing translation x/z,
semi_span, le/te-curve poles, 3 twist poles, 2 dihedral poles, Fuselage length) + 2 constraints (HT volume [0.72,1.08],
VT volume [0.064,0.096], = the Twin-turboprop preset +-20%). FIX FIRST: the two dihedral poles had min=max=-10 (would
SystemExit on max<=min, and -10 is extreme vs the ~0 baseline). Asked Matt -> he chose vary +-10, so I set max=10 on
both. Validated the config headlessly (range_opt.resolve_variables/resolve_constraints: all 14 baselines readable,
bounds valid, 2 constraints parsed) before committing. Launched: --out Projects/my_drone_opt2 (FRESH -- 14 vars +
constraints are cache-incompatible with the old 10-var my_drone_opt), --groups aerotelic_opt\range\groups.json,
--config my_drone_optimization.json, --extra-design my_drone_extra.json, --no-sizing, --max-evals 250 --budget-hours 12.
Driver PID 27464; stdout my_drone_opt2\driver_log.txt. Eval 1 (baseline) running, UE child spawned, no errors. ~80-100s
an eval (--no-sizing) -> ~6-7 h for 250. Monitor: my_drone_opt2\history.csv + report.md at the end, or point the Run
tab's output folder at my_drone_opt2 to see the convergence plot (the in-app plot reads history.csv even for a
CLI-started run, though Stop only controls app-started runs).

### 2026-12-05 Optimization-dialog live plots: watch fix + merged chart + axis limits + 1/3 heights

Three asks over two turns. (1) WATCH DIDN'T UPDATE: the live-plot ticker was gated on IsOptimizationRunning() (true only
for app-started runs) and changing the output folder didn't refresh. FIX: tick whenever the dialog is open; RefreshPlot
re-reads <out>/history.csv (skips when row count unchanged); output-folder commit/Browse + a new Refresh button force a
re-read. RefreshPlot now parses ALL columns (variables are full-path columns, constraints are ht_volume/vt_volume).
(2) MERGED CHART: the separate design-variable and constraint plots are now ONE chart with ONE dropdown over a merged
list (14 variables + the constraint functions). The picked item's id IS the history.csv column; bounds come from Sel (a
variable's min/max) or ConstraintRows (a constraint's band), drawn as dashed lines. ShortLabel/DisplayFor for the labels.
(3) AXIS LIMITS on every chart: added SAerotelicLinePlot::SetForcedRanges(TOptional x/y min/max) -- OnPaint overrides the
auto-fit X0/X1 (before XStep) and the left-axis Y0/Y1 (in the single-axis branch). Each chart has an axis row: x[min][max]
y[min][max] + Auto (blank = auto); FDialog::ApplyAxis pushes the stored strings. (4) HEIGHTS: objective chart = 1/3 of
the window (HeightOverride Size.Y/3); series chart >= 1/3 (MinDesiredHeight + FillHeight). Window grown to 1000x1180 so
both thirds + the controls fit; Run tab restructured (controls MakeGroup AutoHeight, then the two charts) so FillHeight
propagates (no outer group wrapping the plots). Built green (LinePlot + OptimizationDialog); snapshot refreshed (14:03).
Edit note: spliced the Run-tab block by line number via PowerShell (nested-Slate indentation made string edits fragile).
GUI not hand-driven -- Matt to confirm the layout/limits live.

### 2026-12-05 (cont.) "all penalised" diagnosis + merged chart / structural series / click-inspect

Matt: in my_drone_opt2 ALL points show "penalised", none feasible, though the constraints/variables look in-bounds --
assumed structural violation. DIAGNOSED from history.csv (254 evals): it's the --no-sizing run -- every row has f1=nan,
worst_ks=nan (structural constraints NEVER evaluated), and the "feasible" flag IS the structural-sizing flag, so it's
False for all 254. My chart only greened feasible==True AND penalty==0, so nothing could be green. In fact 143/254 evals
have penalty==0 (both tail volumes in band, all cases trimmed; 198 have V_H in band, 190 V_V) -- genuinely
constraint-satisfying, just not sized. So NOT a structural violation; the colouring was misleading. BUILT (editor green,
snapshot 15:52): (a) COLOURING now 3-way -- penalised (amber), feasible-sized (green), and "in bounds (not sized)"
(teal); status line says "N in bounds (no sizing: structural constraints not evaluated)" when nothing was sized.
(b) STRUCTURAL SERIES: worst_ks (limit 1) and f1 (limit f_min) added to the merged Series picker, with their limit lines
(they populate only on a sizing run). (c) CLICK-INSPECT: SAerotelicLinePlot gained an OnClicked delegate + OnMouseButtonDown
(maps the click x back to an eval via the last paint's x-mapping, stored mutable); clicking either chart fills an
InspectText line under the controls with that eval's J/penalty/feasible/mass/L-over-D/f1/worst_ks/V_H/V_V and the "why"
(the history.csv notes). Deferred the heavy 3D stress/strain field view. Matt chose "decide after the UI work" on whether
to re-run WITH sizing -- that's the next decision, now that the structural columns/inspector exist to view it.

### 2026-12-05 END OF DAY -- resume here tomorrow

STATE: all code built green and the snapshot is current (both UnrealEditor-AerotelicUE.dll at 2026-12-05 15:52). Nothing
is running (no optimizer, no UE). No pending build/test. Regression last green at 386/3 (known TACS) / 47/0 / 42/0.

WHERE WE LANDED (Model > Optimization, 4 tabs):
- Design variables tab: entities at top (Wing, Fuselage, VT, HT, ... like the scene graph), readable leaf labels
  (translation[0], poles[1][1]); the yaml-cpp operator= alias bug in YamlPathGet is fixed (uses reset()).
- Constraints tab: HT/VT tail-volume coefficients with min/max bands + Raymer-category preset buttons.
- Optimization process tab: live plots that poll <output folder>/history.csv while open (+ Refresh button). TWO charts:
  the Objective (1/3 window height, 3-way coloured: feasible-sized green / in-bounds-not-sized teal / penalised amber),
  and ONE merged "Series" chart (>= 1/3, fills) with a dropdown over ALL 14 design variables + the constraint functions
  + the structural constraints worst_ks (<=1) and f1 (>=f_min), each drawn vs its bound/band. Per-chart axis-limit rows
  (x/y min/max + Auto). Click any point -> InspectText line shows that eval's J/penalty/feasible/mass/L-over-D/f1/
  worst_ks/V_H/V_V + the "why" (history.csv notes). Window is 1000x1180.

THE RESULT WE WERE LOOKING AT: Projects/my_drone_opt2 = a FINISHED 254-eval run, --no-sizing, 14 path variables +
HT volume [0.72,1.08] / VT volume [0.064,0.096]. 143/254 evals are in-bounds (penalty 0); NONE are "feasible" because
--no-sizing means f1/worst_ks are nan and the feasible flag (= structural sizing flag) is never set. That was the whole
"all penalised" confusion -- not a structural violation, just un-sized.

NEXT (Matt deferred this to today): decide whether to RE-RUN WITH SIZING so the structural constraints become real. If
yes, launch (WingDesigner python) from ue\tools with a FRESH --out (e.g. my_drone_opt3):
  range_opt.py --project ...\Projects\my_drone.yaml --out ...\Projects\my_drone_opt3
  --groups ...\aerotelic_opt\range\groups.json --config ...\Projects\my_drone_optimization.json
  --extra-design ...\Projects\my_drone_extra.json --max-evals <N> --budget-hours <H>   (DROP --no-sizing)
  ~4 min/eval, so pick a modest N. Then watch it in the Optimization-process tab (set the output folder to my_drone_opt3);
  the worst_ks/f1 series, the green "feasible" points, and the inspector become meaningful.
WORKFLOW REMINDER: run the app via run_aerotelic_snapshot.bat (so a rebuild can happen while it stays open); to deploy a
new build, close it, refresh_snapshot.bat, relaunch. Deferred polish: 3D stress/strain field view on click (heavy --
needs per-eval FEA kept + a field viewer).

## 2026-12-02 -- parametric V-n diagram (Matt's design discussion, then "Go")

After a design discussion (no code until "Go"), Matt settled the parametric V-n: V_A solved from CL_max/n_max and the
weight+area; V_C = k x V_A with k free in a user band [k_min, k_max] (which bounds the cruise CL = CL_max/(k^2 n_max));
V_D and V_ne are multiples of V_A; the reference area is the LARGEST wing's planform; CL_max/CL_min stay user inputs;
k_min/k_max are user inputs in the Load Cases dialog. And: the cruise (V_C, n=1) is both the aero operating point for
range AND a required FEA constraint. His earlier process rules (V-n follows weight, |C_m|<0.05 trim, f1>6 Hz) stand.

BUILT + COMMITTED e26d554 (core tested green; UE + dialog COMPILE clean -- see the blocker):
- core load_cases.hpp/.cpp: VnDiagramSpec gains speeds_from_va, v_d_ratio, v_ne_ratio, v_c_k + band, CruiseLiftCoefficient;
  AeroLoadCaseSpec gains VnAnchor (speed ref VA/VAN/VC/VD/VNE + load ref n_max/n_min/one/value); ResolveVnSpeeds and
  ResolveAeroCase place a case on the moving envelope; LoadCasesProblem validates ratios + ordering (k_max<=v_d_ratio).
- project_yaml.cpp: the new fields encode/decode, written only when speeds_from_va (old files untouched; a file without
  the keys reads parametric off). project_yaml_check: resolver, clamp, weight-following, round-trip -- all pass (the
  later 0xC0000409 is the KNOWN pre-existing dangling-attachment crash, unrelated).
- AerotelicRangeEvalCommandlet: largest-wing reference area; the four corners anchored to V_A/V_D + a cruise at V_C;
  the cruise ratio k is the design variable ("cruise":{"k":...}); the cruise now runs through TACS too (the required
  constraint). range_opt.py: v_cruise -> v_c_k in [0.75,1.30]; the cruise job joins the sizing set; extra_design.vn
  carries cl_max/cl_min/n/ratios/band.
- LoadCasesDialog: a "Parametric speeds (multiples of V_A)" group (speeds_from_va toggle + V_D/V_ne ratios + cruise
  k_min/k_max/k). The VnPlot DRAWING of V_D/V_C/band is the one piece left (did not edit Slate paint code blind).

BLOCKER (why not deployed/tested in the app): Matt's live -game session (UnrealEditor.exe pid 21056, since 19:42,
window "Panel Method") holds UnrealEditor-AerotelicUE.dll, so the link fails LNK1104 -- COMPILATION succeeds, only the
DLL replacement is blocked. I did NOT touch his process. To finish: he closes that session, then build_editor.bat ->
run_tests.bat (DocumentTest/RealProject/Licence) -> refresh_snapshot.bat, then re-run the optimisation (run1 is
resumable but its design schema changed from v_cruise to v_c_k, so a fresh --out is cleaner).

Consequence of the main-wing reference area: V_A rises (smaller area) to ~51 m/s on my_drone (V_S ~25 m/s, n_max 4),
so the cruise band lands fast/low-CL; the optimiser will push k toward k_min. If a lower-CL cruise is unwanted, widen
k_min down or lower n_max. The cruise CL is CL_max/(k^2 n_max), independent of planform.

### 2026-12-02 (later) -- finished the build + verified + parallelised the sizing

- Matt killed his app; built_editor (link ok), run_tests green (DocumentTest 386/3 known TACS, RealProject 47/0,
  Licence 42/0), refresh_snapshot done.
- END-TO-END verify of the parametric V-n (one eval, k=0.8): V_A 54.0, V_D 81.0, V_ne 72.9, V_C 43.2, cruise CL 0.469
  (= 1.2/(0.8^2 x 4)), wing S 0.753. ALL FIVE cases trimmed and solved on TACS, cruise included (n at cg 0.983,
  balanced). KEY WIN: with the main-wing reference area, Case 1 now trims cleanly at alpha 12.1 / elevator -2.3
  (-0.15% lift) instead of the old alpha-22 / elevator-44 edge-of-method case. result.json + design.yaml carry the
  parametric envelope + anchors.
- PARALLELISED the sizing (commit dae9283, my #1 speed recommendation): tacs_range_sizing.py runs each evaluation's
  jobs in a spawn ProcessPoolExecutor (reused across evals), cruise job included. BLAS is multithreaded per job, so
  each worker's OMP/OPENBLAS/MKL threads are capped to cores/N (else 5 jobs oversubscribe 28 cores and DON'T speed up
  -- measured 43 s both serial-ish and uncapped-parallel). With the cap: ~43 s -> ~17 s per sizing evaluation (~2.5x),
  bounded by the modal job; results identical. --workers caps the pool, --workers 1 = serial; result path now absolute
  so workers don't collide. The UE commandlet's own 5 FEA solves are still serial (harder: game-thread + trims gate
  them) -- a separate opportunity.
- Ready for a fresh optimisation run (new --out; schema is v_c_k now). extra_design.vn carries cl_max/cl_min/n/ratios/
  band; design_vn_baseline.json is the parametric baseline. VnPlot drawing of V_D/V_C/band still the one open UI piece.

## 2026-12-02 (later still) -- V-n in equivalent airspeed; air density removed (commit bfbaed4)

Matt: the V-n diagram should be in EQUIVALENT AIRSPEED, so density variation is eliminated -- remove the air-density
input and use standard sea level. DONE: VnDiagramSpec::density and AeroLoadCaseSpec::density REMOVED; one constant
aerotelic::kSeaLevelDensity = 1.225 (load_cases.hpp) feeds the stall lines, V_A/parametric speeds, every trim, the load
mapping, the plot and both commandlets. A case at EAS carries 1/2 rho0 V_EAS^2 -- the sea-level dynamic pressure the
structure feels -- so the loads are unchanged. Removed BOTH density inputs in the Load Cases dialog (the envelope row
and the per-case table column); the speed column is now labelled EAS. project_yaml stopped writing density and ignores
an old file's keys (back-compat). project_yaml_check adjusted; all suites green (386/3 known TACS, 47, 42); a baseline
eval trims all five cases at the SAME speeds as before (old default density was already 1.225, so no numerical change).
Build + snapshot refreshed. Also parallelised the sizing earlier this session (commit dae9283, ~43->17 s/eval with the
BLAS thread cap). STILL ready for a fresh run; VnPlot V_D/V_C/band drawing remains the one open UI nicety.

## 2026-12-03 -- V-n dialog rework (Matt's 3 asks) + optimisation relaunched

Matt reported the V-n dialog hung on input; I could NOT reproduce it on the current build (drove the snapshot live:
envelope edits, case edits, parametric toggle, plot-add all responsive). Likely a stale pre-build binary. He then gave
3 asks + a design confirm (AskUserQuestion: "corners anchored, custom fixed"; I defaulted spin-scope = V-n only and
cruise stays the band). BUILT + COMMITTED d130842 (all suites green 386/3 known TACS, 47, 42; verified live):
1. PLAIN numeric fields in the V-n tab (no spinner): SEditableTextBox, type + Enter. Replaced VnSpin and the table Num.
   (Structural tab keeps SAerotelicNumericEntry -- out of scope.)
2. V_D and V_ne each defined ONE WAY: a dropdown Hardcoded (m/s EAS) | Parametric (x V_A) + one value. Core redesign:
   VnSpeedDef {bool parametric; double value} replaces speeds_from_va / v_d_ratio / v_ne_ratio; VnDiagramSpec::v_d,
   v_ne are now VnSpeedDef. project_yaml writes v_d/v_ne as {mode,value}; a bare scalar v_ne (old file) reads as
   hardcoded. ResolveVnSpeeds + LoadCasesProblem updated; project_yaml_check green.
3. Case speeds FOLLOW the envelope: a per-row Speed dropdown (Custom | V_A | V_D | V_ne | Cruise | Negative stall);
   anchored -> velocity resolved read-only and re-resolved on every envelope change (ResolveAnchoredSpeeds in the
   dialog); Custom -> editable. Add buttons make anchored cases (V_A, V_C). VERIFIED LIVE: anchoring Case 1 to V_A and
   raising CL_max moved its velocity 38.65 -> 35.16. BONUS: VnPlot now draws V_D, V_C and the cruise band (the open UI
   piece -- done).

OPTIMISATION RELAUNCHED 00:05 on the new model: pid in ue\Projects\range_opt\driver_pid.txt, --out =
ue\Projects\range_opt (Matt: intermediate solutions go in the Projects directory), 80 evals / 11 h, cruise variable
v_c_k in [0.75,1.3]. Baseline verified: V_A 54.0, V_D 81.0, V_ne 72.9, V_C 54.0, cruise CL 0.30, Cases 1-3 trim clean.
AEROTELIC_TACS_PYTHON pinned (WSL probe flake). Config (groups.json, extra_design.json) in devel_1\aerotelic_opt\range.

### Mid-run fixes

- A WSL flake: the TACS interpreter probe (`FindTacsInterpreter`'s `wsl -e sh -c "for p in ..."`) hung for one
  evaluation -- two wsl.exe children alive 7 min while WSL itself was idle. Cured by pinning
  `AEROTELIC_TACS_PYTHON=wsl::/home/mcmu/micromamba/envs/tacs/bin/python` in the driver's environment (the UE children
  inherit it and skip the probe loop). Dropped the poisoned evaluation; evals 1-9 stayed cached and the simplex
  re-drove through them instantly. `--ue-timeout` lowered to 1500 s so a future hang is caught, not waited on for an hour.
- The trim penalty was too heavy: a load case that trims to within a per cent of its lift but leaves |C_m| a few
  thousandths over 0.05 is a slightly wrong load (inertia relief absorbs the residual moment), not a design failure.
  Softened from 2.0 to 1.0 on the lift miss and 0.5 on the C_m excess, and cached measures are re-scored on resume.

### Result (run1, through ~33 evaluations; the simplex plateaued at span +13% / cruise 32 m/s)

The driver's baseline reference is my_drone with its structure ALREADY SIZED (so the figures below isolate the
outer-mould-line gain). Structural sizing alone already took the baseline from 41.16 kg (17.15 kg of 1 mm structure) to
34.60 kg; the OML optimisation then took the sized design further.

BEST = eval 28, J 0.8853, range x1.1295 over the sized baseline (x1.34 over the as-drawn my_drone, combining the
sizing and the OML):
- span scale 1.127 (span 3.0 -> 3.38 m), chord root x0.996, chord tip x0.973 (more taper -> more elliptic), mid twist
  +0.93 deg, tip twist -0.36 deg, HT chord x1.070, cruise 31.9 m/s.
- mass 34.60 -> 34.19 kg; cruise L/D 23.04 -> 25.73 (Trefftz induced + flat-plate friction); first mode 8.65 -> 8.89 Hz
  (> 6 Hz); worst failure index 1.000 (sizing binds it); all four V-n cases trimmed or within ~1% lift with the
  warm starts, |C_m| < 0.05.
- sized thicknesses (mm): wing skin 0.40, wing spars 0.60, wing ribs 0.30, HT skin 0.40, HT internals 0.30, VT skin
  2.41 (relieves the fuselage skin at the T-tail junction, the active stress), VT internals 0.30, fuselage skin 1.00,
  fuselage internals 0.30, boom skin 0.40, boom internals 0.30, cowling skin 0.40.

The optimiser pushes span up for induced drag and the structure down to its floors, held back by (a) the first-mode
floor (f1 ~8.5-8.9 Hz, not yet binding at 6 Hz -- the airframe is stiffer than the floor), (b) the fuselage-skin stress
at the T-tail, and (c) Case 1's trimmability: beyond span ~1.15 the n = 4 corner at V_A wants alpha > 22 deg / elevator
> 44 deg and the panel method (no stall, flap degrades past 40 deg) will not trim it, so those designs are penalised
and the simplex steers back. The run continues toward its budget (resumable; report.md and best/design.yaml written at
the end). Honest caveat: the V-n CL_max 1.2 is referred to S_ref including the fin (1.34 m^2), which is what puts Case 1
at the method's edge; a CL_max on the wing alone, or a wing-area reference, would ease it -- Matt's call.

---

## 2026-12-05 -- git housekeeping: the 2026-12-03/04 work committed

Matt: a large number of files were sitting uncommitted; "can you do the git commit?"

What was uncommitted: the implementation of the 2026-12-03 proposals (surface anchors in the Transform dialog,
Model > Optimization dialog + `<project>_optimization.json` sidecar, YAML-path design variables, tail-volume
constraint functions V_H / V_V, connected-component gate, run figures, LinePlot click + forced ranges), plus
~5.3 GB of untracked run output and a stray nested copy of the repository at `ue/devel_1/` (its own `.git`).

Done, two commits:
- `3aff7b5` -- the source work above, `my_drone.yaml` re-saved with the wing anchored on the fuselage, and the two
  range-run sidecars (`my_drone_extra.json`, `my_drone_optimization.json`). 21 files.
- `afe1538` -- this log (now versioned; it had said "untracked on purpose"), the project variants `my_drone_5`,
  `my_drone_elliptic`, `strength_test`, the Case 1 sizing results, and `.gitignore` additions: the optimisation run
  directories (`my_drone_opt`, `my_drone_opt2`, `range_opt`), the root `build/`, `ue/devel_1/`, and slicer output
  (`*.stl`, `*.ctp`, `*.ctb`).

Decisions I made without asking (reversible, all in `.gitignore`): run output and the slicer binaries are ignored
rather than committed; the stray `ue/devel_1/` copy is ignored, NOT deleted -- Matt should decide whether it goes.
Not done: no build or test run before committing (the working copy was committed as found).

## 2026-12-07 -- ONE optimisation YAML per process (Matt's decisions, then built)

Matt back after Sunday. He asked (in order): the last 10 minutes before the 12-05 git commit (pulled from the
session transcripts), the END-OF-DAY resume note verbatim, which eval my_drone_opt2/best points to (eval_190, J 0.8723,
VT volume on its 0.064 floor; the panel-pressure L/D column in report.md is junk), where the variables + bounds live
(the JSON sidecar -- live, overwritten since opt2; a run folder did NOT keep its bounds), and WHY his Run in the
Optimization dialog did nothing: the Run section's default groups path ue\Projects\groups.json does not exist (the real
one was devel_1\aerotelic_opt\range\groups.json) and every Launch refusal only reached the small status line, not the
log. The default output folder my_drone_opt also held a 7-variable run, which the driver would have refused to resume.

DESIGN DISCUSSION (no code until his "get started"):
- Groups file = the sizing's thickness groups (regex on TACS component labels, kind, bounds, apply map); extra file =
  boom/cowling skins "like Wing/Main" (a PROJECT defect, the four bodies had no material) + trim warm starts (run state).
- Matt: one set of design variables; structural widths in the inner loop, the rest in the outer. Me: agreed, and the
  loop is NOT a user choice -- the adjoint sizing only has thickness sensitivities, a thickness left to the simplex is
  overwritten by the sizing in the same evaluation. Routing by path leaf; the user supplies only the GROUP and bounds.
- Merge the extra file: its contents are not design input -> delete (fix the project; warm starts live in state.json).
- load_cases section = WHICH of the project's cases run (by name), which is the cruise, which carries the modes.
- YAML not JSON ("we have a history with YAML"); STANDALONE file (not a section of my_drone.yaml) so several
  optimisation processes can sit beside one project without touching it. "Sidecar" explained (companion file).

BUILT (all green):
- core: optimization_spec.hpp/.cpp -- OptimizationSpec (variables path/min/max/active/group; constraint functions;
  ks_limit, f_min_hz, optional cm_tolerance; cases/cruise/modes; run output/max_evals/budget/passes/weight_tol/
  sizing/iters/ftol), IsThicknessPath (skin_thickness, or thickness under structure), OptimizationShortLabel,
  OptimizationProblem (validator), Write/ReadOptimizationYaml (Emitter, 12 digits), OptimizationResolvePath.
  optimization_spec_check: 79/79 (routing, labels, validator, text round trip, hand-written file, refusals).
- range_opt.py: `range_opt.py <file.yaml> [--out] [--max-evals] [--budget-hours] [--plan] [--baseline-only] [--x0]`;
  --project/--groups/--config/--extra-design and the numeric flags are GONE. load_optimization_yaml, is_thickness_path,
  component_pattern (path -> (kind, regex) over the TACS component strings), derive_groups (groups from the thickness
  variables; bounds = intersection; mixed kinds -> no kind gate), sized thicknesses written INTO the per-evaluation
  project copy by path (design.json carries no skins/wing_structures/frame_structures any more), aero cases filtered to
  the named ones, design "cases": {cruise, modes}, tolerances only when the file sets one, ks_limit passed to the
  sizing + used in the penalty, the file copied to <out>/optimization.yaml, state.json records optimization_file.
  Verified: --plan resolves all 52 paths of the migrated my_drone file; the derived patterns match 40/40 components of
  range_opt/eval_001/pass1/case1_job/job.json to exactly one group (same partition as groups.json).
- AerotelicRangeEvalCommandlet: design "cases".cruise/.modes name the cruise and the modes case (legacy inference kept).
- OptimizationDialog: file bar (Optimisation file: path, Open..., Save as..., New...; last file per project remembered
  in GGameUserSettingsIni), Description, variable rows with on/off + loop tag (simplex/sizing) + sizing-group box
  (thickness only), Constraints tab gains KS limit / f_min / optional C_m tolerance, NEW Load cases tab (tick the
  project's cases; cruise + modes combos), Run section lost Groups/Extra and saves its settings in the file; Launch
  validates via OptimizationProblem, refuses a folder whose state.json lists other variables, logs EVERY refusal
  (LogAerotelicOptimization) and prints it in the status; a driver that dies before eval 1 shows driver_log's last line.
  Command: python -u range_opt.py "<file>" --out "<out>" > driver_log.txt.
- my_drone.yaml: Aft Boom, Front Boom, Front Motor Cowling, Aft Motor Cowling got bodies: Main with the wing's
  Aluminium 2024-T3 at 1 mm (what the extra file injected per run). my_drone_optimization.json + my_drone_extra.json
  git rm'd; ue/Projects/my_drone_optimization.yaml = the migration (Matt's 19 simplex paths from today's sidecar + the
  12 groups' 33 thickness paths; constraints; cases Pull Up/Push Over/Cruise, cruise Cruise, modes Pull Up; output
  my_drone_opt3). .gitignore: /ue/Projects/my_drone_opt*/. README: a paragraph under the range optimisation.
- build_editor OK (29 s); run_tests 386/3 (known TACS) / 47/0 / 42/0; HEADLESS end-to-end --baseline-only with sizing
  off: 3 cases + cruise trimmed, W 42.187 kg, L/D 14.82, 108 s, optimization.yaml copied, design.json = cruise + cases.
- NOT done: refresh_snapshot (Matt's snapshot session is open, pid 22144) -> he must close it, refresh_snapshot.bat,
  run_aerotelic_snapshot.bat. The dialog was not hand-driven.

NOTES FOR MATT: his [0, 1] bounds on the wing/HT le_curve poles[0..1][1] clip the baseline (-0.0129, -0.0028, -0.0051
-> 0), which is why the baseline mass is 42.19 not 42.39 kg; widen the minimum to e.g. -0.1 if the baseline should
be reproduced. Thickness variables' bounds in the file are per path; a shared group takes the intersection.

### 2026-12-07 (evening) -- open items 4 + 6 done while Matt's run (my_drone_opt5) executes

Matt started a run from the dialog (my_drone_opt5, from the SNAPSHOT: range_opt.py, tools and UnrealEditor-Cmd all
under aerotelic_snapshot, so the working copy is free to edit/build; only refresh_snapshot.bat must wait). He asked
for the open-items list, then details of item 5 (mass model), then "do items 4 and 6", and mid-way: how to embed the
kind of diagnosis I did into the APP rather than rely on the development tool.

RUN DIAGNOSIS (reported to Matt, his call whether to stop): every evaluation infeasible on f1 (3.4-5.1 Hz vs the 6 Hz
floor). Cause: his file set sizing_max_iter 4 and 0.2 mm thickness floors; SLSQP stops at its iteration cap (status 9)
with nothing feasible and reports its last point -- skins/spars/ribs at 0.2 mm, structure 18.2 -> 10.5 kg, f1 7.1 ->
3.8 Hz. The UNSIZED baseline is already 7.1 Hz (1 Dec model: 14.2 Hz) -- the model changed (masses/geometry).
ITEM 5 DETAIL: point masses Misc 20 kg at x -0.076, 4 motors 1 kg at -0.33/+0.62; structure 18.2 kg at ~0.85 ->
cg 0.346, ~0.15 m AHEAD of the wing LE (0.494). None of the 3 load cases names a control surface, so the trim driver
balances LIFT ONLY (Converged() skips the moment with no control): cruise C_m -0.16, Pull Up -0.28 about the cg, the
0.05 tolerance never applied, FEA loads non-equilibrium (inertia relief absorbs the moment as pitch acceleration), no
trim drag in L/D, wing anchor.u a free variable with no stability penalty. Trimming -0.16 with V_H 0.945 would need
HT C_L ~ -1.4: not reachable; the cg must move aft first. Proposed: real mass items (Matt), HT Flap 1 as the cases'
control (Matt, project-side), a static-margin constraint function from two alpha solves (me, needs a UE build).

DIAGNOSTICS-IN-THE-APP (Matt's question; proposal, not built): (1) the driver evaluates named checks per evaluation
and per run and writes diagnostics.json (severity, evidence, remedy): sizing at its iteration cap; a group pinned at a
bound N evaluations running; unsized baseline within x% of the f1 floor; no feasible point after the first simplex +
the dominant penalty; a baseline clipped by its bounds; load cases without a control while a C_m tolerance is set; a
constraint on its band edge; not-buildable rate. (2) a Diagnostics group on the Optimization-process tab + the top
finding in the status line + per-evaluation findings in the inspector. (3) reference comparison of a new run's
baseline against a chosen earlier run (mass, f1, L/D, cg, trims) -- item 12. An LLM explainer over the same bundle is
possible but held back (network, key, cost, non-reproducible).

ITEM 4 DONE -- the adjoint's inertial-load term (structural_fea_tacs.py). FIRST ATTEMPT WRONG: psi^T (dM/dt) a with
`a` frozen (TACS addMatDVSensInnerProduct(1, MASS_MATRIX, psi, a)) made the FD check WORSE: KS Body 1 skin ratio
0.9908 -> 1.0351, cross terms 0 -> -93x. Reason: in free flight a = G - R q with R^T M R q = R^T (F_ext + M G), so an
added mass lowers the rigid-body acceleration and the inertial load stays balanced: dF/dt = [I - M R (R^T M R)^-1 R^T]
(dM/dt) a, i.e. psi~^T (dM/dt) a with psi~ = psi - R (R^T M R)^-1 R^T M psi (the adjoint's mass-weighted rigid-body
component removed). WITH THE PROJECTION every one of the 20 functions matches central FD to 4 digits on
aerotelic_opt\case1 dv 10 (ratios 0.9998-1.0001; before: cross terms reported ~0 vs FD 0.03-14.6). _assemble_mass_load
now returns (load, acc, {M, modes, m_rigid}); _inertial_gradient_terms does the projection; the adjoint log line
prints the largest term. The adjoints come from problem.adjointList after evalFunctionsSens (pyTACS keeps them).
Takes effect for the optimiser when the snapshot's tools/ is refreshed (after Matt's run).

ITEM 6 DONE -- mesh boolean degenerate contacts (core mesh_boolean.cpp): (a) a vertex shared by the two bodies used
to be a blanket early-out (meant for the rim of a welded wall) -> a point contact slipped through and the fuse died at
the closure check with no diagnosis. Now a pre-pass classifies each shared vertex: rim of a dropped wall, or on a shared
EDGE (mirrored halves meeting along the root polyline), or the surfaces CROSS there (some pair of triangles at the
vertex each straddles the other's plane -- the P-38 wing root vertex on a fuselage vertex) -> legitimate; otherwise
"two bodies touch at a point (...)" refused with the point. (b) coplanar pairs judged from either side and a new
CoplanarEdgeContact refusal ("two bodies touch along an edge in a common plane"); (c) header doc updated. The near-
degenerate-within-rounding case (G4) is still undiagnosed (surfaces as the closure error) -- noted in the header.
mesh_boolean_check: new case "point and edge contacts" (shared corner refused; abutting boxes refused; a hair apart
fuse as disjoint); 0 failures incl. mirror weld/overlap and the 9-body P-38 airframe. Two rule iterations were needed
(the shared-edge rule alone still refused the P-38 wing-root/fuselage vertex). Core checks need the OCCT bin on PATH.

build_editor pending at the time of writing (working copy; the snapshot refresh waits for opt5 to finish).

### 2026-12-07 (night) -- the diagnostic agent, layer 1 built (Python, local SQLite); Matt's direction on learning

Matt: not a rules list; a LANGUAGE MODEL hook, and beyond that a CENTRALISED model that learns from many users. My
feedback (recorded in memory item 12): three substrates -- weights (fine-tuning/RL: not viable at this scale, no
weight training on the Claude API), MEMORY (a shared episode library with verdicts + outcomes: the real mechanism),
PROCEDURES (briefing + tools distilled with human approval). The episode library is also the future training set.
Scope agreed: a Python CLI using Claude + a local DB first (C++ argued against: no official C++ SDK, but the packaged
app ships no Python -- if diagnosis is for app users, port to the UE module later; not core). API key: free to get,
pay-as-you-go, ~$1/diagnosis on Opus 5, separate from the Claude Code subscription; 30-day retention under the
commercial terms. Matt chose Python. Two decisions he owes: ANTHROPIC_API_KEY, and the read root (I propose ue\Projects).

BUILT (ue/tools, stdlib + PyYAML only; the SDK install is DEFERRED until opt6 finishes because the running driver
lazily imports matplotlib at the end and the SDK pulls in pydantic/httpx):
- diag_manifest.py -- run_manifest / eval_manifest / project_manifest / list_runs: the run's artefacts rendered as
  a ~20 kB labelled manifest with OBSERVATIONS (facts, not causes): best still the baseline; nothing feasible / only
  the baseline feasible; f1 floor missed in N of M; as-drawn vs sized mode margin; SLSQP status 9 in words; groups
  pinned on bounds; clipped baselines; lift-only trims (delta exactly 0) + large |C_m|; configuration REWRITTEN after
  start. Verified on opt5 (nothing feasible, cap 4) and opt6 (baseline feasible, every neighbour infeasible).
  Two defects found and fixed while testing: (1) the as-drawn mode must come from PASS 1's f1_baseline (pass 2 starts
  from pass 1's thinned structure; reading the last pass said 3.76 Hz for a 7.12 Hz airframe); (2) opt5's copied
  optimization.yaml says 12 iterations because Matt relaunched into the folder at 19:48 -- the driver re-copies on
  relaunch; the manifest now compares the copy's mtime with eval_001's creation and flags it.
- diag_store.py -- SQLite episode library (per-user %LOCALAPPDATA%\MS2 Aerodynamics\WingDesigner\diagnostics.sqlite,
  AEROTELIC_DIAG_DB overrides): episodes / verdicts (correct|partial|wrong) / outcomes (next run, remedy, before/after
  progress), FTS5 full-text search (present in this Python), structured SIGNATURE similarity (project, dominant
  penalties, active constraints, feasibility, cap hit, lift-only); describe() = bounded text for the agent. Tested:
  opt5 episode retrieved for opt6 at 0.76 with the right reasons.
- diag_tools.py -- the agent's READ-ONLY tools, sandboxed to a root (realpath containment; C:\Windows\win.ini
  refused): list_runs, run_summary, eval_detail, sizing_detail, project_summary, compare_runs, driver_log, read_text
  (12 kB cap), search_episodes, similar_episodes, episode; each answer names its source; a trace is kept.
- diag_briefing.md (versioned, hashed) -- pipeline, artefacts + conventions, what Matt already knows (do not explain
  back; thickness bounds are manufacturing floors, never to be tailored to the frequency floor), the verified failure
  patterns (under-iterated sizing, floor binding at the baseline, lift-only trims, clipped baselines, mass model,
  rewritten configuration, unbuildable), how to work (summary first, hypothesis, cite files, remedies as options,
  submit_report once).
- diagnose.py -- the agent: MANUAL tool loop (no beta dependency, full trace, bounded results, max 25 turns), Opus 5
  default with adaptive thinking + effort, the briefing as a cached system block, a strict-schema submit_report tool
  (findings: title/category/finding/inference/evidence/remedy/confidence + undetermined), cost from usage, report
  printed + written as <run>/diagnosis_<time>.md + stored as an episode; subcommands tools / verdict / outcome /
  episodes; --dry-run needs no SDK. Dry run and tools test green on opt6.
NOT DONE: pip install anthropic (after opt6), a live diagnosis (needs Matt's key), the evaluation set, a Diagnose
button in the dialog. Gotchas: PowerShell 5.1 re-encodes a piped stdout with a BOM (test inside one python process);
mesh_boolean_check needs the OCCT bin on PATH (0xC0000135 otherwise).

opt6 at 6 evaluations: baseline feasible (6.07 Hz, 37.7 kg), every neighbour infeasible on f1 -- the floor binds at
the baseline (as-drawn 7.12 Hz, 19% margin, spent by the sizing); best is still evaluation 1. Matt's rule stands: the
bounds are NOT to be tailored to the frequency floor; the structure or the floor is the question.

### 2026-12-07 (late) -- FIRST LIVE DIAGNOSIS (my_drone_opt6, episode 1)

Matt set ANTHROPIC_API_KEY at user scope (HKCU:\Environment; my tool shells inherit an older environment, so the
key is read from the registry per command). SDK installed in an isolated venv over WingDesigner
(devel_1\aerotelic_opt\diag_venv, anthropic 2.18.0) so the running optimisation's environment is untouched;
ue\tools\diagnose.bat runs the tool with it; diagnose.py also reads %LOCALAPPDATA%\MS2 Aerodynamics\WingDesigner\
anthropic.key as a fallback (for the app, whose child processes never see an interactive shell's variables).

RESULT: `diagnose.bat ...\my_drone_opt6` -- claude-opus-5, 9 turns, 13 tool calls, 204 s, $1.04 (179k input of
which 47k cached, 14k output). Report at my_drone_opt6\diagnosis_20261207_234241.md; stored as EPISODE 1.
The agent's findings, in its order: (1) the improving neighbours (eval 7: wing root chord +0.1, raw range ratio
0.959 = 4% better; eval 9 raw 0.981; eval 4 L/D +11%) are KILLED by the vt_volume lower band 0.064 -- the baseline
sits at 0.0673 (5% margin), V_v scales as 1/(S_w b_w), every wing-growth move lowers it, and the VT is NOT a design
variable, so nothing can compensate; penalty 0.274 > gain 0.04. I HAD NOT SEEN THIS. (2) the 6 Hz floor active at the
baseline (as-drawn 7.12, sized 6.07; strength alone needs ~11-13 kg, the floor forces 13.7). (3) every sizing stopped
at status 9 at nit 12, and in the FEASIBLE evaluations SLSQP did not move at all (from == to for all groups) while in
the perturbed ones it descended onto KS=1 and stopped infeasible -> J is inconsistent across the simplex. (4) lift-only
trims make the tail-volume bands the only stability surrogate. (5) 8 of 10 simplex vertices penalised 0.27-6.1 vs
gains <= 0.12 -> it will contract onto eval 1; opt3 (sizing off) also never beat its baseline, 29 of 75 penalised on
tail volume. Options given as options; it repeated Matt's rule (do NOT raise thickness floors for frequency).
Undetermined list sensible (rerun one infeasible geometry with a higher cap; which component carries the 6 Hz mode).

PLUMBING DEFECT found by the run: it passed the bare run name and the tools wanted a path under the root (3 wasted
calls). Fixed: _run resolves a bare name under the root. Verdict on episode 1 is MATT'S to record.

## 2026-12-08 -- WALL-TIME SURVEY of one outer iteration (Matt wants ~1 min/iteration; CPU load is low)

Matt asked for the wall time of each code and each case in one outer-loop iteration. Source: opt6 eval 7 (one pass,
455 s from the driver's stamps 22:08:26 -> 22:16:01), the UE log's own timestamps, result.json fea.seconds, and the
sizing log; plus hand-timed runs of one TACS job on a temp copy of eval_007/pass1/case1_job (AEROTELIC_FEA_TIMING=1
now stamps every structural_fea_tacs log line with elapsed seconds).

UE COMMANDLET 114 s (one process, essentially ONE thread): engine start 5.0 | project load + structure layers 12.6
(the layers are generated THREE times -- two redundant rebuilds, ~6 s) | fuse + weigh + V-n 1.1 | WSL interpreter
probe 1.8 (the AEROTELIC_TACS_PYTHON pin would skip it; the dialog launch does not set it) | trim Pull Up 19.5 =
3 panel solves x 6.5 s SERIAL | FEA Pull Up 21.0 (TACS in WSL, includes the modes 8.6 s -- computed here AND again
in the sizing) | trim Push Over 12.5 (2 solves) | FEA Push Over 9.1 | trim Cruise 19.8 (3 solves) | FEA Cruise +
span loading 11.0 | result write ~1.
SIZING 339 s: 21 SLSQP function evaluations (12 iterations + 9 line-search backtracks) x 16.1 s; 3 WSL workers x 9
threads; the critical path is job 0 (the modes job). ONE JOB, measured standalone with 9 threads (old code, i.e. the
snapshot's): python+pyTACS import 2.0 | mesh read 1.1 | BDF write + assembler 1.7 | static GMRES solve 0.8 |
post-processing 0.1 | adjoint 41 functions ~3-5 | Lanczos 3 modes 8.9 | VTK 0.35 (a 4.5 MB iterate.vtk per job per
evaluation = ~215 MB of VTK per sizing, never read). Jobs 1 and 2 finish in ~5 s and WAIT for job 0.
DRIVER overhead ~2 s. Shares of 455 s: sizing 75% (the modal solve alone ~40% of the iteration), panel trims 11%
(8 serial solves), 3 FEA jobs 9% (serial, each paying a Python start), UE start + load + triple layer gen 4%.
A second pass repeats all of it (worst eval in opt6: 23 min). Sizing times ranged 329-1254 s with the SLSQP count.
Machine: i7-14700KF 20 cores / 28 threads, 32 GB; WSL has all 28 and 15 GB.

REGRESSION CAUGHT BEFORE DEPLOYMENT: with yesterday's adjoint inertial-load term (TACS addMatDVSensInnerProduct per
function) the adjoint phase took 35-39 s instead of ~5 (41 calls x 0.85 s over 28.7k shells), i.e. a sizing
evaluation went 16 -> 51 s (measured with one SLSQP iteration of tacs_range_sizing on the 3 eval_007 jobs). FIXED:
the term is bilinear, so compute u_d = (dM/dt_d) a ONCE PER THICKNESS (closed form: a linear triangle's consistent
mass is rho t A/12 [2 1 1;1 2 1;1 1 2] (x) I, so (dM_e/dt) a = rho A/12 (2 a_i + a_j + a_k) per corner, numpy over
all shells; rotary inertia dropped, ~1e-6 relative) and take 41 x 40 dot products with the projected adjoints.
Adjoint phase now 3.3 s; job 16.8 s standalone (was 48.8); FD check on aerotelic_opt\case1 dv 10 unchanged: all 20
functions within 2e-4 of central FD. AEROTELIC_INERTIAL_TERM=tacs keeps the exact-but-slow path for cross-checks.

SPEED-UP LEVERS (proposed, NOT built; ranked by payoff / 455 s):
1. Sizing (339 s). (a) Persistent workers holding the TACS assembler and updating thicknesses in place instead of
   re-writing the BDF + re-creating the assembler every evaluation (3 s/eval). (b) Put the modal solve on its OWN
   worker in parallel with the 3 statics -- the critical path drops from ~16 to ~9 s (the Lanczos). (c) Stop writing
   iterate.vtk every evaluation. (d) Fewer SLSQP evaluations: 21 for 12 iterations means line-search backtracks;
   better scaling (log thickness) / a trust region. (e) Cheaper modes: reuse the previous eigenvectors as the
   Lanczos start, or a Rayleigh-quotient estimate of f1 between full solves. Together ~339 -> ~100 s.
2. Panel trims (52 s): the trim Jacobian (dCL/dalpha, dCm/dalpha) is a property of the GEOMETRY in incompressible
   potential flow, not of the case -> compute once per design and reuse for all cases (8 solves -> ~5); run the 3
   cases' trims in parallel threads (independent); profile INSIDE the 6.5 s solve (influence matrix, wake routing,
   LU) -- needs a C++ timing probe. ~52 -> ~15 s.
3. FEA in the commandlet (41 s): a persistent WSL worker (no Python start per case, ~2 s x 3); do NOT compute the
   modes here (the sizing recomputes them) ~9 s; the adjoint is not needed here either (the sizing recomputes it) ~4 s
   x 3; run the 3 cases' FEA in parallel. ~41 -> ~10 s.
4. UE process (18 s): a persistent commandlet serving evaluations over a file queue (no engine start, no project
   reload, the WSL probe once); generate the structure layers once, not three times. ~18 -> ~3 s.
5. Passes: skip pass 2 when pass 1's sized thicknesses changed less than the weight tolerance implies (eval 7's
   pass 2 would have changed nothing).
Realistic total after 1-4: ~130 s/iteration; 60 s needs the sizing's modal cost cut further (lever 1e) or fewer
SLSQP evaluations. The low CPU average is structural: a serial chain with one thread for most of the iteration.

### 2026-12-08 (midday) -- the sizing's convergence: log thicknesses + move limit + restoration; the EIGENSOLVER SHIFT

Matt: is there a convergence criterion so the sizing is not a fixed iteration count? Yes (SLSQP ftol 1e-4; max_iter a
ceiling) -- but every sizing of opt5/opt6 ended at the ceiling (status 9). Matt approved three proposals (he has used
log variables before; "an oversight on my part"): (1) LOG THICKNESSES y = ln(t/1 mm) in tacs_range_sizing.py (TACS
untouched; df/dy = t df/dt), (2) a MOVE LIMIT: each SLSQP call confined to a box (20%, widening x1.5 to a factor 2
while the result presses on the box, re-centred and continued within the shared budget), (3) RESTORATION of an
infeasible warm start first (nearest feasible point in log space, 0.5|y-y0|^2 under the real constraints), now also
in widening re-centred rounds (the first version sat on its box). --move-limit / --no-restore on the CLI.

THE REAL BLOCKER FOUND ON THE WAY: the first mode was NOT DETERMINISTIC. The same model gave f1 = 6.175, 5.877, 6.062
(and over the day 5.88-6.20) on repeated solves -- 3% scatter against a constraint with a 1% margin, so no optimiser
could converge, and some of opt5/opt6's feasible/infeasible verdicts were noise. Cause: the shift-invert Lanczos
shift was 0.1 Hz, ON TOP of the free-free model's six rigid modes (eigenvalues 7e-4..0.024 vs sigma 0.39): in the
shift-inverted spectrum the rigid modes (-2.54) dominate the elastic (7e-4) by 4 orders and the elastic Ritz values
inherit their rounding. NOT the subspace size (40 and 60 Lanczos vectors changed neither time nor scatter). With the
shift at 4 or 5.5 Hz three solves agree to every digit: 6.046, 6.417, 16.89 Hz (the true f1 of the eval_007 model).
FIX: MODAL_SIGMA_HZ_DEFAULT = 2.0 Hz in structural_fea_tacs.py (clear of the rigid cluster, below the thinnest designs
seen at 3.6 Hz -- a shift ON an eigenvalue is singular), job solver.sigma_hz overrides, env AEROTELIC_MODAL_SIGMA_HZ /
AEROTELIC_MODAL_LANCZOS / AEROTELIC_MODAL_PRINT for probing. Deterministic at 2 Hz (3 solves identical).
ALSO LEARNT from the solver print: "Lanczos computational time 1.39 s" -- the eigensolver is 1.4 s of the 8.8 s
"modal" time; the rest is building a SECOND free-free pyTACS model (BDF without SPC, assembler, ILU). Reusing the
static assembler with K and M assembled without BCs would save ~6 s per sizing evaluation (proposed, not built).

RESULTS on the 3 eval_007 jobs (temp copies), 12 iterations:
- old scheme (opt6 run): 21 evaluations, status 9, infeasible last point, warm start (37.85 kg) returned.
- log + move limit, noisy f1 (A): 22 evals, status 9, 37.19 kg feasible -- moved but could not converge on a 3% noise.
- log + move limit, deterministic f1 (A2): 13 evals; box 1 status 0 in 4, box 2 status 0 in 4, box 3 cut by the
  budget; 37.85 -> 34.85 kg (-7.9%) FEASIBLE with KS 1.000 and f1 6.000 both ACTIVE. Groups: wing spars 0.67 -> 0.28,
  ribs 0.99 -> 0.42, HT internals 1.35 -> 0.57, VT skin 2.12 -> 0.89, booms skin 0.61 -> 0.70 mm. 367 s wall.
  Note: 12 iterations = 3 boxes; a budget of ~20, or a 30% first box, would let it finish.
- infeasible 0.3 mm start (B, first restoration): KS 4.2 -> 2.6 in one step then stalled on the box; B2 with the
  reworked restoration pending at the time of writing.
All of this is in the WORKING copy; it reaches the optimiser at the next refresh_snapshot (after opt6).

### 2026-12-08 (noon) -- restoration finished; the sizing now converges from feasible AND infeasible starts

Restoration went through three forms before it worked: (1) "nearest point under the real constraints" in one 40% box
-- sat on the box edge; (2) the same in re-centred rounds -- SLSQP re-evaluated one point 15 times because the
linearised inequalities could not be met inside the box; (3) FINAL: minimise the squared constraint VIOLATION
(violation / violation_grad, bounds only, no inequalities in the subproblem) in short 3-iteration rounds in the widest
box (factor 2), re-centred, for as long as the point is infeasible; no mass phase until feasible.
RESULTS on eval_007's three jobs, 12 iterations, deterministic f1 (2 Hz shift), all log thicknesses + 20% move limit:
- A2, feasible warm start: 37.85 -> 34.85 kg FEASIBLE, KS 1.000 + f1 6.000 active, boxes status 0 in 4, 13 evals.
- B4, REALISTIC infeasible start (A2's optimum x 0.85: KS 1.22, f1 5.51): restoration 2 rounds (6 it) -> feasible
  36.57 kg; mass box 1 status 0 in 5 -> 34.88 kg FEASIBLE, KS 1.000, f1 6.000 -- the same optimum from the other
  side; 13 evals, ~215 s.
- B5, FAR infeasible start (0.3 mm everywhere: KS 4.2, f1 3.7): restoration 3 rounds (9 it) -> feasible 37.30 kg;
  mass phase 3 it -> 35.74 kg FEASIBLE (budget exhausted; would reach ~34.85 with more); 15 evals.
- For comparison the 2026-12-01 scheme from A2's start: 21 evals, status 9, the warm start (37.85 kg) returned.
Recommendation for the YAML: sizing_max_iter ~20 (12 = 3 boxes; the last box was cut by the budget each time).
State: working copy only (ue/tools: tacs_range_sizing.py, structural_fea_tacs.py). opt6 FINISHED at 05:56 (33 evals,
7 feasible, best J 0.9213 at eval 23: 35.89 kg, L/D 15.35, f1 6.07, V_v 0.0641 right on its floor). Matt's snapshot
app (pid 13232, since 16:19 yesterday) is still open -> he must close it, refresh_snapshot.bat, run_aerotelic_snapshot.bat
to deploy today's work (sizing convergence, eigensolver shift, cheap adjoint term, boolean detector, dialog fixes).

### 2026-12-08 (afternoon) -- surface anchors: every parameterised body is now a target

Matt asked how many surface types support the placement linkage (Transform dialog anchor, 2026-12-03). Driven side:
any non-derived entity (wing, fuselage, nacelle, lofted nacelle, primitive, propeller; booleans/mirrors have no
placement). Target side was gated to Wing + Fuselage (CanAnchorToSource). Matt: "Fix the nacelle and lofted nacelle
and bodies of revolution, and other primitives ... Go."
DONE:
- Nacelle + lofted nacelle: their PlanFrameStructure path already calls AssignLoftParameters (verified by two new
  checks in frame_structure_check: plan.HasParameters() at every vertex) -- only the gate kept them out.
- Primitives (sphere/ellipsoid, box, cylinder, revolution): new core AssignAxisParameters(plan, mesh, axis=x)
  (structure_plan.hpp/.cpp) -- u = fraction along x, v = angle round x through the box centre as a fraction of a turn
  (+y 0, +z 0.25, -y 0.5, -z 0.75; NaN on the axis), geometric so it survives remesh and resize. PrimitiveModel keeps
  a mutable last_structure_ with one IsEmpty() plan per body carrying the parameters (copied with the model);
  PlanFor() returns null for an empty plan so no layers are generated from it. primitive_fixture_check: new
  CheckAnchorParameters over the four shapes (range, axis vertices, +y/+z readings, copy) -- 93/93.
- UE CanAnchorToSource: judged by the plans (any HasParameters()), not the entity type -> wings, fuselages, nacelles,
  lofted nacelles, primitives; propellers and booleans carry none. Transform dialog wording "choose a source body";
  project_yaml.hpp comment.
- Gotcha: kPi is file-local in each core .cpp (no shared header) -- a new .cpp needs its own constant.
UE build pending at the time of writing; tests next; snapshot refresh is Matt's (his app is open).

### 2026-12-08 (evening) -- the WING-AUTHORING AGENT: a wing from an English description

Matt: "Ok - implement the AI agent we discussed earlier." Built in the agreed order (build-and-measure, translation
layer, agent, conversation); the in-app entry is NOT built (command line only).
1. BUILD-AND-MEASURE. core wing_measure.hpp/.cpp: MeasureWing(WingModel, meshes*) -> span, area (both halves), AR,
   chords root/kink/tip, taper, MAC + station, sweeps per STRAIGHT PANEL (LE/qc/TE; a crank = an isolated turn of the
   sampled edge, a curved edge = one panel + note), kink, twist/washout, dihedral, sections t/c + camber, flaps
   extent/hinge/chord share/area, bodies closed/volume, outline arrays, rms from an ellipse / a trapezoid; JSON writer.
   wing_measure_check 64/64 (cranked AR 10: 1.672/1.217/0.487 on 10 m; Hershey AR 7 + 2 flap pairs + 3 deg dihedral,
   symmetric 5 bodies; exact elliptic planform, rational quadratics w = sqrt(2)/2, area pi/2 s c_r, MAC 8 c_r/3 pi).
   UE AerotelicMeasureCommandlet (-MeasureProject= -Entity= -Out= [-Panel] [-Alpha] [-Bins]): the app's own project
   open, MeasureWing on the entity's last meshes, with -Panel two solves (alpha, alpha+2) of the wing alone -> CL
   (pressures + wake), slope, zero-lift alpha, Cm(origin), span loading. ue/tools/wing_measure.py runs it, fits
   Trefftz e, draws planform.png, prints a summary. my_drone Wing: 108 s, e 0.986, CL_alpha 4.65/rad, kink at 0.5
   (its polyline), Flap 2 pair. GOTCHA: FJsonObject keys are case-insensitive -- "Cl" overwrote "CL" -> "C_roll".
2. TRANSLATION LAYER. core wing_author.hpp/.cpp: WingIntent (YAML/JSON form: kind trapezoid|double_trap|elliptic;
   any two of span/area/AR/root_chord(+taper), span > chords > area/AR precedence, over-determination noted, no size
   -> root chord 1 recorded; sweep_at le|qc|mid|te; kink/le_sweep/te_sweep_inboard/tip|outboard_taper with the root
   chord solved in closed form; elliptic = quarter-ellipse rational quadratics on a straight line at straight_fraction,
   tip capped 4%; twist/washout/dihedral or polylines; sections NACA | {thickness, camber} | {thickness, design_cl}
   (camber ~ 0.08 Cl thin-airfoil, noted, rounded to a 4-digit code) | {dat}; controls by chord_fraction, port copies
   on a symmetric wing) -> AuthorWing -> materialised WingModelSpec (the model's own ValidateFlaps/RequirePositiveChord
   are the errors) + entity with bodies (preset material skin) + assumptions/notes/errors; ProjectForWing.
   core/tools/wing_author_cli.cpp -> wing_author_cli.exe author|measure (yaml-cpp reads JSON too; needs the OCCT bin on
   PATH). wing_author_check 57/57: the three descriptions as intents, sized variant, over-determined note, refusals
   (overlap, unknown key/kind, a named non-4-digit section), project file round trip.
3. AGENT. ue/tools/wing_author.py + wing_author.bat (diag_venv), briefing wing_author_briefing.md (the intent form, what
   the measurement tells, VERIFIED by measurement / VERIFIED by panel_check (low speed) / NOT VERIFIABLE (transonic,
   wave drag, stall, Re, structure) -- say which), tools author_wing / find_airfoil (Selig cache
   %LOCALAPPDATA%\WingDesigner\selig_db, 1665 .dat incl. NASA SC(2)) / panel_check / ask_user / submit_wing; manual
   loop as diagnose.py (same key lookup, cost table); session folder intent_N/wing_N/measure_N/planform_N +
   transcript.json; per-user wing_author_sessions.jsonl; --out copies the one-entity project, --into appends the entity
   to an existing project (.bak), --interactive for one question + follow-ups on the same conversation.
RUNS (Opus 5, batch): elliptic AR 6 (description 3): 1 author call, 25 s, $0.077; AR 6.001, washout 2.50, t/c
0.130/0.060, rms 0.013 from the ellipse; verified/unverifiable/assumed lists right. Transonic cranked AR 10
(description 1): find_airfoil found SC(2)-0410, built with it -> body NOT CLOSED (the .dat's blunt TE), cross-checked
the same planform with NACA 3410 (closed), kept the SC(2) and reported the open body + "Mach 0.9 not evaluable here";
53 s, $0.187. Panel check on a CLI-authored wing through the commandlet: CL 0.453 at 2 deg, slope 4.90/rad, e 0.986,
113 s (engine start + layer generation + 2 solves; a -NoStructure switch would cut most of it).
OPEN: in-app Author... entry; a blunt-TE .dat section does not loft a closed body (close the TE on import or in the
authoring); the measure commandlet's 113 s for a lone wing; sessions are a jsonl, not the diagnostician's episode DB.
State: all built and tested in the working copy (core Release, UE editor target); nothing deployed to the snapshot.

### 2026-12-08 (night) -- the AGENT WINDOW (Model > Agent...): the agents inside the application

Matt: "Build the in-app version of the command line interface." (Earlier: "Where is the chat interface within the
app?" -- there was none.) Built as a modeless window, not a dock tab (the right column's dock is a single-tab layout
with tear-off special cases; a window is what every other tool uses).
- ue/tools/agent_server.py: the agents as a child process; JSON lines in (user / answer / stop) and out (ready,
  assistant, tool, log, authored, question, submission, report, turn, error, bye); stdout is captured so every print
  becomes a log event; stdin read on a thread; author mode wraps wing_author.Session with on_event hooks (added to
  wing_author.py) and an ask_user that waits for the answer line; diagnose mode runs diagnose.diagnose per message.
- Dialogs/AgentDialog.h/.cpp: ShowAerotelicAgentDialog(Status, Mode, RunFolder): mode radios, run folder box, model
  combo (opus-5 / sonnet-5), Start/Stop, SScrollBox transcript (colour per role, mono for logs, ScrollToEnd),
  SMultiLineEditableTextBox (Enter sends), status line with the session cost. FBridge: CreatePipe x2 (the second with
  bWritePipeLocal for the child's stdin), CreateProc(..., OutWrite, InRead, OutWrite), 0.1 s ticker pumping ReadPipe
  and splitting lines, WritePipe for sending; Stop writes {"type":"stop"} then TerminateProc(tree). FIRST use of
  WritePipe/child stdin in the repo. The python: AEROTELIC_AGENT_PYTHON, else ..\..\aerotelic_opt\diag_venv, else
  AerotelicMeshLib::FindPython. GOTCHA: the GetEnvironmentVariable macro (#undef as the Optimization dialog does).
- UAerotelicDocumentSubsystem::AddEntityFromSpec(ProjectEntity, OutError): OpenProjectPath's per-entity path for one
  entity (ModelFromEntitySpec, mesh, UniqueLabel, SpawnEntity, placement, mirror, colour, hidden, ApplyProjectBodies,
  GenerateBodyStructure for each skin, SetSelectedEntity). The submission's wing_N.yaml goes through it.
- Model menu: Agent... (AerotelicCommands Agent); Optimization dialog: Diagnose... button -> the window in diagnose
  mode on the run's output folder.
PIPE TEST (scripted client, no GUI): first run failed (replacement ask_user had no docstring; definitions() builds
tool descriptions from docstrings); second run STALLED at zero CPU -- faulthandler stacks (AEROTELIC_AGENT_STACKS=<s>)
showed `import matplotlib` blocked while loading numpy's native library with the stdin thread alive (OpenBLAS thread
pool at DLL load); FIXED by importing numpy + matplotlib on the main thread before the reader thread, with
OPENBLAS_NUM_THREADS=1. Third run: ready -> author_wing -> question (answered over the pipe) -> submit_wing ->
submission -> bye; 20 s, $0.08. The editor target builds. The window was NOT hand-driven (Matt's session owns the
screen); to try it: close the snapshot app, refresh_snapshot.bat, run_aerotelic_snapshot.bat, Model > Agent...
OPEN: diagnose mode is one diagnosis per message; a Window menu / dock tab if Matt prefers it docked.

### 2026-12-09 -- TACS under MPI ranks: scoped and PARKED

Matt asked (1) the optimisation flag of our TACS build -- none of ours: tacs 3.12.3 is the prebuilt smdogroup conda
package (MPICH 5.0.2, OpenBLAS 0.3.34 pthreads, METIS 5.1.0, mpi4py 4.1.2); (2) why one MPI rank per job -- the driver
launches python directly, the parallelism built is across jobs (process pool, BLAS threads capped), the job is
assembly-dominated, and the driver reads TACS vectors with a single-rank map. Then the scope of changing it: TACS is a
LIBRARY inside structural_fea_tacs.py, not a process; under mpirun N copies of our script each hold a partition, so the
numpy whole-array physics (inertia relief, rigid-body projection, closed-form inertial gradient term, modes, result
assembly; ~15 getArray sites, _local_index, DV ownership, rank-0 writes) must become distributed TACS operations or
gathers -- 150-300 lines plus re-verification; the sizing pool's in-process run_job would need mpirun subprocesses or
persistent MPI workers. Gain ~1-2 s of a 16 s job. Matt: "too much work without a lot of benefit -- put this in the
parked list." Parked (open-issues item 14); the persistent-worker lever stays first.

### 2026-12-09 -- the GENERAL assistant (Agent window, General mode) with LIVE-SCENE tools

Matt: "I think we missed the mark on the AI agent... I was hoping that we would implement a general purpose AI agent
that could more broadly address any relevant request" and "is there any way of exposing what is in the memory of the
current application to the AI agent?" Both agreed and built.
- claude-agent-sdk 0.2.190 installed in diag_venv; the Windows wheel BUNDLES claude.exe (_bundled/), contrary to the
  docs page; smoke query over the repo: 8.7 s, $0.25 on Sonnet (it Read the whole README).
- ue/tools/agent_briefing.md: the standing briefing (what Aerotelic is, where the knowledge lives, how things run,
  Matt's rules, the tools, how to answer); agent_general.py appends the README's section index with line numbers at
  every start. No code goes into the prompt: retrieval by Grep/Read, as a coding session does.
- ue/tools/agent_general.py: ClaudeSDKClient with cwd = repo, system prompt = claude_code preset + briefing, an
  in-process MCP server "aerotelic": file tools (list_runs, run_summary, diagnose_run, author_wing,
  measure_wing_file, panel_check) and LIVE-SCENE tools (scene_summary, scene_yaml, entity_detail, measure_entity,
  mass_report, load_cases, aero_results, optimization_status, select_entity, add_entity_from_project*,
  save_project*) that send app_request over the pipe and await the window's app_response (Bridge: stdin thread ->
  asyncio queue, futures by request id). Permissions: can_use_tool allows reads and the project's own commands
  (both interpreters, the commandlet, *_check.exe, read-only git, listings; PowerShell is the shell tool's name on
  Windows), asks for other commands, Edit/Write and the * tools through the window's question line; batch = deny.
  GOTCHA: anything in allowed_tools is pre-approved and NEVER reaches can_use_tool ("CanUseToolShadowedWarning") --
  Bash/PowerShell/Edit/Write and the write tools are deliberately not listed there.
- agent_server.py: --mode general (default) + --hosted + --max-budget; the author/diagnose modes unchanged.
- UE: UAerotelicDocumentSubsystem::BuildProjectFile(ForPath) const (the save routine's body, shared; SaveProjectToPath
  calls it); AgentDialog: General mode radio (default), --hosted, HandleAppRequest/AppCall implementing the eleven
  scene requests on the game thread (scene YAML via a temp file; measure_entity = MeasureWing on the live model and
  its built bodies; mass_report over visible entities + mass items; load cases via EncodeLoadCases + YAML::Dump).
  Editor build: Succeeded (41 files, ~25 min wall).
- Scripted tests (a client standing in for the window): (1) scene question -> scene_summary over the bridge,
  load_cases refused by the client and reported as such, correct answer, 12 s, $0.19; (2) gating: Write asked ->
  declined -> no file; an unlisted command asked; (3) after the PowerShell fix: the WingDesigner python and the
  git.exe path ran without a prompt, 8 s, $0.09. The window itself was not hand-driven.
OPEN: running analyses (trim, FEA) from the agent; GUI driving; resumable sessions; a Window menu/dock tab if wanted.
To try: close the snapshot app, refresh_snapshot.bat, run_aerotelic_snapshot.bat, Model > Agent... (General).

### 2026-12-09 (afternoon) -- the in-app agent answered "garbage": wrong default mode; airfoil_library tool

Matt asked the in-app agent for the 5 thickest sections in the airfoil library and got garbage (the same question to
me, answered by scanning the Selig cache, was right). Diagnosis from the snapshot's logs: every launch of the Agent
window ran `agent_server.py --mode author` -- ShowAerotelicAgentDialog's DEFAULT ARGUMENT was still "author" and the
menu passed nothing, so my "General by default" (the FAgent member) was overridden a line later; his question went
to the wing-author agent (briefing + tools about building a wing). No General session existed on disk. Also the
general briefing never said where the airfoil library lives. FIXED: header default + menu call = "general"; the
author briefing refuses off-topic requests and points at General; new ue/tools/airfoil_library.py (scan of the
Selig cache: t/c, its station, camber, TE gap, sharp, cached beside the index as library_measured.json; CLI with
--min/--max/--sharp/--query/--sort) exposed as the general agent's `airfoil_library` tool and described in the
briefing. Scripted test of Matt's question in General mode: one tool call, the right five (FX 79-W-660A 66.4% ...
E863 35.7%) with the trailing-edge-gap warning volunteered, 8.5 s, $0.19 on Sonnet. Build Succeeded. Matt must
refresh the snapshot again (its DLL and agent_general.py predate these fixes).
Earlier today, also for Matt: the five thickest / the 15-25% band (351 sections, list in %TEMP%) / sharp ~20%
sections (29; GOE 460 symmetric 20.5% the like-for-like swap for the 0012) / my_drone.yaml's GOE 383 swap builds
OPEN bodies because the pasted curve's end poles sit at y = +-0.0016 (open TE): close the four poles (verified on a
copy: all bodies closed) or re-import; parked item 13b (close small TE gaps on import) is the durable fix; where
aluminium is used in my_drone.yaml: cowlings (0.75 mm skins) and propeller spinners/blades only, the rest CFRP/GFRP.

### 2026-12-09 (evening) -- ONE assistant, no modes

Matt: "What is the value in having different modes. In your current form, you don't have a state machine that
changes depending on the context or question." Agreed: the modes were an artefact of the build order (narrow agents
first), and the stale default had already routed a general question into the wing-author agent. REMOVED the mode
radios and the run-folder box from the Agent window: it always runs the general assistant; author_wing and
diagnose_run are tools it chooses, reading the specialist briefings on demand. ShowAerotelicAgentDialog(Status,
InitialMessage): the Optimization dialog's Diagnose... button seeds "Diagnose the optimisation run at <folder>..."
into the input box (an open window gets it too, via a weak pointer to the input). wing_author.bat / diagnose.bat
and agent_server.py --mode author|diagnose stay for scripts and tests. Build Succeeded. Snapshot refresh is Matt's.

### 2026-12-10 -- Section plane "does not work" in the snapshot: missing materials

Matt: the cross-sectional view mode does not work on the current my_drone. Not the project: the snapshot's log says
"/Game/Materials/M_AerotelicSurface not found (run setup_materials.bat); bodies use BasicShapeMaterial" -- the section
cut is a clip plane (ClipPoint/ClipNormal) inside that material (AerotelicMaterialSetupCommandlet AddClipPlane), so
with the fallback material nothing is cut; View > Surface and the edge styles are dead for the same reason, on any
project. Cause: refresh_snapshot.bat never copied Content\Materials (its comment "Content is empty" predates the
materials of 2026-11-07), so the snapshot has had no materials since it was made on 11-09. FIXED: the script now
copies Content\Materials (and says so if setup_materials.bat has not been run). Matt: close the app, refresh, run.
Also today, for Matt: electric Breguet ranges over all runs (281 feasible = sized AND penalty 0; best comparable run
optimization11 eval 143 at 195.8 km; the 12-03 range_opt run's 28 L/D is an older model and not comparable); the
1.45 kg between optimization11's and opt10's bests is all structure -- 0.3 vs 0.2 mm floors, and the fuselage skin at
0.95 mm vs 0.51 because optimization11's fuselage has no longerons (opt10: four at around 0.125/0.375/0.625/0.875,
full length, ~32 mm deep, 0.2 mm, 90 g total) so the 6 Hz mode had to be carried by the skin (+1.3 kg).

### 2026-12-11 -- MachLine spike: a second panel-flow solver inside the application

Matt: commit everything, download MachLine (usuaero/MachLine), create a spike, integrate it through the existing
dialogs, no adjoint yet. Preceded by his two observations on the in-house code (potential discontinuous across
edges; F ~ 2V unknowns) and my primer on the derivations.
BUILT: machline.exe natively on Windows with the Kratos env's gfortran 15 (two source patches: comma-less format
strings, a fixed-20 clone array -> PATCHES.md); installed with its 5 runtime DLLs in ue/tools/machline. Adapter
Entity/AerotelicMachLine.h/.cpp: bodies -> one VTK polydata (dot-free temp dir, CWD = the dir), JSON in, report +
body VTK out, poured into tripanel::Solution (panels' centre/normal/area/Cp, mu from the vertices, forces re-summed
over S_ref with the image; no wakes, lift_from_wake unset -> the trim's wake gate is skipped). The plane handled as
the in-house solver does (snap, CutMeshByPlanes, keep y>=0, drop in-plane triangles, parent map). Dispatch: FSetup::
Backend -> tripanel::Options::backend_tag (a tag Solve ignores) -> SolveCaseNow; the six callers unchanged. Panel
dialog: Solver combo; the choice is the document's for the session (Get/SetAeroBackend) so Load Cases trims follow;
commandlets read AEROTELIC_AERO_BACKEND=machline; AEROTELIC_MACHLINE / AEROTELIC_MACHLINE_KEEP. Measure commandlet
no longer writes a NaN for a missing wake lift (TJsonWriter emits an invalid token).
COMPARED (alpha 4, plane on): hershey AR 20 NACA 0012 +4 deg twist: 0.646 vs 0.653 (slopes 5.25 / 5.35). my_drone
Wing coarse: 0.903 vs 0.651 (28%); refined 44x70: in-house 0.823, MachLine 0.799 (rim edges excluded) -> converging
near 0.80-0.82; the coarse in-house number was unconverged on the cambered/twisted FX section. MachLine 0.14 s vs
5 s. FINDINGS: MachLine's 90-deg wake rule flags the tip-cap rim (42 shedding edges vs 32 TE segments) and shed
wakes from the tips; 120 deg sheds the TE alone but leaves a Cp spike at the uncloned tip edge; on the fine mesh the
rim broke its clone placement (t_p) so 120 was required; `higher` order blew up; offset 1e-3 vs 1.1e-5 moves lift 12%.
Core tri_panel_check 59/59; editor builds; DocumentTest run (result in the commit). Matt's snapshot needs a refresh.
NEXT if continued: shedding-edge control / tip-cap rule (a MachLine patch), an optimisation run on MachLine, a
Johnson reference on my_drone's wing, MachLine's adjoint (not in this checkout).

### 2026-12-11 (later) -- Why MachLine fails on my_drone's BoolOp 1

Matt: run the fused airframe through MachLine, tell me why it fails. It does not crash: it "exits successfully"
with C_L 423, C_D -61, Cp down to -1.4e7, 581 cells beyond |Cp| 50, the wing without circulation. Three separate
causes, all in MachLine's wake model, each isolated with single bodies, kept job dirs and small VTK scripts
(mesh_check / clones / straddle / pierce / order / swap .py in %TEMP%\aerotelic_machline_*):
 (a) Shedding edges come from a dihedral rule (default 90 deg, plus one panel facing downstream). The front
     cowling's flat nose rim is a disc meeting a cylinder at exactly 90 deg, so 36 of its rim edges shed a wake
     that runs back through the cowling: cowling alone 90 deg -> Cp -30964, Cz 435; at 110+ deg -> 0 rim edges,
     Cp -0.85, Cz -0.066. Fused: 139 edges at 90 deg, 76 (the true TEs) at 110-150, then no cell beyond |Cp| 50.
 (b) MachLine names the "top" and "bottom" panel of a shedding edge by TRIANGLE FILE ORDER (lower index = top).
     The boolean emits the wing's TE triangle pairs in alternating order, so consecutive wake strips carry
     opposite sign conventions, and every TE vertex whose two edges disagree is forced to zero circulation:
     wing jumps 0.0001 (wing alone, all lower-first: 0.05-0.15), alive only at y 0.777/0.875 and HT y 0/0.066 where
     the neighbours agree; the front boom (all lower-first) works. Not conditioning (LU == GMRES), not control-point
     geometry (identical to the wing-alone case), not wake piercing (wing strips clear). Swapping the 51 TE pairs so
     the lower side comes first restores the wing: jumps 0.044-0.13, wing Cz 0.31 on S_ref 1.808 (in-house 0.509).
 (c) No wake routing: the aft boom's root strip (TE x 1.318, y 0.01-0.04, z 0.22) runs through the fuselage tail
     cone at x 1.6-2.2; once it carries strength the fuselage shows Cp -158000 at x 1.47-1.58. The in-house solver
     routes 7 such edges around the body on this model.
 Also: the front boom's end caps carry 10 slivers (altitude 1.2e-5 m, the control-point offset) -> Cp -8000 on 4
 cells when run alone, unchanged by offset 1e-7..1e-4 or a x10 scale (buried in the fused model); the wing's root TE
 chain ends at y 0.004 because the sliver edge to the plane vertex is not detected, so the root strip is weak;
 a full re-sort of the triangles by normal hangs MachLine in its control-point placement loop (swap pairs only).
 In-house on the same mesh: C_L 0.6525 (wake 0.6599), wing 0.509, fuselage 0.083, HT 0.031, front boom 0.047.
 PROPOSED, awaiting Matt: adapter orders each sharp-edge triangle pair lower-side-first (one sort in the VTK
 writer); default wake_shedding_angle 120 (and the control in the Panel dialog); wake routing needs a MachLine
 patch (wake_strip init along our routed polylines); boolean sliver cleanup at seams and caps.

### 2026-12-11 (evening) -- MachLine solves the fused airframe: the in-house wake handed over

Matt: "I pulled out the cowling from the model. Please implement the rest of the fixes that you proposed already."
(His copy without the cowlings is ue/Projects/my_drone_6.yaml, untracked; my_drone.yaml still has them.)
BUILT, all three fixes, plus one found on the way:
 1. core: tripanel::PlanWakes (tri_panel.hpp) -- Solve's preparation and wake plan without the solve (the same
    code path, SolveImpl with a plan pointer, so nothing moved): prepared meshes with parents, the strips with
    their routed paths, and per strip the shed edge's two vertices. tri_panel_check gained the check that the
    plan is Solve's wake exactly (48 of 48 strips, paths within 0): 60/60.
 2. MachLine patch 3 (ue/tools/machline/PATCHES.md): geometry.wake_model.wake_edges_file -- a plain-text list
    of shedding edges (vertex pairs) each with the two rails of its sheet as polylines of N points; those edges
    shed (the angle rule is not consulted) and the strips follow the rails (N_panels = N-1); mirrored strips
    mirror the rails. Patch 4: the control-point reflection loop capped at 50 (it cycled for ever on a
    re-sorted mesh). Verified standalone on the fused job: MachLine's own 76 edges fed back as straight 2- and
    3-point rails reproduce its result to eight digits (Cz 0.07509087). Rebuilt with the Kratos gfortran
    (needs that env's Library\bin on PATH to run or even to compile -- silent exit 1 otherwise); installed.
 3. adapter (Entity/AerotelicMachLine.cpp): PlanWakes on the kept bodies (a body wholly on the far side still
    dropped), the two triangles of every shedding edge written lower side first (normal less along the lift
    direction, +y for a fin; 22 pairs swapped on BoolOp 1), the unused vertices of the prepared mesh dropped
    (PlanWakes keeps the cut-away half's; MachLine puts a control point on every vertex and crashed with an
    index of 4e8 -- the bounds-checked build found it), wakes.txt written with every strip at the longest
    routed path's point count (cap 24 segments), MachLine's mu read back on both sides of every shed edge (the
    clone included) for each strip's circulation -> Sol.wakes and lift_from_wake filled, so the trim's
    pressure-vs-wake gate now runs for MachLine too. FOptions: bTaggedTrailingEdges (default) /
    WakeSheddingAngleDeg 120 / MaxWakeSegments; SessionOptions() (env AEROTELIC_MACHLINE_WAKES=sharp,
    AEROTELIC_MACHLINE_WAKE_ANGLE) used by SolveCaseNow; Panel dialog: checkbox + angle rows under Solver when
    MachLine is chosen.
 RESULT on my_drone BoolOp 1 (cowlings in), alpha 4, plane on: MachLine C_L 0.3973, from the wake 0.3932,
 C_D 0.0140, Cp 2nd..98th -1.64..0.95, 62 strips (7 routed), wing share 0.3035, HT 0.0171, front boom 0.0330;
 GMRES 552 it, 7.8 s with 1984 wake panels. In-house on the same mesh: 0.6525 (wake 0.6599), wing 0.509. The
 gap is the coarse-mesh one seen on the wing alone (0.903 vs 0.651 coarse, 0.823 vs 0.799 refined), not the
 wake. Probe gotcha: -Project= is the engine's own switch (the module never loads: "could not find the
 class"); the probe now also takes -Yaml=.
 NOT DONE: the boolean/cap sliver cleanup (a mesher task; the boolean's seam pass at 1 degree exists and the
 fused mesh still has 259 triangles under 1 mm altitude) -- the MachLine result is clean without it.
 my_drone_6 (Matt's copy, cowlings pulled, same BoolOp 1 otherwise), alpha 4: MachLine C_L 0.3975 (wake 0.3936),
 wing 0.3033, HT 0.0169, front boom 0.0339, 64 strips/8 routed, 2682 unknowns in 4.6 s; in-house 0.6538 (wake
 0.6606), wing 0.5093, 5103 unknowns in 11.1 s. Suites: DocumentTest 386/3 (the three pre-existing TACS
 Tri3Shell checks), RealProjectTest 47/0, LicenceTest 42/0. Matt: refresh_snapshot.bat then run_aerotelic_snapshot.bat.

### 2026-12-11 (night) -- Go on the gradient optimiser: the kernel survey

Matt: the simplex is too slow (optimization11 161 evals for 8%, optimization15 200 evals/23 feasible for 3%, ~7 min
each); "enter adjoint based gradients" -- a NEW single-level process on aero (MachLine adjoint) and structural (TACS)
sensitivities with a directed search; the point sensitivities dotted with geometry sensitivities from AUTOMATIC
DIFFERENTIATION of our own kernel (he rejected my finite-difference-on-a-frozen-(u,v)-grid and FFD framings; no
OCCT on the path; no C_m trim in the current configurations). "Go" = the survey first.
SURVEY WRITTEN: core/docs/geometry_ad_survey.md (four parallel read-only agents over the wing loft, the other bodies
and the YAML path, the boolean, the structure/TACS, plus my MachLine tests). Headlines: every loft vertex is one
`section(u_i, v_j)` evaluation (mesh.cpp:931-997) -- ~250 lines of mathematics behind ~2x as many lines of frozen
decisions; the mesh path is OCCT-free for every model (OCCT only in BuildSolid/export; chevroned nacelles excepted);
the boolean keeps every coordinate in one VertexTable and at fixed combinatorics every output vertex is an operand
vertex, a 5-vertex rational seam formula, or a midpoint -- provenance = a parallel array at five call sites; skin
nodes = surface vertices exactly, rib rims = vertex-id rings, spar/stringer = lerps, rib INTERIORS = gmsh (no source
map, connectivity jumps) -> fixed-topology rib discs in core; TACS Xpt sensitivities exist in pyTACS but are disabled
(includeXptSens=False) and the pressure load's dF/dX is not differentiated; Dual<N> exists (dual.hpp, IBL closures)
but no geometry type is templated; the fuselage/lofted-nacelle read their curves through a 200-sample linear
interpolant (ZAtEta) -- replace by the exact inverse; the (u,v) anchor is a barycentric interpolant over the source
MESH (piecewise smooth) -- re-express through the source's section closure. Estimate for the wing path: ~150
functions, 1,400-1,700 lines to template, 3,100-3,400 untouched; ten phases listed in the doc.
MACHLINE ADJOINT (branch adjoint-dev, 505 commits since the 2023-10 fork, main frozen): checked out as worktree
devel_1\machline_spike\MachLine_adjoint, built after the format-comma patch (27 strings); key
geometry.adjoint_sensitivities.calc_adjoint; d_CFx/y/z per vertex in report.json + VTK point vectors. VERIFIED on the
my_drone wing: dCz/dz(vertex 232) 0.342031 adjoint vs 0.342027 central difference. LIMITS: dirichlet-source-free
only (refuses morino), refuses a mirrored mesh (full tip-to-tip body needed), forces only, 575 s for 889 vertices
single-threaded (534 s in dAIC/dX; no -fopenmp in its Makefile) vs 0.14 s forward -- the cost on the 3,300-vertex
airframe must be measured before the plan leans on it; our 4 patches need porting (surface_mesh.f90 +2,890 lines).
NEXT (awaiting Matt): phase 1 of the doc -- MatT/Vec3T/NurbsCurveT/AirfoilT/PlanformT + TriangulateLoft on frozen
(u,v), BuildMesh on a plain wing checked against central differences -- in parallel with the adjoint-dev OpenMP
build and timing on the fused airframe.

### 2026-12-11 (late night) -- Phase 1 BUILT: the wing mesh Jacobian by automatic differentiation

Matt: "Start Phase 1. Add Rib interiors to the scope of work. Go." (And on my boolean remark: no averaging at the seam --
the seam point is a 5-vertex rational formula, a projection, not an average; he agreed.)
BUILT (commit follows): core/include/aerotelic/geometry_ad.hpp -- MatT<T>, Vec3T<T>, NurbsEvalT<T> (clamped rational
B-spline on frozen knots, poles/weights/parameter in T, hodograph derivative), AirfoilToCrossSection<T>,
PlanformEvalT<T> (standard/taper/double_trap/nurbs AirfoilCoordsToXyz; ValueAtEta's Newton inverse in double + implicit
function theorem for the derivative; ScalarRef(path) seeds a slot). dual.hpp: sin cos tan asin acos atan atan2 hypot
min max clamp isfinite == !=. wing_sensitivity.hpp/.cpp: WingMeshSensitivity(wing, paths, tol) = BuildMesh once with
LoftRings (new optional arg), frozen (u,v) per vertex (first ring wins), Dual<8> batches; a station that is a seed at a
parameter (the double-trap kink) is itself a dual and the airfoil blend's slope along the span is added; airfoils
constant. PlanformSpecValue/PerturbPlanformSpec share the path grammar. tests/wing_ad_check.cpp: trap (9 params),
nurbs (8), double_trap (7): dual values reproduce the mesh to 4e-16; every column vs a central difference of two full
builds within 1e-10 relative (twist poles 3e-8, step-limited). 31/31. The one failure on the way: kink 0.4 sat on a
grid station so perturbing it changed the topology -- the test moved it to 0.37 and the kink-as-dual term made the
ring follow it exactly (4e-11). Full core rebuild (54 targets) and wing_fixture 1756/1756, tri_panel 60/60,
wing_structure 69/69 unchanged. Not covered yet: airfoil poles, section stations, flaps, BuildBodies' anchors,
symmetric root bay, placement; DihedralCurve chord-length knots frozen (noted).
NEXT: rib interiors in core (fixed-topology discs: CDT of rim + chords + lattice, interior nodes as mean-value
coordinates of the rim) replacing rib_gmsh.py; then boolean provenance.

### 2026-12-12 (small hours) -- Rib interiors in core, and what the 6 Hz constraint has been measuring

BUILT: core/include/aerotelic/cdt2.hpp + src/cdt2.cpp (planar constrained Delaunay: Bowyer-Watson insertion, Sloan
recovery, outside flood + a centroid test, Shewchuk predicates) and rib_discs.hpp/.cpp (MeshRibDiscs: rims and holes
as given, chord stations a lerp of the feet shared per chord, a band's inner rings as bisector offsets with folds
dropped (and a centroid-distance band when no clean offset exists), a lattice of interior points at 0.7 x the rib
size (AEROTELIC_RIB_LATTICE), Ruppert-style circumcentre insertion for triangles under 10 degrees where the centre
clears every fixed edge, four Laplacian passes undone on inversion; every added node carries its FORMULA -- chord
parameter or mean-value coordinates over the rims (Hormann & Floater)). rib_discs_check 17/17 (areas exact, no
triangle under 14 deg on a wing rib, formulas reproduce the nodes to 1e-14, a 10% rim deformation carried through the
formulas inverts nothing). AerotelicRibGmsh::Run takes the core path for every rim-defined request without reserved
volumes (AEROTELIC_RIBS=gmsh restores the script, which keeps plane-defined ribs and reserved volumes). Suites
unchanged 386/3 | 47/0 | 42/0. ue/README + core/docs/geometry_ad_survey.md section 9 updated.
VALIDATION on my_drone (RangeEval, Pull Up / Push Over on TACS), gmsh vs core:
  structure areas identical for every body (0.30209 wing, 0.082132 VT, 0.094643 HT, 0.049384 aft boom ...) except the
  fuselage frames' bands (0.77683 gmsh vs 0.81824 core: the offset method); structure mass 5.1199 vs 5.1398 kg (+0.4%);
  rib shells 9804 (gmsh) vs 5182 (core 0.7); peak von Mises 3.97e8 / 2.35e8 Pa in the same regions either way;
  Pull Up max displacement 0.02006 vs 0.01959; GLOBAL first bending mode (mode 3) 6.07 vs 6.12 Hz.
  Mode study with AEROTELIC_RIB_LATTICE 1.0 / 0.7 / 0.5 / 0.35 (rib faces 4178 / 5182 / 7352 / 13158): mode 3 =
  6.15 / 6.12 / 6.09 / 6.05 Hz (converging on gmsh's 6.07); pull-up displacement 0.0188 / 0.0196 / 0.0201 / 0.0205
  (gmsh 0.0201); but modes 1-2 = 5.62 / 4.97 / 5.13 / 5.03 Hz against gmsh's 6.00.
FINDING (mode shapes from case1_fea.vtk): modes 1 and 2 are a LOCAL PLATE MODE of ONE rib -- component 1012, the wing
root rib pair at y = +-0.17 m, x 0.58-0.68 -- with the skin not moving at all (|phi| 0.00 on every skin cell); mode 3
is the airframe's first bending. So the optimiser's f1 >= 6 Hz constraint has been evaluated on a thin rib's drum
mode, whose value depends on the rib disc's mesh (gmsh 6.0, converged core ~5.0), not on the airframe. Mesher
validated on the global quantities; the constraint needs a decision from Matt: filter local modes (modal mass /
skin participation) or stiffen/redefine the rib. Thin-triangle notes (the flap-pocket ribs, 1-5 triangles under 5 deg
at the rim's tight corners) led to the Ruppert pass; its effect is in the next lines.
 Ruppert pass result: the least angles rose from 0.3-1.8 to 1.0-4.3 degrees (1-5 triangles per flap-pocket rib
 remain: their circumcentres fall outside the rim, whose edges cannot be split); results otherwise unchanged
 (modes 4.974 / 4.979 / 6.117 Hz, pull-up displacement 0.0196 m). Default lattice factor 0.7. COMMITTED.

### 2026-12-12 (morning) -- The frequency constraint reads the airframe's modes only

Matt's decision on the finding above ("Go with the second"): do not change the rib; constrain only modes with an
effective modal mass / airframe participation above a few percent, report the local ones separately. (For a
free-free structure the classical participation factors of every elastic mode are zero, so the measure is the
share of the mode's kinetic energy in the skin's nodes and the mass items: phi_S^T M phi_S / phi^T M phi.)
BUILT in ue/tools/structural_fea_tacs.py (modal block): MODAL_PARTICIPATION_MIN_DEFAULT 0.05 (solver option
modal_participation_min, env AEROTELIC_MODAL_PARTICIPATION), MODAL_EXTRA_MODES 6 extra eigenpairs asked for so
n_modes airframe modes remain; participation from TACS's own mass matrix (modal.M.mult on the eigenvector masked to
the skin + mass-item dofs); natural_frequencies, frequency_sensitivities, VTK mode shapes = airframe modes only;
new result fields modal_participation, local_modes (frequency, participation, the component whose shells move
most), modal_participation_min; a warning lists the local modes. tacs_range_sizing.py carries local_modes in its
record (f1 = freqs[0] is now the airframe's). No UE change (the dialogs read natural_frequencies and warnings).
VALIDATED by rerunning the kept my_drone Pull Up job (core rib discs) through WSL: 2 local modes left out --
4.974 Hz (0.0%) and 4.979 Hz (0.2%), both BoolOp 1 / Body 1 / Wing / Ribs -- and the list reads 6.117 (99.8%),
6.604 (99.3%), 14.38 (100%) Hz; the static result unchanged (mass 29.146 kg, 0.0196 m, 3.965e8 Pa); modal solve
10.6 s for 15 eigenpairs (was 9). README TACS section + geometry_ad_survey.md section 9 updated.

### 2026-12-12 (morning, later) -- Boolean seam provenance: the chain rule through MeshBoolean

Matt: "Get started on the next stage of the plan while I look at what you have developed." Next stage per
core/docs/geometry_ad_survey.md: the boolean seam provenance Jacobian.
BUILT: mesh_boolean.hpp MeshBooleanProvenance (a record per result vertex: Operand side/index; Seam = edge u-v of one
side x plane triangle of the other, V_u + (V_v - V_u) d_u/(d_u - d_v), exact fraction kept for a self-check; Midpoint
of two earlier result vertices; Refined / Lost without a formula; aliased flag + counts), a last optional out-parameter
of MeshBoolean; VertexTable records the formula at each of the five point-making sites (Note) and exports with the
remap; MeshBooleanDerivative(a, b, prov, da, db) = the chain rule for one direction (Dual<1> over the seam formula's
five vertices; chains compose by feeding the first result's derivative as da); MeshBooleanProvenanceCheck re-evaluates
every record. tests/mesh_boolean_ad_check.cpp 33/33; mesh_boolean_check 0 failures; tri_panel 60/60, wing_ad 31/31,
rib_discs 17/17; UE editor relinked.
FINDING (changed the survey's plan): the planar quads of a loft (lat-long sphere trapezoids, straight-tapered wing
strips) are coplanar to ROUNDING, not to the bit, so PlaneRepresentatives does not group their halves; an edge's
crossing is computed against each half's plane and the two merge within the 1e-9 floor under whichever came first --
5 of 48 seam points on sphere+box carried the NON-containing half's plane. The two planes part at first order under a
design change (the quad creases), so the derivatives differ (0.15% on one point). Fix: Intersector::Prefer sets the
record to the pair whose SEGMENT ends at the point (the containing triangle), at segment formation in Process; later
merges do not alias a claimed point. 0 aliased after the fix; every seam record's plane contains its point.
NUMBERS: records re-evaluate to 2e-16; derivative vs central difference (h = 1e-4) worst 8.9e-6 on derivatives to 0.66,
residual = the floor merge over 2h for a point 7.6e-4 from a quad diagonal (the chain's residual 3.7e-5 -> 7.5e-6 for
h -> 5h confirms 1/h). The first comparison at h = 1e-6 "agreed" to 4e-10 only because the moved booleans merged the
same wrong way -- a finite-difference check can confirm the code path rather than the mathematics; the step must part
the degenerate pair. Operand motions: affine for box/cylinder (a crease changes the combinatorics), general for the
sphere. NOT YET: AerotelicBooleanModel does not request the provenance (structure-phase plumbing); mesh_cut.cpp.

### 2026-12-12 (midday) -- The whole chain on a wing alone: AD geometry x MachLine adjoint, and what it showed

Matt: nothing to test on his end; "keep working through each stage of your plan, until there is an issue that blocks
your progress, or you finish the task." Stage taken: the end-to-end chain on a wing alone.
BUILT core/tests/wing_chain_check.cpp (run by hand; needs machline_adj.exe + Kratos Library\bin on PATH; job folder
%TEMP%\aerotelic_wing_chain_<stamp>): trapezoid half wing (9 x 22 frozen grid, 2412 -> 0012, quadratic twist, no
dihedral) -> WingMeshSensitivity (5 parameters) -> mirror (rows with y negated) -> MeshBoolean weld of the halves
(20 coincident cap pairs) + MeshBooleanDerivative -> MachLine (dirichlet-source-free, 120-deg shedding, S_ref 1,
alpha 4) forward + adjoint -> dCF/dp = sum dCF/dx . dx/dp, against central differences of complete solves on the wing
rebuilt at p +- h, and against the DIRECTIONAL difference (base mesh moved by +- h dx/dp, no rebuild).
FIXED on the way (mesh_boolean.cpp): regions were emitted in flood (DFS) order, which scrambled which triangle of a
wake-shedding edge comes first; MachLine reads top/bottom from file order, so the welded wing lifted Cz 0.135 instead
of 1.857 (S_ref 1; C_L 0.43). Members are now emitted in the operand's order (boolean suites unchanged).
A dihedral tilts the root section plane, so the mirror image CROSSES the half (45 pairs) instead of welding; the
chain through those seams still matched FD to 1e-9 (a good test of the seam records), but the wing is flat for the
aero check. The app's derived y = 0 root section is not in the AD yet.
RESULTS (418 vertices): geometry chain d(full wing)/dp vs FD 1e-10 for all five parameters. MachLine forward 0.4 s;
adjoint 70-72 s (dAIC/dX). FIRST READING WAS WRONG: with h = 1e-4 the adjoint chain seemed 1-5% off and a vertex-wise
check seemed to show the wake-shedding (cloned) vertices 2-10% wrong in-plane. Both were the FORWARD SOLVER'S NOISE:
MachLine's response is not smooth below ~1e-6 of the lift (noise.py: a 1e-9 jitter of every vertex moves Cz by 9e-7,
1e-7 by 6e-6, 1e-5 by 4e-4), so a difference whose lift change is ~1e-5 carries 10% noise. With h = 1e-3 m / 1e-2
deg: adjoint chain vs rebuilt FD -- semi_span 0.7919 vs 0.7931 (0.15%), root_chord 0.99699 vs 0.99730 (0.03%),
tip_chord 0.73214 vs 0.73111 (0.14%), twist pole 0.117088 vs 0.117035 (0.05%); sweep (tiny, 3e-4 of Cz per degree)
3.08e-4 adjoint vs 3.15e-4 directional FD vs 5.6e-4 rebuilt FD -- at the noise floor. Vertex-wise at h = 2e-3: TE dx
0.13%, TE dy 2%, tip rim dx 5%, interior/LE <= 0.3% (the h^2 term now). ONE REAL OUTLIER: the root TE vertex on the
symmetry plane, dCz/dy = -7.2e-3 by the adjoint vs -2e-5 by FD at both steps (symmetry says ~0): a MachLine adjoint
defect at a vertex shared by the two halves' TE chains; it does not enter these parameters (root y is fixed).
adjoint_sensitivities.custom_cp_dir = true changes nothing useful (interior loses a digit). So MachLine's adjoint-dev
is ACCURATE; its problems are COST -- ~N^2.8 (72 s @ 418, 575 s @ 889 vertices) -> ~6 h on the 3,291-vertex fused
airframe whose forward solve takes 8.6 s -- and the mirrored-mesh refusal (we fuse the full airframe anyway).
DIRECTIONAL DIFFERENCES (base mesh moved by +- h dx/dp, no rebuild) agree with the rebuilt FD exactly for span and
chords (the mesh is linear in them) and to 1e-3 for twist; cost 2 forward solves per parameter: 4.3 s for 5
parameters here, ~17 s x 20 = 6 min on the airframe. DECISION FOR MATT written up in the summary.

### 2026-12-12 (afternoon) -- TACS node-coordinate derivatives: the structure side of the chain

BUILT (ue/tools/structural_fea_tacs.py): solver option xpt_sens / env AEROTELIC_XPT_SENS -> evalFunctionsSens with
includeXptSens for the mass and every KS failure index, and the modal problem's eigenvalue Xpt sensitivities for the
airframe modes (d f / d X = d lambda / d X / (8 pi^2 f)); TACS's part is at fixed loads, so _xpt_load_terms adds
the loads' own node dependence with the PROJECTED adjoint psi~ (the free-flight rigid-body machinery of the thickness
term, same derivation: dF_total = P (dF_ext + dM a)): the pressure loads -p N/6 per corner (gradients -p/6 S x (c-b)
etc. with S the corners' adjoint sum) and the consistent-mass inertial load (rho t/12 W_e dA/dX, dA/da = n x (c-b)/2).
Dropped: the rigid modes' arms' node dependence, rotary inertia, RBE3 geometry. Output: xpt_sens.bin float64
[function][node][xyz] over the structural nodes + result.xpt_sensitivities {file, functions, n_nodes}. The Python
TACS wrapper has no addMatXptSensInnerProduct, hence the closed form. Cost on my_drone Pull Up (11000 nodes, 42
functions): 65 s per job vs 19 s without (the Xpt adjoint products + the modal Xpt sens).
CHECK tools/tacs_xpt_check.py (WSL; copies a job, runs it with the derivatives, moves one node coordinate by +-h and
reruns): on aerotelic_modal_filter_1212 (Pull Up, core ribs), h = 5e-5, nodes = a skin node at the 90th percentile of
|dKS|, a rib-interior node, the node nearest a mass item: 64 of 70 resolvable comparisons within 2%; mass exact
(1e-6 and better), first KS 1.2e-3, frequency_1 1.6e-4, frequency_2 5.5e-4; the 2-5% ones (four small KS entries,
frequency_3 at 14.4 Hz) sit at the solver's resolution (|dF| ~1e-6 of the value). LESSON from the first run: the
node with the LARGEST derivative is a stress-singular seam sliver (dKS/dx 1458 per metre, changing 9x over 2e-5), no
difference can confirm anything there, and differences of entries below ~1e-6 of the value are noise -- the check now
picks the 90th percentile and reports "below the solver's resolution".
NEXT (the structure plumbing, UE side): the FEA node set's provenance -- skin node = fused-surface vertex (boolean
provenance), rib disc node = MeshRibDiscs formula, spar/stringer = lerp -- so that d(nodes)/dp composes from the
geometry Jacobian and dF/dp = sum dF/dX . dX/dp.

### 2026-12-12 (end of session) -- WHERE WE LEFT OFF (read this first next session)

Matt: "Save all working into the git repo. Save this last set of correspondence, as a reminder on where we left off."
Everything is committed on main (local, 20 commits ahead of origin/main; NOT pushed -- push has not been authorised).

STATE OF THE GRADIENT OPTIMISER PLAN (core/docs/geometry_ad_survey.md sections 5, 7, 9 are the full record):
  DONE: wing mesh Jacobian by forward-mode AD (wing_sensitivity.hpp, 31/31); rib discs in core with node formulas
  (rib_discs.hpp, 17/17); frequency constraint on airframe modes only (participation filter); boolean seam provenance
  + chain rule (MeshBooleanProvenance / MeshBooleanDerivative, 33/33); the whole chain on a wing alone against
  MachLine's adjoint and complete-solve differences (wing_chain_check, geometry exact to 1e-10, adjoint chain to
  0.03-0.15%); TACS node-coordinate derivatives (xpt_sens, mass exact, KS 1e-3, f1/f2 1e-4); boolean region
  emission in operand order (a MachLine wake-sign defect on fused bodies, fixed).
  DECISION PENDING WITH MATT -- the aero gradient path (my report at the end of the session):
    (a) MachLine adjoint: accurate, but ~N^2.8 in cost -- 72 s @ 418 vertices, 575 s @ 889, ~6 h extrapolated on
        the 3,291-vertex fused airframe (forward solve 8.6 s); would need an OpenMP build of adjoint-dev or an
        algorithmic change in its dAIC/dX;
    (b) directional differences of MachLine's forward solver along the exact AD geometry directions: 2 solves per
        parameter (17 s for 20 parameters on the wing, ~6 min on the airframe); step must give a lift change >> 1e-6
        of the lift (the forward solve is not smooth below that); MY RECOMMENDATION for now;
    (c) a discrete adjoint of the in-house tri_panel code (our own code; coarse-mesh accuracy).
  NEXT STAGES (in order), independent of that decision until the driver:
    1. UE FEA node provenance: skin node = fused-surface vertex (MeshBooleanProvenance through AerotelicBooleanModel),
       rib node = MeshRibDiscs formula, spar/stringer = lerp, so d(nodes)/dp composes from the geometry Jacobian and
       dF/dp = sum dF/dX . dX/dp (xpt_sens.bin) -- AerotelicFeaModelBuilder / AerotelicBodyStructure.
    2. AD coverage: placement (translation/rotation/mirror), the symmetric wing's derived y = 0 root section,
       BuildBodies anchors, flaps, fuselage/nacelle lofts, primitives.
    3. The single-level driver (SQP / line search over the optimisation YAML's variables) with the chosen aero path.
  GOTCHAS LEARNED TODAY: check an adjoint at two FD steps (noise mimics a defect); FD-check structural derivatives at
  the 90th-percentile node, not the max (seam slivers are singular); differences below ~1e-6 of a value are noise;
  core checks need micromamba\envs\aerotelic\Library\bin on PATH, MachLine needs envs\Kratos\Library\bin; the TACS
  script runs on a kept job dir directly in WSL (~/micromamba/envs/tacs/bin/python structural_fea_tacs.py /mnt/c/...).
  For Matt's copy: refresh_snapshot.bat then run_aerotelic_snapshot.bat (the UE DLL was relinked against the new
  core; the TACS script changed).

### 2026-12-22 -- Spike proposal: a Galerkin (FEA-style) Morino panel code on triangles, P1 source / P2 doublet, adjoint

Matt: "I want to create a spike ... a better, faster adjoint enabled code ... an FEA approach implementing a
Dirichlet boundary condition (Morino etc) over triangles. The source terms are represented using linear basis
functions, while the doublet terms are represented as quadratic basis functions. Propose a set of steps."
PROPOSED (no code; awaiting his go). Why it suits an adjoint: in Galerkin form the free term is exactly 1/2 the P2
mass matrix (the interior solid angle at vertices/creases has zero measure -- no control-point offset, no corner
solid angles; MachLine's 12% offset sensitivity disappears by construction); the velocity is the element gradient of
a C0 quadratic (no neighbour fit, no rank-1 fallback, no speed cap); the matrix block of a (test, source) element
pair depends on <= 6 vertices, so lambda^T dA/dX mu over ALL vertex coordinates costs ~20 forward assemblies with
Dual<18> on the pair kernel -- O(N^2) with a fixed constant vs MachLine adjoint-dev's ~N^2.8.
CAUTIONS stated: P2 on a closed surface has ~4V unknowns (E ~ 3V) = 4x MachLine, 2x in-house on the same mesh;
fused my_drone (6,940 tris) -> ~14k unknowns, 1.5 GB dense; the gain must come from accuracy per unknown (coarser
mesh), hence a convergence gate before the adjoint work. Flat facets cap the order at O(h^2); the full P2 order
needs curved 6-node elements (mid-edge nodes on the loft) + Sauter-Schwab quadrature = stretch, not the spike.
Continuous P1 source is ambiguous at creases: clone source nodes along the TE and dihedral creases, normals from
the loft; keep the per-triangle constant source as a switch for comparison.
STEPS: (1) formulation note in core/docs (Morino & Kuo 1974; Morino Appl Mech Rev 1993; Gennaretti/Calcagno/
Zamboni/Morino Aeronaut J 1998 high-order BEM; Sauter & Schwab 2011; Steinbach 2008; Johnson CR-3079 app. D;
Graglia 1993 / Wilton 1984 closed forms as cross-checks); (2) spaces on top of the existing PlanWakes (edge table,
P2 numbering with TE clones, chain-end vertices shared so circulation -> 0 at tips, P1 source numbering with crease
clones); (3) pair kernel in double: outer Gauss on the test triangle x inner closed form from panel_integrals.hpp
(flat triangle = quad with repeated corner; it already does linear source + quadratic doublet, near-plane/perimeter
branches, QuadratureInfluence reference), far pairs by its multipole; checks: unit doublet reproduces tri_panel's
solid angle, unit source its edge-log integral, unit doublet on a closed body with zero source gives zero interior
potential; (4) dense assembly (ParallelFor), LU/GMRES reused, results poured into tripanel::Solution so every
consumer works + a richer nodal result; (5) GATE: sphere refinement sequence (error vs unknowns and vs seconds for
P0 in-house, MachLine, new), tri_panel_check cases, hershey AR20 (0.646/0.653), my_drone wing coarse (0.903/0.651)
and refined (0.823/0.799), fused BoolOp 1 (0.65/0.40) -- pass = beats P0 Cp error at equal unknowns and lands near
0.80 on the coarse my_drone wing; (6) adjoint: template the kernel + post-processing over T, tangent mode (Dual<1>)
first, then A^T lambda (transposed back-substitution added to DenseLU, or GMRES on A^T) and the Dual<18> pair loop;
functionals CF, CM, wake lift, Trefftz drag; checks: dot-product test, directional differences at two steps, MachLine
adjoint-dev vertex-by-vertex on the 418-vertex wing; timing on the airframe vs 575 s @ 889 vertices, target ~20
assemblies; (7) third column in wing_chain_check (no FD anywhere) + a backend tag for the Solver combo/commandlets;
(8) report table + Matt's aero-path decision (this is option (c) in a stronger form).
STRETCH (listed, not in the spike): curved P2 elements + Sauter-Schwab; adaptive near-singular quadrature for gaps
under a panel; float32 / H-matrix storage beyond ~10k unknowns.
Open at the end of the session: Matt's go on the spike (and which steps); the aero-path decision of 2026-12-12 still
pending; everything from 2026-12-12's list unchanged.

### 2026-12-22 (cont.) -- GO on the spike: steps 1-5 built, the gate run

Matt: "Get started on the development process. Execute steps all the way until the go/no-go gate identified in the
'Proposed steps'. Please implement the code such that it leverages multi-threaded execution." Before that he asked
for the precise definition of the source and doublet distributions (answered: P2 Lagrange doublet with TE clones and
the wake's quadratic jump, P1 source per vertex and smooth patch with the facet-constant switch, the Galerkin
equation with the half-mass free term) and "what is the integral of the source over the body?" (zero; exact to
round-off for the facet constant by the vector-area identity, O((h/R)^2) for the vertex-sampled P1, hence the
reported Q_h and the uniform shift / L2-projection options).
BUILT (core only, all multi-threaded through ParallelFor): docs/galerkin_panel_formulation.md (the note, now with a
findings section), include/aerotelic/galerkin_panel.hpp + src/galerkin_panel.cpp (PlanWakes-based preparation, fan
components for the TE clones and the source patches, the lean flat-polygon kernel of section 4 + Johnson's far
field, per-element row blocks scattered under a mutex per unknown, LU/GMRES copies, results poured into
tripanel::Solution + nodal mu), tests/galerkin_panel_check.cpp (45 checks, green), tests/galerkin_gate.cpp (the
tables; runs MachLine when present), tests/galerkin_probe.cpp (scratch: lifting-wing diagnostics, ellipsoids).
TWO BUGS found and fixed on the way, both in the OUTER quadrature choice: a one-point rule for far pairs (a P2
vertex function integrates to zero; the rule returns -A/9 -> icosphere mu 0.067 off), and the pair classification
by centroid distance / sqrt(area) (a 400 m wake quad's centroid is far while its edge touches the TE triangles ->
half the lift, erratic circulation; slivers' touching neighbours misclassified -> lift drifting down with
refinement). Now: distance to the source polygon in units of the test element's EXTENT; degree 2 as the floor.
NUMBERS (the doc's section 6 has the full tables): kernel = Johnson to 1e-16; unit-doublet identity 6e-4; sphere
ico3 Cp rms 0.0063 (P2) vs 0.0076 (P0) vs 0.0119 (MachLine), orders 1.76 vs 1.45; loft sphere 0.0068 vs 0.0208 at
0.004 tolerance but equal (0.011) at 0.001 and the P2 max error sits on the pole needles; trapezoid wing 20x48 C_L
0.3706 pressures / 0.3723 wake vs Johnson 0.3737 (P0 0.3657/0.3609), 40x96 0.3751; flapped 0.4109 vs 0.4125;
Hershey AR20 0.6809/0.6828 vs P0 0.6659/0.6816 vs MachLine 0.6127; my_drone wing project grid (410 tris) 0.7205/
0.7341 vs P0 0.8278/0.9244 vs MachLine 0.4467; my_drone 44x70 (half+image) 0.8469/0.8551 vs P0 0.8237/0.8271 vs
MachLine 0.7988 (Cp -23294 locally); T-tail circulation 0.2771 vs P0 0.2817, plane on == off. Cost on the 12.9k-
unknown my_drone half wing: 9 s (assembly 3.2, Jacobi-GMRES 286 iterations 5.8) vs P0 0.8 s vs MachLine 12.9 s.
GATE VERDICT (mine, for Matt to rule on): the code is correct and converges (pressure and wake lifts agree to
0.5%, Johnson to 0.4%, refinement-stable), the potential is consistently more accurate than the constant panels',
the Cp is 3x better on the application's coarse loft meshes and equal at fine ones (flat facets cap the order, as
warned), and per UNKNOWN the uniform-icosphere comparison goes to the constant panels. The "near 0.80 on the coarse
my_drone wing" criterion is met by no code on that 410-triangle grid. Not run: the fused BoolOp 1 airframe (needs
the application; the MachLine job folders were cleared).
OPEN / known artefacts: GMRES iteration count (a mass-matrix preconditioner); needle triangles capped at 4 V and
reported with the area fraction; one T-tail seam triangle Cp -6.8 (P0 -0.2); zero-incidence bias C_L -0.0026;
assembly ~30x the constant panels' per triangle; no adjoint yet (the kernel has no heap or value branches beyond
the on-plane flag and the log's three forms, ready to template); the app's Solver combo not wired (backend tag).
Suites: galerkin_panel_check 45/45. tri_panel.cpp and the other core files untouched; the UE side untouched.

### 2026-12-22 (later) -- Step 6: the discrete adjoint of the Galerkin panel code

Matt: "Proceed to step 6".
BUILT (core): galerkin::Adjoint(bodies, V, options, &forward, &debug) -> Sensitivity: dJ/dX per prepared-mesh vertex
for CFx/y/z, CMx/y/z and the wake lift. The kernel of sections 3-4 is now ONE template over the scalar (the forward
runs it on doubles, the adjoint on Dual<12> = a source triangle's 9 corner coordinates + the field point's 3, Dual<9>
for wake quads), with my own flat-panel multipole far field in T (equals Johnson's to 1e-19) so forward and adjoint
are the identical discretisation. Per pair and point the dual E_q = sum_b g_b mu_b + sum_c pot_c sig_c, contracted
against every functional's lambda at once (one evaluation serves all seven); the point's slots scatter to the test
corners by the barycentrics, the weight by dA_i; mass term via dA; source values' own dependence (patch/facet
normals, images, the net-flux shift) chained in closed form; loads' dJ/dX and dJ/dmu by Dual<15> per element;
transposed solve on the kept LU (permutation stored) or GMRES on the matrix transposed in place; per-thread
accumulators keyed to the call. Frozen: rule per pair, far switch, on-plane flag, cap, wake offsets and length,
patches, TE matching. Debug plumbing: lambda, explicit/pair/matrix/mass terms, a tangent assembly dA/dX.v.
TWO BUGS found by the checks: (1) the on-plane doublet used sign(h)|Omega| which has no derivative at h = 0 ->
coplanar tip-cap pairs lost -> 0.5% of the wing's lift derivative; now the smooth signed Van Oosterom solid angle
(zero only for the self pair). (2) The 6x6 Gauss-Jordan inverse of the nodal map skipped a row operation when the
pivot-column entry's VALUE was exactly 0 -- over duals that drops the derivative; symmetric meshes have exact
zeros (icosphere, tetrahedron) and the loft wing does not, hence 4% on the icosahedron and nothing on the wing.
Found by differencing the assembled matrix entry by entry against the tangent assembly (the kernel, the nodal map
and the neighbour-point cases had all passed in isolation; the sum over the six nodal functions matched while the
split did not -> the map).
CHECKS: galerkin_panel_check 83/83 (`adjoint` argument runs section 8 alone): kernel rows and nodal influences by
duals vs differences of the double path 3e-11 (off/on/below the panel, neighbour points, self, every assembly
point of a tetrahedron); tangent dA.v vs differenced matrix entry by entry 5e-10 of 2.7 (icosahedron), 5e-9 of 4.2
(icosphere); dJ/dX.v vs central differences of complete solves at two steps with ONE rule for every pair and no far
field (the distance thresholds make J piecewise smooth; Options::uniform_rule): 2e-9 on the closed bodies (P1/P0
sources, shift on/off), 1e-5..4e-5 on an 1841-unknown wing with wake and clones (LU and GMRES identical; the rest
is the frozen wake length, now fixed in the check). With the production rules the adjoint differs from a
difference across the thresholds' jumps by up to 10% on the small functionals, 0.3% on the lift.
COST (galerkin_gate --adjoint, 16 threads, 7 functionals): trapezoid 20x48 tip-to-tip 11,961 unknowns: forward
5.1 s, adjoint 65 s (pair loop 20 s, 7 transposed GMRES 40 s at 355 it) = 12.7 forward solves; my_drone 44x70 half
+ image 12,897 unknowns: forward 7.3 s, adjoint 76 s = 10.5 forward solves. The transposed solves dominate -> the
mass-matrix preconditioner is the lever (would halve it). MachLine adjoint-dev on the 500-vertex coarse wing: 115 s
vs our 1.2 s; forces 13% apart on that coarse cambered wing (Cz 1.863 vs 2.113), per-vertex dCFz/dX correlation
0.88, rms ratio 2.2 (discretisation-specific; the design-direction comparison is step 7); translation identity
sum dCFz/dz = 2e-12 (ours) vs -2e-5 (MachLine). GOTCHA: a sampled TE polyline matches NO edge of a twisted wing
(curved TE: edge midpoints 1e-3 off the chords) -> use BuildAeroMesh's polylines through the vertices.
OPEN: step 7 (third column in wing_chain_check: AD Jacobian x this adjoint; backend tag), the cut-at-plane
vertices' chain rule (dJ/dX is per PREPARED vertex), the Trefftz drag functional, the preconditioner, the
piecewise-smooth rule choice (a smooth blend between rules would make J C1).

### 2026-12-22 (later still) -- Step 7: the chain and the backend tag

Matt: "Go on step 7".
BUILT: (1) core/tests/wing_chain_check.cpp section 4: the geometry chain (WingMeshSensitivity -> mirror ->
MeshBooleanDerivative) dotted with galerkin::Adjoint's dCF/dX, against rebuilt and directional central differences
of complete Galerkin solves for span / root chord / tip chord / sweep / a twist pole. With one rule per pair and no
far field: 1e-6 relative on all five (sweep 4e-5), 19/19; the adjoint for seven functionals 0.8 s vs the forward
1.1 s (1701 unknowns). With the PRODUCTION rules: 1% off on span/chords, 18% on the tiny sweep derivative -- the
distance thresholds and the far-field switch make J piecewise smooth, the differences straddle the jumps, the
adjoint is the slope between them. TO DO before the optimiser: a C1 blend of the rules across each threshold (~10%
more kernel evaluations). Gotcha: a twisted wing's sampled TE polyline needs tolerance ~4e-3 (chord midpoints of the
curved edge) or the aero copy's own polylines.
(2) UE: EAeroBackend::Galerkin = 2 (AerotelicAeroTrim.h), AeroBackendName, SolveOptions tag = enum value,
SolveCaseNow dispatches tag 2 -> galerkin::Solve(...).solution; the document subsystem's Get/SetAeroBackend carry
tag 2 and AEROTELIC_AERO_BACKEND=galerkin; the Panel dialog's Solver combo has the third entry + tooltip. Editor
build green (140 s, 110 actions; Matt's session did not block it). Headless smoke: AerotelicMeasure on
hershey_bar.yaml "Wing 1", alpha 4, the project's grid, half + image: Galerkin 3,597 unknowns C_L 0.6925 / wake
0.6940, CL_alpha 5.73/rad, 11.1 s; in-house 1,750 unknowns 0.6456 / 0.6629, 5.25/rad, 4.2 s (lifting line AR 20:
5.71). run_tests.bat (Document / RealProject / Licence): result in the entry below / the commit.
For Matt's copy: refresh_snapshot.bat then run_aerotelic_snapshot.bat (the UE DLL changed: the Solver combo).
OPEN: the rule blend (C1 J), the Trefftz drag functional, the cut-at-plane chain rule, the mass-matrix
preconditioner, the optimiser driver (single-level SQP over the optimisation YAML's variables) that consumes
dJ/dp = sum dJ/dX . dX/dp -- the adjoint is not reachable from the application yet.

### 2026-12-23 -- the remaining open items: blend, preconditioner, Trefftz drag, cut chain rule, the adjoint from the application

Matt: "Finish the remaining open items identified above" + "implement the second proposal (the uniform source offset)
unless it has already been implemented". The offset WAS already in (Options::zero_net_source, default on, the
shift -Q/S on every corner value, its derivative in the adjoint); now demonstrated by a check: half wing net source
Q/(V S) 9.3e-4 before the shift, 3e-18 after.
BUILT (core, galerkin_panel.hpp/.cpp):
(1) C1 RULE BLEND: smoothstep over +-blend_width (0.15) of each distance threshold (2/6/20) and of the far switch;
both rules integrated in the band, weights (1-w, w) and their derivative (Dual<21>) in the adjoint. Production-rule
adjoint vs FD: 1.6e-6 (was 1-18% across the jumps); chain check with production rules 1e-8 on span/chords/sweep/
twist for CFz, CFx AND dCDi/dp (24/24). Pair loop ~+30% (27 vs 20 s trapezoid 12k; 41 vs 33 s my_drone wing).
(2) MASS-MATRIX PRECONDITIONER P = (-M/2)^-1, M the consistent P2 mass in CSR; inner CG inexact (1e-3, 30 steps)
inside FLEXIBLE GMRES (Z vectors kept; an exact inner solve costs as much as the dense matvec per step). HONEST
RESULT: sphere 7 vs 20 Jacobi iterations (compact K), but on a THIN WING the double layer's +-1/2 jump keeps K's
spectrum wide: half wing 186 vs 240, tip-to-tip 182 vs 240 (-21% solve time, 3.3 vs 4.2 s); adjoint solves
trapezoid 280 vs 355 it (36.5 vs 39.6 s), my_drone wing 381 vs 508 it (36.5 s, no time gain). NOT the halving
predicted; a thin-body preconditioner needs the near field (later). galerkin_probe --precond sweeps settings.
(3) TREFFTZ-PLANE INDUCED DRAG: C_Di = -1/(2 pi V^2 S) INT INT kappa kappa' ln|r-r'| over the strips' traces,
kappa = sigma dGamma/ds (sigma from the shedding sense, images opposite), inner integral closed form (2-D linear
source panel), outer GL 4x6; elliptic loading = CL^2/(pi AR) to 2.2e-3; trapezoid wing 0.00414 vs ideal 0.00397
(e 0.96); the 8th adjoint functional CDi_trefftz (Dual<18>): adjoint 1e-6, through the chain 1e-7.
(4) CUT-AT-PLANE CHAIN RULE: CutMeshByPlanes records per prepared vertex identity / crossing (lerp, t = d_a/(d_a-d_b))
/ snapped (y frozen; EVERY vertex within the snap distance flagged, the ones already on the plane too -- the
perturbed solve snaps them -- that was a 3.73 vs 1.42 mismatch); Sensitivity::d_input_vertex. Wing cut at the plane
1.7e-7 on all 8 functionals; icosphere sliced through triangles (48 crossings) 2e-8. galerkin_panel_check 92/92,
wing_chain_check 36/36.
(5) THE ADJOINT FROM THE APPLICATION. Core: WingAeroMeshSensitivity differentiates the AERO COPY itself --
BuildAeroMesh exposes its loft grid (AeroLoftInfo: rings/stations/parameters, root bay end, port reflection map)
and its sealed-section closure (AeroSection2DFunction); with the grid asked for the aero copy is ALWAYS the explicit
loft (without flaps the same surface as the viewport body, not the same triangles). Ring vertices = planform
placement of the frozen 2-D point in duals; root-bay vertices = frozen blend of the derived section and the bay's
end section; port vertices = source row with y negated; snapped-to-plane vertices dy = 0. wing_ad_check section 5:
half / symmetric NURBS wing with a root bay + flap at 0 / flap at 10 deg vs central differences of BuildAeroMesh:
1e-9 (the deflected flap's hinge is read off the PLAN VIEW the twist turns -> frozen, 6e-4 on the twist pole,
noted). 64/64. UE: FSetup::bGradient -> BuildCase keeps FGradientPiece (entity, placement, model-space aero copy,
placed body) and FGradientFuseStep (both operands as the boolean took them, nudged or not, + MeshBooleanProvenance)
per fused body. NEW AerotelicGradient commandlet (-Optimization=<opt yaml> -Out= [-GradientProject=] [-Alpha=]
[-Beta=] [-WakeChords=] [-Entities=] [-MomentReference=] [-NoFuse]): reads the optimisation YAML, takes every
entities[name=<wing>].model.planform.<p> variable (thicknesses -> "inner sizing"; placements/others -> "not
differentiated yet", listed), builds the case with the records, galerkin::Adjoint (Galerkin backend forced),
planform Jacobian per wing placed/reflected (affine: placed(x+d) - placed(x)), composed through the fuse steps by
MeshBooleanDerivative, contracted with d_input_vertex -> result.json: functionals CFx..CMz, CL_wake, CDi_trefftz +
wind-axis CL, CD_pressure, CY, C_roll, Cm, Cn with value + gradient row; variables with values/support; notes.
NEW ue/tools/galerkin_gradient_opt.py: SLSQP over those variables (file bounds, scaled), --objective (default
CDi_trefftz), --maximize, --constraint "CL_wake>=0.45" (repeatable), one headless UE run per evaluation on a project
copy (range_opt's path grammar), history.json / best_project.yaml / summary.json, --fd-check <var> = the end-to-end
check against central differences of complete evaluations. Editor build green (73 s).
HEADLESS RUNS: hershey_bar (new Projects/hershey_bar_gradient.yaml: span, chords, two twist poles + a placement var
to show "unsupported"): 3,074 unknowns, 75 s (forward 10 s, adjoint 65 s), dCL/d(semi_span) 0.082, dCDi/d(root_chord)
0.0085. my_drone with my_drone_opt10/optimization.yaml (51 variables: 13 planform of Wing/HT/VT get gradients, 36
thicknesses + 2 anchors + fuselage length listed as unsupported): ONE fused body of 11 pieces (10 fuse steps),
12,455 unknowns, 159 s (forward 15 s, adjoint 139 s at 337 it, geometry chain 0.1 s), 3 wings differentiated,
Wing's root bay to eta 0.0035 (frozen end), dCDi/d(semi_span) -0.77, dCL/d(semi_span) 0.70.
FD CHECKS (driver --fd-check, central differences of complete UE evaluations): hershey twist pole [0][1]: all 14
functionals to 1.7e-6. Hershey ROOT CHORD: 30% low (CFz adjoint 0.38 vs difference 0.55 at h 1.5e-3) -- also in a
core-only replica (galerkin_probe --project/--entity/--dparam/--scan: plane on/off, uniform rules, crease 10/60 all
the same) while h 1e-4/1e-5 matched to 1e-8 => a JUMP of 2e-4 in CFz between +1e-4 and +2e-4 with every count
unchanged and vertices linear to 2e-13: the movers were PAIRS of adjacent root-strip triangles with +-0.09 Cp =
quads whose DIAGONAL flipped (the loft splits quads along the shorter/Delaunay diagonal, a function of the
coordinates). FIX: LoftOptions::fixed_diagonals (mesh.hpp; on for the aero copy whenever its loft grid is asked
for = the gradient path): root/tip chord now 5e-8 / 3e-7 at h 1e-3. Tried first and REJECTED: a C1 soft speed cap
(the capped needles face +-y, never touched CFz, and a differentiable cap poured their 1/height velocity gradient
into CFy/CMz). my_drone semi_span FD: the fuse's unknown count changed across +-3e-4 (12,451 vs 12,459) so that
difference is across a combinatorial flip and not a check; the twist-type columns are the ones to trust there.
The fixed diagonal's price: on my_drone's grid CDi 0.0621 -> 0.0733, unknowns 12,455 -> 12,464 (same surface,
a worse triangulation on the sheared strips; a measure of that grid's distance from convergence). Also: the
end-to-end FD of a CHORD variable includes S_ref and L_ref (hence the wake length) moving with the planform,
which the gradient rows do not differentiate -> the commandlet gained -ReferenceArea= / -ReferenceLength= and the
driver holds the baseline's references for every evaluation (CL = force per q over one constant area). With both
fixes the Hershey ROOT CHORD column matches central differences of complete UE evaluations to 8e-6 on all 14
functionals at h 1.5e-3 (CFz 0.380459 vs 0.380457). On my_drone's fused airframe NO end-to-end difference is a
check: the unknown count changes at +-0.02 deg (12,464/12,472) and still at +-0.002 deg (12,464/12,468) of a twist
pole -- the fuse's combinatorics (seams, slivers, the nudge) flip at every step tried, and the 6% "disagreement"
on CL is that flip, not the chain (whose pieces are verified separately: the boolean provenance derivative in
mesh_boolean_ad_check, the adjoint, and the whole composition on the single-piece Hershey bar). A fused airframe
needs a fuse whose combinatorics is frozen across a design step before its gradient can be checked by
differences -- or trusted by a line search.
Re-verified after the fix: galerkin_panel_check 92/92, wing_ad_check 64/64, wing_chain_check 36/36,
wing_fixture 1756, flap_mesh 101, mesh_check, tri_panel 60, mesh_cut 22, wing_measure 64, wing_structure 69,
mesh_boolean_ad 33, aero_trim 42, wing_panels 42; UE run_tests: Document 386/3 (the 3 = the known TACS coarse
Tri3Shell beam), RealProject 47/0, Licence 42/0.
NOT DONE / OPEN: S_ref's own derivative (coefficients at the FIXED reference area; multiply by S_ref for F/q), no
trim (alpha fixed; use a CL constraint), placement/anchor and non-wing variables, the TACS structural chain and
coupling (stays with range_opt.py), a thin-body preconditioner, the deflected flap's cut, the wake routing and
other frozen pieces of the forward.
For Matt's copy: refresh_snapshot.bat then run_aerotelic_snapshot.bat (the UE DLL changed: AeroTrim + commandlet).

### 2026-12-23 (later) -- the first SLSQP run on the adjoint gradient (wing alone)

Matt: "Do the SLSQP run on the wing-alone case." Hershey bar, galerkin_gradient_opt.py: minimise CDi_trefftz s.t.
CL_wake >= 0.7296 (the baseline), span HELD (free, the minimum is the span bound), variables root chord, tip chord,
twist poles [0][1] and [1][1], S_ref 20 / L_ref 1 held, alpha 4. SLSQP converged in 5 iterations (6 evaluations,
~77 s each, 6.5 min): CDi 0.0085630 -> 0.0085466 (-0.19%), CL_wake held to 1e-5, root chord 1.000 -> 1.017, tip
chord 1.000 -> 0.950, root twist 3.97 -> 4.32 deg, mid pole 3.99 -> 3.82 deg (loading moved inboard: a little
taper, washout). Why so little: the ideal is CL^2/(pi AR) = 0.008472, so the baseline's e = 0.989 already and only
1.1% was available; the Hershey bar's twist law (3.97 deg to the 0.9999 pole, 0 at the tip) is near-elliptic in
effect. The loop itself did what it should: monotone descent, constraint active, exit mode 0, no line-search
noise (the frozen diagonals). Driver fix: the best-feasible filter used 1e-9 and rejected the converged point
(CL 0.729595 vs 0.7296) -> tolerance 1e-5 relative. Run folder devel_1\aerotelic_opt\gradient\hershey_opt1.

### 2026-12-23 (afternoon) -- Matt's formulation of the design loop; the session STALLED (credit balance) mid-run

Matt: "3. Trim - we need a constraint on My about the Cg - the penalty associated with attempting to trim a vehicle
every step is not worth it (at this point). 4. Reference area - ... pose an optimization that has a constraint on
lift in dimensional units (lbf or Newtons) not some non-dimensional coefficient. Otherwise lets start on the
gradient driven design loop."
BUILT (commit 1725996): commandlet -Speed= / -Density= -> q and the DIMENSIONAL functionals Lift_N, Lift_wake_N,
Drag_pressure_N, Drag_induced_N, My_Nm (about -MomentReference=x,y,z or =cg, the mass report's centre), each with
its gradient row (the coefficient rows scaled); the mass report of the chosen entities every run (weight_n,
mass_centre); driver --speed/--moment-reference cg/--hold. Two defects found: FParse::Value truncates a
comma-separated switch (the tailplane silently dropped out of -Entities=Wing,HT) and reads "32.992235" as 32 ->
bShouldStopOnSeparator=false and Atod by hand; the mass report counted a boolean AND its operands (34.8 -> 29.6 kg).
BASELINE NUMBERS: my_drone fused airframe 29.60 kg = 290.3 N, CG (0.1406, 0.006, 0.063) m (the 20 kg "Misc" mass
at x = -0.08 and four 1 kg motors at x = -0.33 / +0.63 dominate); cruise 32.99 m/s EAS, q = 666.7 Pa. Wing + HT
alone (the fused airframe's combinatorics flip at every step, so the loop panels the two wings; 2,764 unknowns,
~110-160 s per evaluation of which the adjoint is 3 s and the rest Unreal start-up + project build): Lift_N 673,
Lift_wake_N 684, Drag_induced_N 23.68, My_Nm about the CG -453 (the HT at root twist +6.8 deg LIFTS; the x-aft
convention: nose up positive). Tailplane root-twist FD check 1.1e-7 on all 19 functionals.
TWO LOOP ATTEMPTS, BOTH FAILED (run folders my_drone_loop1 / my_drone_loop2): minimise Drag_induced_N s.t.
Lift_wake_N >= 290.292, -3 <= My_Nm <= 3, spans held, 10 variables (wing TE poles x3 + twist x3, HT TE x2 + twist
x2). loop1: SLSQP's first full step drove the HT tip TE pole to the bound -> negative chord -> abort. loop2 (a
move limit of 10% of the range per round): round 1 moved every variable to the box corner, then evaluated THE
SAME point 14 times (differences in the 9th digit; the cache keyed to 15 digits) and exited with mode 8 "positive
directional derivative" -- the My band is unreachable inside one box and SLSQP has no elastic mode; round 2's
first step put the HT tip TE pole (0.076 after round 1) below the LE curve's tip value -> negative chord -> abort.
AND the GRID CHANGED between evaluations: 2,660 -> 4,568 panels (the aero copy's error-driven refinement sizes
the grid from the geometry: DisplayTolerance is 0.15% of the body's diagonal, stations are added where strips
sag), so the 8.35 N "drag" of the corner was on a different discretisation from the baseline's 23.68 N.
The session ran out of credit while reading loop2's log; the diagnosis above is from the next session.

### 2026-12-23 (evening, resumed session) -- the loop made to work: frozen grid, elastic constraints, back-off

Resumed from the stall (the user: "inspect the logs, identify where the agent stopped, and resume").
BUILT:
(1) PRESCRIBED AERO GRID (core): AeroLoftGrid {u, v} in wing_model.hpp; BuildAeroMesh(..., frozen) lofts exactly
    those stations and ring parameters with the refinement off (tolerance 1e30, max_aspect 0, no structured grid,
    fixed diagonals; the root bay's end still scanned for the blend but not seeded); WingAeroMeshSensitivity passes
    it through. UE: FSetup::FrozenGrids (by entity name), FGradientPiece::Grid, BuildCase builds on it; the
    commandlet writes every wing's grid to result.json ("grids") and takes -Grid=<a baseline's result.json>. The
    driver freezes to the baseline's grids by default (--no-freeze-grid). The mirror closure of the ring
    parameters is idempotent on a closed set (mesh.cpp: "already matched" within 1e-9), so the frozen v passes
    through unchanged. wing_ad_check 64/64, wing_fixture 1756, flap_mesh 101.
(2) DRIVER (galerkin_gradient_opt.py): ELASTIC constraints g_k/c_k + s_k >= 0, s_k >= 0, rho sum s_k on the
    objective (rho = --penalty 10 x |J0|; c_k = max(|bound|, baseline violation)) -- the L1 exact penalty: an
    infeasible start is reduced as far as the box allows, and once feasible the penalty is inactive (rho above the
    multipliers: dD/dL ~ 2D/L ~ 0.07 N/N x 290 = 20 N << 240 N); the slacks start at the baseline's violation so
    SLSQP's first QP is consistent. Cache keyed to 1e-9 of each variable's range. A BuildFailure (ok = false)
    ends the round, which restarts from the same centre with the move limit halved (at most 4 halvings). A
    variable bounded below by zero moves at most half its value per round. Rounds stop when a round moves < 10%
    of its box AND the point is feasible. summary.json: rounds, best, least_infeasible; the FD check now prints
    the unknown count of fd_plus/fd_minus against the baseline's and flags a changed grid.
    tests/test_galerkin_gradient_opt_loop.py: the loop on a quadratic model with a fake commandlet -- infeasible
    start to the constrained minimum (2, 3) in 6 model calls; the back-off through 3 halvings.
(3) HARVEST-AND-PRESCRIBE: the first frozen FD check (my_drone_wt_fd3) had fd_plus = fd_minus = 2,831 unknowns
    against the baseline's 2,764 -- the Wing's prescribed build gained one ring parameter (27 -> 28): a refined
    ring set is closed under the airfoil's mirror map only APPROXIMATELY (the closure snaps points onto their
    twins), so re-closing the prescribed set adds a point. Now the mirror closure is off on a prescribed grid and
    the commandlet, without -Grid=, builds once refined to harvest the grids and then builds and solves on them
    (-NoFreezeGrid for the refined build itself), so a baseline's grids reproduce its own mesh. Verified
    (my_drone_wt_fd4, HT tip TE pole, h 1e-3): 2,764 = 2,764 = 2,764 unknowns, baseline CDi 0.0270723 identical
    to the refined build's, adjoint vs central differences 6e-6 on all 19 functionals (2e-3 with the grid
    drifting). Committed as 8385250.
THE LOOP RELAUNCHED 14:20 (my_drone_loop3, detached): same posing as loop2 (Drag_induced_N min, Lift_wake_N >=
290.292, -3 <= My_Nm <= 3, spans held, 10 variables), --move-limit 0.2 --rounds 8 --max-iter 15 --ftol 1e-5 with
the new driver.
RESULT (rounds 1-4, 48 evaluations, 2 h 8 min; the loop kept running detached into rounds 5-8 -- summary.json /
history.json in my_drone_loop3 when it ends): the MECHANICS WORK -- 2,764 unknowns on every evaluation, no
repeated points, no build failures, every round "terminated successfully" at the box edge (round 4 at the
iteration limit), the elastic penalty reduced the moment violation monotonically -453 -> -163 -> -114 -> -61 ->
-3.0 N m while the lift sat on 290.292 N from round 1 on; feasible (to 2.5e-6 of the scale) at the end of round 4:
Drag_induced_N 8.172 N (baseline 23.68 at 673 N of lift; the ideal for 290 N over the 3.11 m span is L^2/(pi q b^2)
= 4.15 N, so the TRIM DOWNLOAD DOUBLES the induced drag of this far-forward-CG configuration -- a real design
message). THE DESIGN IS DEGENERATE, as posed: wing TE poles 0.626/0.243/0.297 -> 0.138/0.100/0.044 m (the root
chord a fifth of the baseline, the tip 4 cm), wing twist poles -3.4/8.1/-2.0 -> 7.1/10 (bound)/6.0 deg, HT TE poles
0.238/0.176 -> 0.329/0.298 m (the tail GREW), HT twist 6.8/-4.8 -> -9.2/-9.1 deg. Why: (a) induced drag at fixed
lift and span is a function of the SPAN LOADING alone, so chord is a null direction of the objective; (b) with the
LE curve fixed at x = 0 a smaller TE pole moves the quarter-chord forward, toward the CG at x = 0.14 m (the wing
sits at x ~ 0.6-1.2 m, nose-heavy by ~0.67 m of lift arm at the baseline) -- the only planform lever on the moment
besides the tail's download; (c) potential flow has no stall, so a 4 cm chord at 10 deg of twist lifting 290 N is
"free". The half-the-value-per-round cap made the shrink gradual instead of a jump to the bound, nothing more.
WHAT THE POSING NEEDS (for Matt to rule on): a stall-margin constraint (section or wing CL <= ~1.0-1.2 at cruise,
or CL_max from the V-n data) and/or chord floors in the optimisation YAML; the wing's PLACEMENT (x) or the mass
model as variables -- the CG is the real reason the moment cannot close cheaply ("placement/anchor variables not
differentiated yet" is now the item that matters most); a structural tie (the TACS sizing's mass or a spar-depth
constraint) so a thin chord costs something. Evaluation cost is the other lever: 157 s per point of which the
adjoint is 3 s and the forward ~2 s -- Unreal start-up and the project build are ~95% (a persistent process or a
core-only evaluator would make a round a minute).
