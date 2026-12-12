# Geometry kernel survey for automatic differentiation (2026-12-11)

The gradient-based optimiser needs, for every mesh vertex x_i and every YAML
parameter p_k, the Jacobian dx_i/dp_k, to be dotted with the point sensitivities
dF/dx_i that MachLine's adjoint and TACS return. The Jacobian is to come from
forward-mode automatic differentiation (dual numbers) of our own geometry
kernel -- the spline utilities, the lofts, the boolean, the structure plans --
with every discrete decision frozen for the evaluation. This document records
what the kernel looks like along that path, what the solvers provide, and the
estimate. Nothing here is built yet. Line numbers are as of commit 94f16fd.

## 1. The shape of the path

Every vertex of every lofted body is produced by one expression, in
`TriangulateLoft` (`src/mesh.cpp:931-997`): `p = section(u_i, v_j)`, where
`section` is the body's `LoftSource::section` closure. Nothing else in the loft
creates a coordinate: strips, caps, zig-zag, welding and orphan removal are
index bookkeeping. So the path splits into

- a NARROW VALUE PATH: the section closure and what it calls (NURBS evaluation,
  airfoil blend, planform laws, placement), about 250 lines of mathematics for
  the wing; and
- a WIDE DECISION PATH: which (u, v) to evaluate at and how to connect the
  results -- error-driven station refinement, chordal refinement, mirror
  closure, aspect refinement, apex detection, bit-exact vertex sharing, ear
  clipping. About two lines of decision for every line of mathematics.

The AD design that follows: run the kernel once in `double` to fix every
decision (the station set, the ring parameter sets, the connectivity, the
boolean combinatorics, the rib rims), then re-evaluate only the value path in
`Dual<N>` at those frozen parameters. `MeshSpec::refine = false`
(`mesh.hpp:294-331`) already freezes the loft grid to the integer counts plus
the seeds, independent of the design variables.

## 2. OCCT

The mesh path is OCCT-free for every model. `BuildMesh`, `BuildMeshes`,
`BuildBodies` and `BuildAeroMesh` and their whole transitive closure
(`LoftStations`, `AirfoilAt`, `AirfoilCoordsToXyz`, `NurbsCurve::*`,
`Airfoil::*`, `SolveFlapCut`, `SectionLoop::*`, `TriangulateLoft*`,
`StripMesh`, `AssignLoftParameters`, the fuselage/nacelle/primitive/propeller
section closures) use no OCCT type. OCCT appears only in `BuildSolid`,
`SectionCurve`/`SectionWire`, `CowlSolid`, `SpinnerSolid`, `BladeSolid`,
`SkinSurface`, `ChevronCutters`, `Place` (solids) and `step_export.cpp`.
`mesh.cpp`, `mesh_boolean.cpp`, `mesh_cut.cpp`, `nurbs.cpp`, `airfoil.cpp`,
`section_cut.cpp`, `structure_plan.cpp`, `mat.hpp`, `vec3.hpp` have no OCCT
include at all. Two headers (`wing_model.hpp`, `nacelle_model.hpp`) drag OCCT
headers in for the solid declarations; a templated twin would move those
behind a forward declaration. One exception: a nacelle with `chevron_count > 0`
returns no mesh and the application tessellates the OCCT solid instead
(`AerotelicEntityActor.cpp:1563`); such a body is outside the AD scheme.

## 3. The value path, body by body

**Wing** (`wing_model.cpp`, `airfoil.cpp`, `nurbs.cpp`, `section_cut.cpp`).
Parameters -> `NurbsCurve::Create` (twist, dihedral, le, te) and
`Airfoil::FromCurve` per section. Per station s: `AirfoilAt(s)` =
`Airfoil::Blend(lo, hi, w)` after `MakeCommonKnots` (Boehm knot insertion;
the blend is linear in eta between user sections, a true ruled surface). Per
(s, v): the chordwise parameter t = v (plain), or `ParamMap::Forward(v)`
through the structure anchors (a piecewise-linear map whose breakpoints come
from `Airfoil::ParameterAtX`), or `SectionLoop::Points` in a flap pocket;
then `NurbsCurve::Evaluate(t)` (Piegl-Tiller span + basis + perspective
divide), optional `DeflectAboutHinge`, then `Planform::AirfoilCoordsToXyz`:
dihedral curve value and derivative for the spine frame, chord law
(linear / `ChordAt` / `XTe - XLe`, the NURBS case through `ValueAtEta` and
`Inverse`), twist, `AirfoilToCrossSection` (scale, rotate, place). Coordinate
arithmetic outside the closure: the root-bay ruled blend, the symmetry snap
`v.y = 0`, reflection, the stringer inward foot, `StripMesh`, the TE polyline
midpoint.

**Fuselage** (`fuselage_model.cpp:73-91, 171, 280-294`): five planar guide
curves give (z_top, z_bot, y_half, rho_upper, rho_lower) at a length fraction;
the section is four rational-quadratic conic arcs. Smooth in `length` and all
poles, except that the curves are read through `NurbsCurve::ZAtEta`
(`nurbs.cpp:277-288`), which is `Sample(200)` plus linear interpolation -- a
200-segment piecewise-linear interpolant, C0 only. Clamps on rho and y_half,
a quadrant selector, and a 1e-9 apex threshold that changes topology.

**Nacelle** (`nacelle_model.cpp:535-557`): the lip ring scaled by the side
curve's radius at x; exact periodic NURBS evaluation of the lip, but the side
curve is inverted in x by a 60-step bisection (`side_at_x`) whose derivative
is zero under naive AD and must come from the implicit function theorem.

**Lofted nacelle** (`lofted_nacelle_model.cpp:777-803`): Bernstein blend of
the guide rings' curves, radially offset by the skin curves, lifted by the
centreline; the blend weights invert a table (`BlendWeights`, piecewise
linear) and the skins go through `ZAtEta` again.

**Primitive** (`primitive_model.cpp:152-187, 295-336`): the revolution shape
evaluates `rev_curve` exactly ((x, r) = ((p0 - 1/2) L, max(p1, 0) L)), with
end discs switched on a 1e-9 radius threshold; sphere analytic; cylinder and
box are closed forms whose point counts are integer functions of the sizes
unless `MeshSpec` fixes them. `SetRevolutionCurve` clamps pole radii to >= 0
(zero gradient below the axis).

**Propeller** (`propeller_model.cpp:319-383`): spinner = exact profile
revolution; blades = `WingModel::BuildMesh` restricted to [hub_radius, 1]
then rotated and copied. No structure plan (not an anchor source).

**Placement** (`mesh.cpp:170-177` via `AerotelicMeshing::PlaceMesh`): an
affine map R s x + t per vertex, smooth; mirror = reflection about a plane.
The (u, v) surface anchor (`AerotelicDocumentSubsystem.cpp:2007-2061`) is
resolved BEFORE placement into the translation by barycentric interpolation
over the source body's triangles in the (vertex_u, vertex_v) chart, with a
nearest-vertex fallback and a per-axis mask: piecewise smooth, C0 across
triangle edges, and a derivative of the mesh rather than of the surface. For
AD it should be re-expressed through the source's section closure at the
anchor's (u, v), which is the analytic point the chart approximates.

## 4. The decision path (frozen per evaluation)

Wing: `RequirePositiveChord` (2000-point scan), `LoftStations` (user
sections, kink, crease brackets widened against `FoldMargin`, error-driven
`RefineStations` to `kMaxStations = 300`, merge at 1e-3, fold-avoidance
filter that can throw), `RibStations`, the near-rib drop at 0.01, the
foot-separation clip (1000-point scan), piece boundaries (`bay_end` from a
2000-point scan), the anchor ordering sort (`wing_model.cpp:1506`, throws on
a 1e-9 tie), `ParamMap` monotonicity, flap `deflection` clamps, the TE
snapping to the mesh (401 samples, sort by arc length). Loft: `SortedUnique`
at 1e-12, `EnsureMinimum`, `RefineChordal` (probes at 0.25/0.5/0.75, sort by
error, `max_v = 1200`), `ring_vs_at` with the mirror closure (snap-or-insert
at half the local gap), `aspect_refine` (64 rounds), apex detection,
intra-ring aliasing, cross-ring sharing by bit-exact `PosKey`, zig-zag strip
choice (`QuadConvex`, `DiagonalDelaunay`), ear-clipping caps,
`FlipIfInsideOut`. Fuselage/lofted nacelle: `StationFracs` adaptive bisection
to 200 stations. All of these consume `Value()` of dual coordinates and stay
in `double`.

Two decisions deserve a design answer rather than a freeze: (a) the symmetry
snap `v.y = 0.0` (`wing_model.cpp:1641, 2093`) and the exact-equality tests
on it zero dy/dp at the root ring of a symmetric wing with root dihedral; (b)
the bit-exact `PosKey` merge (`mesh.cpp:919-985`) can merge two vertices that
coincide in position but would have different derivatives.

## 5. The boolean

`mesh_boolean.cpp` keeps every coordinate in one `VertexTable::points`
array (`:54-90`); every triangle anywhere is a triple of indices into it. The
output vertex list is the compaction of that table (`:1526-1531`, the `remap`
array is exactly output index -> table id). At fixed combinatorics, with
`refine_min_angle_deg == 0` (the default), every output coordinate is one of
three smooth rational formulas of operand vertices:

1. an operand vertex, unchanged (`:1244-1245`);
2. a seam point `V = V_u + (V_v - V_u) d_u / (d_u - d_v)` (`Intersector::Crossing`,
   `:535-557`), with d the signed volume of the OTHER body's plane-
   representative triangle against the edge endpoints -- a rational function
   of five operand vertices (the representative triangle, not the triangle
   actually hit, is what to record; `PlaneRepresentatives` `:480-508`);
3. a constrained sub-edge midpoint `(P_u + P_v) / 2` (`SubEdgeSplits::Split`,
   `:738-745`), recursive on types 1-3.

The Delaunay re-triangulation (`CutTriangle`, `:782-988`) connects existing
points only; classification selects pieces; the seam-sliver pass (`SeamPass`,
`:994-1191`) collapses by index rewriting and flips edges and never moves a
vertex. The exact predicates (`orient3d`, `orient2d`, `incircle`) decide
combinatorics only; the one place their numeric value enters a coordinate is
the ratio `d_u/(d_u - d_v)`, which a plain determinant reproduces to rounding
(not bitwise). Snaps: `IdNear` with `weld = floor = 1e-9 diagonal` (`:66-79`,
`:551`, `:1245`) may return a pre-existing point, so the provenance must
record the canonical formula of the id actually returned and flag the alias.
`Intersector::Origin{mesh, u, v, s}` (`:709-710`) already holds most of the
record; it lacks the triangle. Provenance is a parallel array on
`VertexTable`, written at the five `Id`/`IdNear` call sites, exported at the
remap, and returned through a new optional out-parameter beside `labels`
(`mesh_boolean.hpp:158`); chained booleans compose it as `labels` compose
today. `mesh_cut.cpp` (the panel method's symmetry cut, the rib planes) has
the same lerp formula (`:32-44`) plus a pre-snap onto the plane (`:22`); it
carries a per-triangle parent only, a per-vertex one is cheap to add.

BUILT 2026-12-12 (see section 9): `MeshBooleanProvenance` (one record per
result vertex: Operand / Seam / Midpoint / Refined / Lost), a new optional
out-parameter of `MeshBoolean`; `MeshBooleanDerivative` (the chain rule
through the operation for one direction of the operands' vertices, duals
over the five-vertex seam formula); `MeshBooleanProvenanceCheck` (every
record re-evaluated against the vertex). One finding changed the plan
above: the "canonical formula of the id actually returned" is NOT the right
record for a merged point. A loft's planar quads (a lat-long sphere's
trapezoids, a straight-tapered wing's strips) are coplanar to rounding but
not to the bit, so `PlaneRepresentatives` does not group their halves, the
crossing of an edge with each half's plane is computed separately, and the
two merge within the 1e-9 floor under whichever neighbour came first --
which may be the half that does NOT contain the point. The right plane is
the triangle whose segment ends at the point, known in `Process` when the
segment is formed; `Intersector::Prefer` sets the record there, and later
merges do not alias a claimed point. Under a design change the two planes
part at first order (the quad creases), so the two formulas have different
derivatives; the containing half's is the limit the boolean converges to
as the floor goes to zero.

## 6. The structure

Skin = the body's surface triangles exactly, same vertices
(`AerotelicFeaModelBuilder.cpp:841-859`): node = offset + vertex index. Rib
rims = explicit rings of body-mesh vertex ids (`wing_model.cpp:1739-1746`,
`RimOfRing` for frames), chord nodes closed-form `a + (b - a) t`
(`rib_gmsh.py:524-536`), spar/stringer feet = body vertices, spar webs and
stringer blades = `StripMesh` lerps (`structure_plan.cpp:50-55`). All of
these differentiate through the surface Jacobian. Rib INTERIORS are gmsh's
(`rib_gmsh.py:281-358`, no seed, default algorithm, counts from
`rib_size = MedianEdge`): no source mapping, connectivity jumps with the
design, and `GenerateFromPlan` discards the rim-to-vertex map it was given
(`AerotelicBodyStructure.cpp:229-243`), recovering it by a 1e-9 positional
hash (`FeaModelBuilder.cpp:917-937`). Replacement: a fixed-topology
triangulation of each rib disc in core with interior nodes a linear map of
the rim (mean-value or Laplacian coordinates), and the rim-to-vertex index
carried on the layer. Exclusions (`BodyStructure::exclusions`) are presently
not passed to the rib mesher on the plan path.

## 7. The solvers

**MachLine adjoint** (branch `adjoint-dev`, 505 commits since the 2023-10-18
fork; `main` has 9 and is effectively frozen; checked out as a worktree at
`devel_1\machline_spike\MachLine_adjoint`, built after the format-comma
patch, 27 strings). Enabled by `geometry.adjoint_sensitivities.calc_adjoint`;
writes `d_CFx/d_CFy/d_CFz` (3 N_vertices each) to the report and
`CFx/CFy/CFz_sensitivity_adjoint` point vectors to the body VTK. Verified
on the my_drone wing (1712 panels): dCz/dz at a mid-span upper vertex 0.342031
(adjoint) against 0.342027 (central difference, h = 1e-4). Limits found:
requires `dirichlet-source-free` (refuses `dirichlet-morino`); refuses a
mirrored mesh ("adjoint can't do mirrored mesh"), so the full tip-to-tip
body is needed; forces only (no moments, no user functional); the branch has
its own wake code (filaments as well as panels) and our four patches would
need porting (its `surface_mesh.f90` differs by 2,890 lines from `main`);
runtime 575 s for 889 vertices single-threaded (534 s in "adjoint body
influences"; the branch's Makefile has no `-fopenmp`), against 0.14 s for the
forward solve -- the branch computes dAIC/dX densely per row. Cost scaling to
the fused airframe (3,300 vertices) is the open question; OpenMP and the
sparse structure should bring it down, but this must be measured before the
plan depends on it. The circulation-based induced drag needs an adjoint
right-hand side of our own (a sparse linear functional of mu); the branch has
no hook for one.

**TACS** (`structural_fea_tacs.py`): thickness and frequency sensitivities
present (with the frozen-inertial-load correction); nodal sensitivities
available from pyTACS at near-zero extra cost but disabled at both call sites
(`includeXptSens=False`, `:1264`, `:1389`), ordered by TACS local node and
needing the `_local_index` inversion; the pressure load's own dF/dX
(`F = -p n A / 3`) is not differentiated and is analytic; laminate components
carry no design variables; the Python stress recovery has no adjoint. The
aero-to-structure Cp mapping (`aero_loads.cpp:80-153`) is a nearest-panel
argmin with a side test and a distance cut-off: piecewise smooth; freeze the
assignment and differentiate the inverse-distance weights.

## 8. Types and the templating footprint (wing path)

| Type | Verdict |
|---|---|
| `Mat` (90 lines) | `MatT<T>`; two instantiations (poles in T, banded collocation in double) |
| `Vec3` (85) | `Vec3T<T>` |
| `NurbsCurve` hierarchy (~300 hpp + ~420 cpp on the path) | `NurbsCurveT<T>`, clamped first; periodic for the cowls |
| `Airfoil` (~130 + ~200) | `AirfoilT<T>`: `FromCurve`, `Blend`, `BuildTeLine`, parameter helpers |
| `Planform` hierarchy (~400 + ~430) | `PlanformT<T>`: laws, `AirfoilCoordsToXyz`, `SpineFrame` |
| `FlapCut`, `SectionLoop` (~110 + ~250) | templated; the fixed piece boundaries stay double |
| `LoftSource::section` | `std::function<MatT<T>(double u, const std::vector<double>& v)>`: u, v frozen in double, coordinates in T |
| `TriMesh` | `TriMeshT<T>` with `using TriMesh = TriMeshT<double>` (API boundary) |
| `dual.hpp` | add `sin, cos, tan, atan2, acos, asin, hypot, min, max, fmod, floor, clamp, ==, !=` (~60 lines; `atan2` of two duals and `acos` near +-1 need care) |

Solvers inside the value path (`ParameterAtX`, `MirrorParameter`,
`RefineLeadingEdge`, `NurbsCurve::Inverse`, `side_at_x`, `SolveFlapCut`'s
4x4 Newton): solve in double, recover the dual part by the implicit function
theorem (`dt/dp = -(df/dp)/(df/dt)`) -- cheaper and cleaner than tracing the
iteration. The `ZAtEta` / `YAtMany` / `BlendWeights` 200-sample interpolants
should be replaced by the exact curve inverse on the mesh path (a smoothness
fix in its own right).

Estimate for the wing path: about 150 functions touched, ~60 of them
coordinate-valued; 1,400-1,700 lines to make scalar-generic (headers ~1,100,
implementations ~1,700 if the solvers are templated, ~320 fewer with the
implicit-function route); 3,100-3,400 lines of decisions untouched. Phases:

1. `MatT`, `Vec3T`, clamped `NurbsCurveT`, `AirfoilT` (`FromCurve`/`Blend`),
   `PlanformT`, `TriangulateLoft` on frozen (u, v) -> `BuildMesh` on a
   flapless, structureless wing, checked against central differences.
2. Implicit-function wrappers for the parameter solvers.
3. `BuildBodies` without flaps (the anchored `ParamMap` with frozen brackets)
   -> spar/stringer sensitivities.
4. `SectionLoopT` + `SolveFlapCut` by implicit differentiation -> flaps.
5. Symmetric wings: the `v.y = 0` snap and the `PosKey` merge (design).
6. Fuselage, nacelles, primitives, propeller: section closures (small) plus
   the exact-inverse replacements for `ZAtEta`-class interpolants.
7. Boolean provenance and its Jacobian; `mesh_cut` per-vertex parents.
8. Fixed-topology rib interiors in core; rim index carried to the FEA nodes;
   `includeXptSens=True` and the pressure-load dF/dX in `structural_fea_tacs.py`.
9. MachLine: port the four patches to `adjoint-dev`, OpenMP build, measure the
   adjoint on the fused airframe, add the circulation-drag functional.
10. The single-level driver.

Each phase ends with the same check: adjoint times AD Jacobian against a
central difference of two complete evaluations.

## 9. Status

**Phase 1 built (2026-12-11 night).** `include/aerotelic/geometry_ad.hpp`
holds the value path as templates over the scalar: `MatT<T>`, `Vec3T<T>`,
`NurbsEvalT<T>` (clamped rational B-spline on a frozen knot vector, poles and
weights in T, parameter in T, Piegl-Tiller basis, hodograph derivative),
`AirfoilToCrossSection<T>` and `PlanformEvalT<T>` (the three planform kinds'
`AirfoilCoordsToXyz`, `ChordAt`, and `ValueAtEta` with the Newton inverse
solved in double and its derivative by the implicit function theorem).
`dual.hpp` gained sin, cos, tan, asin, acos, atan, atan2, hypot, min, max,
clamp, isfinite and equality. `wing_sensitivity.hpp/.cpp`:
`WingMeshSensitivity(wing, parameter paths, tolerance)` runs `BuildMesh`
once with its `LoftRings` (a new optional argument), freezes every vertex's
(u, v), seeds up to eight parameters per `Dual<8>` batch and re-evaluates the
section closure; a station that is a seed at a parameter (the kink of a
double trapezoid) is itself a dual and the blended airfoil's slope along
the span is added, so the ring follows the kink exactly. The airfoils are
constants (their poles are not parameters yet). Checked by
`tests/wing_ad_check.cpp` on a trapezoid, a NURBS planform and a double
trapezoid with 24 parameters in all (spans, chords, sweeps, fractions,
twist/dihedral/LE/TE poles, the kink): the dual values reproduce the mesh to
4e-16 and every column matches a central difference of two complete builds
to 1e-10 relative (twist poles 3e-8, limited by the difference step). What
is deliberately not covered yet: airfoil poles, section stations, flaps and
the anchored structure parameterisation (BuildBodies), the symmetric wing's
root bay, placement, a dihedral curve whose interior knots follow its poles
(frozen; noted).

**Rib interiors in core (2026-12-11 night, Matt's addition to the scope).**
`include/aerotelic/cdt2.hpp` is a planar constrained Delaunay triangulation
on Shewchuk's predicates (Bowyer-Watson insertion, Sloan edge recovery,
outside-flood plus a caller's centroid test); `rib_discs.hpp/.cpp` meshes
the discs of ribs given by their rims: the rim and hole vertices, the
chords' stations (a lerp of the two feet at k/(n-1), made once per chord
and shared by every disc that carries it), a band's inner rings (the rim's
inward and the holes' outward bisector offsets with the mitre limited to
twice the height, resampled to 1.5 sizes, crossings with the chords given
to both), and a lattice of interior points at the rib size kept 0.55 sizes
clear of every constraint, then four Laplacian passes on the lattice with
the boundary fixed, each undone if it inverts a triangle. Every added node
carries its formula: chord parameter, or mean-value coordinates over the
rim and hole vertices (Hormann & Floater 2006, summed over the loops) --
so the disc is an explicit function of the body's vertices at fixed
connectivity, the same inputs give the same disc, and the Jacobian of the
interior is the weight matrix times the rim's. Checked by
`tests/rib_discs_check.cpp` (17 checks): a wing's ribs with spar chords
(area equals the rim polygons', no triangle under 15 degrees, every face
wound with its rim, the formulas reproduce every node to 1e-14, a 10%
deformation of the rims carried through the formulas inverts nothing), a
frame band, an annular frame with a hole and a band on both rims. The
application's `AerotelicRibGmsh::Run` takes this path for every request
whose ribs carry rims and that has no reserved-volume meshes (the plan
path, i.e. every parameterised body); `AEROTELIC_RIBS=gmsh` restores the
script, which also still serves plane-defined ribs and reserved volumes.
What it does not do yet: carry the rim-to-vertex index onto the FEA layer
(the model builder still matches rim nodes to skin vertices by position,
which is exact here since they are the same coordinates), and the
Jacobian plumbing for the structure, which comes with the structure phase.

Validated on my_drone against the gmsh discs (TACS, Pull Up and Push
Over): identical structure areas wherever no band is involved, structure
mass within 0.4%, the same peak-stress regions, the airframe's first
bending mode 6.07 (gmsh) against 6.05-6.15 Hz over a lattice refinement
study. The study also showed that the model's first two modes are a local
plate mode of one wing-root rib (the skin does not move), whose frequency
depends on that rib's discretisation (gmsh 6.0 Hz, converged core ~5.0):
the optimiser's f1 >= 6 Hz constraint has been reading that rib, not the
airframe. Matt's decision (2026-12-12): constrain the airframe's modes
only. `structural_fea_tacs.py` now scores every elastic mode by the share
of its kinetic energy in the skin's nodes and the mass items (phi_S^T M
phi_S / phi^T M phi, TACS's mass matrix), keeps those at or above 5%
(`modal_participation_min`) for `natural_frequencies` and the frequency
sensitivities, asks six extra eigenpairs, and lists the rest as
`local_modes`. On my_drone the two rib modes score 0.0% and 0.2% and the
list reads 6.12, 6.60, 14.4 Hz.

**Boolean seam provenance (2026-12-12, morning).** `mesh_boolean.hpp`:
`MeshBooleanProvenance` -- a record per vertex of the result: an operand's
vertex (side, index); a seam point (the edge u-v of one side and the plane
triangle of the other, V_u + (V_v - V_u) d_u / (d_u - d_v) with d the
orientation determinant, plus the exact fraction for a self-check); a
midpoint of two earlier result vertices (refinement sub-edge splits); a
refinement point or a midpoint whose parent left the result (no formula).
`MeshBoolean` takes it as a last optional out-parameter; the `VertexTable`
records the formula at every point-making call and exports it with the
remap. `MeshBooleanDerivative(a, b, provenance, da, db)` is the chain rule
for one direction (the seam formula in `Dual<1>` over its five operand
vertices, midpoints averaged); a chain (A op B) op C composes by feeding
the first result's derivative in as `da`. `MeshBooleanProvenanceCheck`
re-evaluates every record (2e-16 on the test bodies). Checked by
`tests/mesh_boolean_ad_check.cpp` (33 checks): sphere + box under fuse /
cut / common with and without the sliver pass, a chained fuse with a
cylinder, a refined fuse (28 points declared without a formula, the
derivative declaring the same). The derivative against a central
difference of two complete booleans on the moved operands: 9e-6 absolute
on derivatives up to 0.66, and the residual is the boolean's own 1e-9
floor over 2h -- a point within a hair of a planar quad's diagonal, whose
two crossings stay merged on one side of the step -- shown by the chain's
residual falling from 3.7e-5 to 7.5e-6 when the step grows fivefold. The
plane-representative finding (section 5) came out of this check: before
`Prefer`, 5 of 48 seam points carried the neighbour's plane and matched
the difference only because the moved booleans merged the same way. The
operands' motions in the check are affine for the box and the cylinder
(a non-affine motion creases a planar face and changes the combinatorics,
which no derivative describes) and general for the sphere. Not yet done:
the application's `AerotelicBooleanModel` does not request the provenance
(it comes with the Jacobian plumbing of the structure phase), nor does
`mesh_cut.cpp`.

**The whole chain on a wing alone (2026-12-12, midday).**
`tests/wing_chain_check.cpp` (run by hand: it needs MachLine's adjoint-dev
build and gfortran's runtime) takes a trapezoid half wing on a frozen grid
through `WingMeshSensitivity`, its mirror image, the boolean weld of the
two halves with `MeshBooleanDerivative`, and MachLine's forward solve and
adjoint, and compares dCF/dp three ways: the adjoint chain, a central
difference of complete solves on the wing rebuilt at p +- h, and the
DIRECTIONAL difference (the base mesh moved by +- h dx/dp, no rebuild --
the forward solver differenced along the exact geometry derivative).
Results on 418 vertices: the geometry chain is exact (1e-10); MachLine's
forward solve takes 0.4 s, its adjoint 72 s; the adjoint chain agrees with
the rebuilt difference to 0.15% (span), 0.03% (root chord), 0.14% (tip
chord) and 0.05% (a twist pole), and on the tiny sweep derivative (3e-4 of
the lift per degree) sits with the directional difference while the
rebuilt one differs by 2x: that one is at the noise floor. The forward
response is NOT smooth below ~1e-6 of the lift (a 1e-9 jitter of every
vertex moves Cz by 9e-7, a 1e-7 jitter by 6e-6; `noise.py` in the job
folder), so a difference whose lift change is ~1e-5 carries 10% noise --
the first reading of this check, at h = 1e-4, "found" the adjoint 1-5% off
and the wake-shedding vertices 2-10% wrong, and both were that noise.
Vertex by vertex at h = 2e-3 (`tests/wing_chain_vertex_fd.py`): interior,
leading-edge and trailing-edge (cloned) vertices agree to 0.1-0.3% in x, y
and z (2% on one TE dy, 5% on a tip-rim dx, both small derivatives). One
real defect: the root trailing-edge vertex on the symmetry plane, dCz/dy
-7.2e-3 by the adjoint against -2e-5 by differences at both steps
(symmetry says ~0) -- a vertex shared by the two halves' trailing-edge
chains; no planform parameter moves it in y. The branch's `custom_cp_dir`
option changes nothing useful. So MachLine's adjoint is accurate; its
problem is COST: it scales about as N^2.8 (72 s at 418, 575 s at 889
vertices), i.e. hours on the 3,291-vertex fused airframe whose forward
solve takes 8.6 s. Also fixed: `MeshBoolean` emitted each
region's triangles in flood order, which scrambled the first/second order
of a shedding edge's two triangles -- the order MachLine reads top and
bottom from -- and the welded wing lifted a fifteenth of what it should;
regions are now emitted in the operand's order. A dihedral tilts the root
section's plane so the mirror image crosses the half (the application's
derived y = 0 root section handles this; not in the AD yet).

The choice this puts to Matt (section 7 assumed the adjoint): keep the
MachLine adjoint and bring its cost down (an OpenMP build of the branch,
or an algorithmic change in its dAIC/dX assembly; its accuracy is not the
issue); or take the aero gradient as directional differences of the
forward solver along the AD directions (two solves per parameter: 4 s for
5 parameters here, ~6 minutes for 20 parameters on the airframe; the exact
geometry Jacobian is kept; the accuracy is set by the forward solver's 1e-6
noise against the step, 1e-3 relative on the significant derivatives and
nothing on ones below ~1e-4 of the lift); or write a discrete adjoint of
the in-house triangle panel code (our own code, so the dual-number
machinery applies to its influence coefficients) and accept its
coarse-mesh accuracy. The structure side is independent of this choice.

**TACS node-coordinate derivatives (2026-12-12, afternoon).**
`structural_fea_tacs.py` with the solver option `xpt_sens` (or
`AEROTELIC_XPT_SENS`) writes d(mass, every KS index, every airframe
frequency) / d(node position) over the structural nodes to `xpt_sens.bin`
(float64 [function][node][xyz]; `result.xpt_sensitivities` names the
rows). TACS's `evalFunctionsSens(includeXptSens=True)` and the modal
problem's `evalEigenXptSens` give the derivatives at fixed loads; the
loads' own node dependence -- the pressure forces (-p N / 6 per corner)
and the consistent-mass inertial load (rho t A / 12 per shell) -- is added
in closed form with the projected adjoint, exactly as the thickness term
is (`_xpt_load_terms`; the Python wrapper has no
`addMatXptSensInnerProduct`). Not differentiated: the rigid modes' arms
about the mass centre, rotary inertia, RBE3 geometry. Checked by
`tools/tacs_xpt_check.py` on my_drone's Pull Up job against central
differences of complete jobs: 64 of 70 resolvable comparisons within 2%,
the mass derivative exact, the first KS index to 1e-3, the first two
frequencies to 1e-4; the rest sits at the solver's resolution. Cost: 65 s
per job against 19 s without, on 11,000 nodes and 42 functions. This is
the structure side's dF/dX; what remains is the FEA node set's provenance
in the application (skin node = fused-surface vertex, rib node = disc
formula, spar and stringer nodes = lerps) so that dX/dp composes from the
geometry Jacobian.
