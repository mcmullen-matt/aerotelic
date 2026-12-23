# A Galerkin panel method on the triangulation: linear source, quadratic doublet (2026-12-22)

Spike, Matt's ask of 2026-12-22: "a better, faster adjoint enabled code ... an FEA approach
implementing a Dirichlet boundary condition (Morino etc) over triangles. The source terms are
represented using linear basis functions, while the doublet terms are represented as quadratic
basis functions." This note is step 1 of the plan (the formulation, before code); the code is
`include/aerotelic/galerkin_panel.hpp` / `src/galerkin_panel.cpp`, the checks
`tests/galerkin_panel_check.cpp`, the gate study `tests/galerkin_gate.cpp`.

## 1. The boundary integral equation

Incompressible potential flow about closed bodies S with outward normal n, free stream V.
Perturbation potential phi, total velocity V + grad phi. Morino's Dirichlet form (Morino & Kuo,
AIAA J. 12 (1974) 191; Katz & Plotkin ch. 12): a source sigma and a doublet mu on S, the
interior perturbation potential set identically to zero. Then

    sigma = d phi/dn (outer) - d phi/dn (inner) = -n . V          (prescribed)
    mu    = phi (outer) - phi (inner) = phi (outer)                (the unknown)

and the interior potential at x on S, approached from inside, with the sign conventions of
tri_panel.cpp (the double layer of a panel is positive on its +n side; G = -1/(4 pi r)):

    0 = -c(x) mu(x) + (1/4pi) INT_S mu(y) d/dn_y (1/r) dS_y - (1/4pi) INT_S sigma(y)/r dS_y
        + (1/4pi) INT_W delta_mu(y) d/dn_y (1/r) dS_y                                        (1)

c(x) is the interior solid angle over 4 pi: 1/2 at a smooth point, something else on an edge or
a vertex. W is the wake, a doublet sheet of strength delta_mu = mu_upper - mu_lower shed from
the trailing edge (the Kutta condition in Morino's form: the sheet carries the jump of the
potential across the edge).

## 2. Spaces

S is the triangulation the application draws, with vertices x_i and the barycentric coordinates
lambda_1..3 affine on every triangle.

**Doublet, P2 continuous.** On a triangle

    mu = SUM_i mu_i lambda_i (2 lambda_i - 1) + SUM_(i,j) mu_ij 4 lambda_i lambda_j

over the three vertices and the three edge midpoints: the complete quadratic, the same
six-dimensional space as Johnson's (D.9). Along an edge mu is the 1-D quadratic of the edge's
two vertices and midpoint, all shared, so mu is continuous (C0, in H^1/2). The global unknowns
are one per vertex and one per edge, V + E, about 4V on a closed surface. The surface gradient
is linear per triangle and jumps across edges.

Across a tagged trailing-edge chain the potential is discontinuous by the circulation, so the
space is split there: at every vertex of a shedding edge the fan of incident triangles is cut
along the shedding edges and each connected piece gets its own copy of the vertex unknown; a
shedding edge's midpoint gets an upper and a lower copy. A chain end (a tip) has one piece and
one unknown, which forces the jump, and the circulation, to zero there. A vertex on the
symmetry plane's rim is cut by the rim as well and keeps its two copies; the image continues the
chain. A trailing-edge edge that sheds nothing (buried, centreline) is an ordinary edge: mu is
continuous there, the zero-jump condition. Creases that are not trailing edges keep mu
continuous, which is right: there is no vortex sheet, only the gradient jumps.

**Wake.** Each shedding edge (a, b) with its strip from `PlanWakes` (quads (b, a, a', b');
both rails are translates of the routed centreline, so every quad is a parallelogram) carries

    delta_mu(s) = SUM_k (mu^u_k - mu^l_k) l_k(s),   s in [0, 1] from a to b,

l_k the three 1-D quadratic Lagrange functions of the edge's vertices and midpoint, constant
downstream. On a parallelogram s is affine in the plane, so delta_mu is a quadratic in the
quad's frame and goes to the same closed-form integrals as a body panel. Doublet continuity from
the body onto the wake holds identically along the edge; the gradient is not matched (Morino).

**Source, P1.** sigma = SUM_i sigma_i lambda_i per triangle, one value per vertex and smooth
patch: the fan of a vertex is cut along the shedding edges and along crease edges (dihedral above
`crease_angle_deg`), each piece gets its own value -n_piece . V with n_piece the angle-weighted
mean of the piece's facet normals (the loft's analytic normal when the caller supplies one is a
later refinement). sigma is prescribed, so its count does not touch the matrix. The alternative
kept as a switch: sigma constant per triangle, -n_T . V, the exact Neumann datum of the faceted
body. The integral of the source over the body must vanish (no net mass flux); the facet
constant gives that to round-off by the vector-area identity, the vertex-sampled P1 only to
O((h/R)^2), so the code reports Q_h = INT sigma dS / (V S) and, with `zero_net_source`, shifts
every value by -Q_h / S.

## 3. The Galerkin equations

Test with every basis function N_a of the doublet space (same space for trial and test):

    SUM_b [ -1/2 M_ab + K_ab + W_ab ] mu_b = - SUM_v V_av sigma_v

    M_ab = INT_S N_a N_b dS                                         the P2 mass matrix
    K_ab = (1/4pi) INT_S N_a(x) INT_S N_b(y) d/dn_y (1/r) dS_y dS_x   double layer, Galerkin
    V_av = (1/4pi) INT_S N_a(x) INT_S N^1_v(y) (-1/r) dS_y dS_x      single layer (sign: G = -1/4 pi r)
    W_ab = the wake quads' double layer, signed into the shedding edges' six columns

The free term is exactly half the mass matrix: c(x) = 1/2 except on edges and vertices, a set of
measure zero under the outer integral. No control-point offset, no corner solid angles. The
inner integrals are closed form per source panel (section 4); the outer integral is a Gauss rule
on the test triangle, chosen per pair by distance: a subdivided degree-5 rule for a self or
touching pair, degree 5 near, degree 2 and then one point far away. Source panels far from a
point take Johnson's multipole expansion (appendix D.4, `panel_integrals.hpp`) instead of the
closed form. With the symmetry plane every source panel's image about the plane is added to its
own columns (the image of (v0, v1, v2) is (v0, v2, v1): its nodes are the original's in the
order 0, 2, 1 / edges 2, 1, 0).

Identities the checks use: a unit doublet on a closed body with no source gives an interior
potential of -1, i.e. K 1 = -1/2 M 1 row by row (tests the free term and every singular pair);
the row sums of the source give Q_h.

## 4. The inner integrals on a flat polygon

Point P = (x, y, h) in the panel frame (origin at the centroid, zeta along the normal),
u = xi - x, v = eta - y, rho^2 = u^2 + v^2 + h^2, H(M,N,K) = INT u^(M-1) v^(N-1) / rho^K.
Johnson's (D.21)-(D.22), (D.30)-(D.33) give the potentials per monomial coefficient (1, xi, eta
for the source; 1, xi, eta, xi^2/2, xi eta, eta^2/2 for the doublet) from I_s(M,N) =
-H(M,N,1)/4pi and I_d(M,N) = h H(M,N,3)/4pi plus the jump. On a flat panel the few integrals
needed reduce to line integrals over the sides (unit outer normal nu, foot distance a_bar,
tangent coordinates l1, l2 of the ends, g^2 = a_bar^2 + h^2, r_i = sqrt(l_i^2 + g^2),
F = INT dl/rho = the three-form logarithm of (D.60), E = r2 - r1, R = INT rho dl =
[(l2 r2 - l1 r1) + g^2 F]/2):

    H(1,1,1) = SUM a_bar F - |h| Omega,   Omega = SUM atan2(a_bar (l2 c1 - l1 c2), c1 c2 + a_bar^2 l1 l2), c_i = g^2 + |h| r_i
    H(2,1,1) = SUM nu_xi R,   H(1,2,1) = SUM nu_eta R                       (d rho/d xi = u/rho, divergence theorem)
    h H(1,1,3) = sign(h) Omega                                            (0 on the plane: the average)
    h H(2,1,3) = -h SUM nu_xi F,   h H(1,2,3) = -h SUM nu_eta F            (u/rho^3 = -d(1/rho)/d xi)
    h H(3,1,3) = h [H(1,1,1) - SUM nu_xi U],  h H(1,3,3) = h [H(1,1,1) - SUM nu_eta Vv],  h H(2,2,3) = -h SUM nu_xi Vv
    U = INT u/rho dl = a_bar nu_xi F - nu_eta E,   Vv = INT v/rho dl = a_bar nu_eta F + nu_xi E

(the last three by parts, u^2/rho^3 = -u d(1/rho)/d xi). Every term is finite as h -> 0 and the
only jump is in h H(1,1,3), which is why the half-mass term carries the whole free term. The
kernel is written without heap allocation or value-dependent branches beyond the on-plane flag
and the three-form logarithm, so it can later be instantiated on dual numbers for the adjoint.
It is checked against Johnson's `NearFieldInfluence` (the same quantities by his recursions)
and against brute-force quadrature.

## 5. Velocity, pressure, loads

On the outer side the total velocity on a triangle is V - n (n . V) + grad_s mu, linear over
the triangle; Cp = 1 - |V|^2 / V^2 is quadratic, so a three-point degree-2 rule integrates the
element force -INT Cp n dS exactly. The per-triangle Cp handed to the dialogs is the element
mean; the centroid values of mu and its gradient fill `tripanel::PanelResult` so every consumer
of a `tripanel::Solution` (trim, loads, section cuts, skin friction) works unchanged. The lift
from the wake integrates each edge's quadratic circulation exactly (Simpson).

## 6. Findings at the gate (2026-12-22, steps 3-5 built and run)

Everything above is built: `galerkin_panel.hpp/.cpp`, checked by `tests/galerkin_panel_check.cpp`
(45 checks, all green) and measured by `tests/galerkin_gate.cpp` (prints tables; MachLine runs
when `ue/tools/machline/machline.exe` is present). The assembly is parallel over test elements
(a per-element row block, scattered under one mutex per unknown), the LU and the matrix-vector
products are the constant-panel code's threaded ones.

**Kernel.** The flat-polygon potentials of section 4 agree with Johnson's `NearFieldInfluence`
to 1e-16 on triangles and parallelograms, off, in and on the plane; with brute quadrature to
1e-7; the quadrupole far field at 12 extents to 2e-5. The doublet jump across a panel is 1.

**Identities.** Unit doublet on the icosphere: A 1 = -M 1 to 6e-4 of the mass term (the
outer quadrature's error on the touching pairs; k = 0 against k = 2 subdivisions moves mu by
1.6e-4). The facet-constant source integrates to 3e-18; the vertex-linear one to 4e-17 on the
icosphere (its patch normals are symmetric), so the shift had nothing to do there.

**Two lessons that cost the afternoon.** (1) No rule below degree 2: a P2 vertex function
integrates to ZERO over its triangle and a one-point rule returns -A/9 for it, an O(1) error on
every pair it was used for (icosphere 3: mu 0.067 off, 0.002 with three points). (2) The rule
choice must use the distance from the test centroid to the source POLYGON, in units of the test
element's EXTENT: a wake quad twenty extents long has its centroid far away and its edge on the
trailing-edge triangles (the first version gave half the lift and erratic circulation; a
five-metre wake "fixed" it), and a sliver's touching neighbours sit far from its centroid in
units of sqrt(area) (the lift drifted down with refinement, 0.361 to 0.327, until the extent was
used; now 0.372 to 0.375).

**Sphere** (Cp against 1 - 9/4 sin^2 theta at the centroids, mu against x/2; P0 = the constant
panels, P1 = MachLine's vertex doublet, P2 = this code with the vertex-linear source):

| mesh | tris | P0 unkn / Cp rms / mu max | P2 unkn / Cp rms / mu max | MachLine unkn / Cp rms |
|---|---|---|---|---|
| ico 2 | 320 | 320 / 0.0206 / 0.0095 | 642 / 0.0212 / 0.0045 | 162 / 0.0364 |
| ico 3 | 1280 | 1280 / 0.0076 / 0.0026 | 2562 / 0.0063 / 0.0020 | 642 / 0.0119 |
| ico 4 | 5120 | 5120 / 0.0033 / 0.0008 | 10242 / 0.0032 / 0.0009 | 2562 / 0.0048 |
| loft 0.004 | 2688 | 2688 / 0.0208 / 0.0027 | 5378 / 0.0068 / 0.0017 | failed |
| loft 0.001 | 10688 | 10688 / 0.0104 / 0.0008 | 21378 / 0.0109 / 0.0008 | failed |

Orders over ico 2 -> 3: P2 Cp rms 1.76, mu 1.17; P0 Cp rms 1.45. On the uniform icosphere the
constant panels are as good per triangle (superconvergent at the centroids of an equilateral
mesh) and better per unknown; on the application's loft sphere with its pole fans the P2 Cp rms
is three times better per triangle at the coarse tolerance, equal at the fine one. The P2 max Cp
error sits on the pole needles (0.106 against 0.041 on loft 0.001): an element gradient across
a height of 1e-4 is noise, which the constant panels' neighbour fit averages out. The flat-facet
cap on the order is as predicted in section 6 below: the advantage is in the potential and on
coarse meshes, not in the asymptotic rate.

**Wings** (alpha 4, tip to tip without a plane unless said; C_L from the pressures / from the
wake's circulation):

| case | tris | P0 | P2 | MachLine | reference |
|---|---|---|---|---|---|
| NACA 0012 trapezoid 20 x 48, half + image | 2962 | 0.3657 / 0.3609 | 0.3706 / 0.3723 | - | Johnson 12 x 12 curved: 0.3737 |
| same, 40 x 96 | 9796 | 0.3655 / 0.3596 | 0.3733 / 0.3751 | - | |
| same, flapped 15 deg at alpha 0 | | 0.3965 (wake) | 0.4096 / 0.4109 | - | Johnson 0.4125 |
| Hershey bar AR 20 (project grid) | 1004 | 0.6659 / 0.6816 | 0.6809 / 0.6828 | 0.6127 | |
| my_drone wing, project grid | 410 | 0.8278 / 0.9244 | 0.7205 / 0.7341 | 0.4467 | |
| my_drone wing, 44 x 70 (in-house: half + image) | 12736 | 0.8237 / 0.8271 | 0.8469 / 0.8551 | 0.7988 (Cp -23294 locally) | |
| T-tail, fused, alpha 8 (wake) | | 0.2817 | 0.2771 | - | plane on == plane off to 4 digits |

The Galerkin code's pressure lift and wake lift agree with each other to 0.5% on every wing
(the constant panels' differ by 1-12%), it reproduces Johnson's curved-panel wing to 0.4% on
the 20 x 48 grid and the flapped wing to 0.4%, and its answer is insensitive to the outer rules
(near/mid radii to infinity, k = 3: 0.1%). On my_drone's very coarse project grid (410
triangles for a cambered, twisted wing) it reads 14% under its own refined value; the constant
panels' pressures happen to land near theirs while their wake lift is 12% over, and MachLine is
far off. The gate's "near 0.80 on the coarse my_drone wing" is therefore NOT met by any code on
that grid, and the refined value itself is contested (0.83 / 0.86 / 0.80). The fused my_drone
airframe (BoolOp 1) was not run: it is built by the application and the MachLine job folders
that held its mesh have been cleared.

**Cost.** Dense N^2 doubles: my_drone 44 x 70 half wing = 12,897 unknowns = 1.3 GB. The
assembly runs ~4 pair evaluations per element pair (28 on the touching pairs) and takes 3.2 s on
that case against the constant panels' 0.1; the Jacobi-GMRES takes 286 iterations (5.8 s) against
their ~30: the P2 mass coupling is not diagonal, and a mass-matrix (or element-block)
preconditioner is the obvious lever. Total 9 s against 0.8 s (constant panels) and 12.9 s
(MachLine on the full mesh).

**Known artefacts, recorded in the checks.** Zero incidence gives C_L -0.0026 (the constant
panels 0.0000): a bias of the near-coplanar trailing-edge / wake pairs' quadrature. Needle
triangles (tip caps, pole fans, boolean seams) get a speed cap at 4 V like the constant panels'
fit, counted and reported with the area fraction (0.006-0.02%). One tiny seam triangle of the
T-tail (area 1e-5) reads Cp -6.8 where the constant panels read -0.2: element gradients on badly
graded meshes are noisier than a neighbour fit. The per-panel Cp is the centroid value; the
forces integrate the quadratic exactly.

## 7. The discrete adjoint (step 6, built 2026-12-22)

`galerkin::Adjoint(bodies, V, options, &forward, &debug)` returns dJ/dX for every vertex X of the
prepared meshes and the functionals J = CFx, CFy, CFz, CMx, CMy, CMz and (with a wake) the lift
from the circulation. With R(mu, X) = A(X) mu - rhs(X) = 0,

    dJ/dX = dJ/dX|_mu - lambda^T dR/dX,     A^T lambda = (dJ/dmu)^T.

**The kernel is one template.** Sections 3-4 are written over the scalar type; the forward
assembly runs them on doubles and the adjoint on `Dual<12>` (a source triangle's nine corner
coordinates plus the field point's three) and `Dual<9>` (a wake quad: the shed edge's two vertices
plus the point; the route offsets are frozen), so both evaluate the IDENTICAL discretisation --
the far field is section 4's own flat-panel multipole (Johnson D.4 over T; equals his to 1e-19),
not his double-only routine. Per pair (test i, source j) and quadrature point q the dual
E_q = sum_b g_b mu_b + sum_c pot_c sig_c carries the derivatives with respect to the source's
corners (slots 0-8) and the point (9-11); the point is P_q = sum_k lambda_k x_k of the test
element, so its slots scatter to the test corners by the barycentrics, the weight w_q A_i by
dA_i/dX, and lambda^T dR/dX is sum_q Lambda_q [ w_q A_i dE_q/dX + E_q w_q dA_i/dX ] with
Lambda_q = sum_a lambda_a N_a(q). The mass term contributes -1/2 dA_i (lambda . M mu) per
element. One evaluation per point serves every functional (the contraction with each lambda is
cheap), so the pair loop costs about 13 forward assemblies for all seven. The source values' own
dependence (patch normals, or facet normals; the images' mirrored normals; the net-flux shift)
is chained in closed form from the accumulated sensitivity to each corner value. The explicit
dJ/dX|_mu and dJ/dmu come from the element loads over `Dual<15>` (nine coordinates, six
doublets), the wake lift's analytically. The transposed solve uses the kept LU factors (the
permutation stored; U^T, L^T, swaps undone in reverse) or GMRES on the matrix transposed in
place. Frozen per evaluation: the outer rule per pair, the far-field switch, the on-plane flag,
the speed cap, the wake routing offsets and the wake length, the source patches, the trailing-
edge matching.

**Two derivative lessons.** (1) The on-plane doublet: the signed solid angle must be the smooth
Van Oosterom formula (it goes to zero like h for a point whose projection is outside the
polygon, with the derivative the adjoint needs); `sign(h) x |Omega|` has none at h = 0, which
lost the coplanar tip-cap pairs' derivatives and cost the wing 0.5% of its lift derivative.
(2) No early-out on a zero VALUE in dual code: the 6 x 6 Gauss-Jordan inverse of the nodal map
skipped a row operation when the pivot-column entry was exactly zero, which over duals drops
that entry's derivative. Symmetric meshes (the icosphere, an equilateral face's Vandermonde)
produce exact zeros, random triangles and the loft wing do not -- hence a 4% error on the
icosahedron and none on the wing, found by differencing the assembled matrix entry by entry
against a tangent assembly from the same duals.

**Checks** (`galerkin_panel_check adjoint`, 83 checks in the suite): the kernel's rows and the
six nodal influences by duals against differences of the double path (3e-11), off, on, below the
panel, at a neighbour's point, at the self pair, and at every assembly point of a tetrahedron;
the tangent dA/dX.v against the differenced matrix entry by entry (5e-10 of 2.7 on the
icosahedron, 5e-9 of 4.2 on the icosphere); dJ/dX.v for all functionals against central
differences of complete solves at two steps, with one rule for every pair and no far field (the
distance thresholds make J only piecewise smooth): 2e-9 on the icosahedron and icosphere (P1
and P0 sources, with and without the shift), 1e-5 to 4e-5 on a 1841-unknown wing with a wake and
trailing-edge clones (LU and GMRES paths identical; the residual is the frozen wake length and
the forward's rounding). With the production rules the adjoint of the piecewise-smooth J differs
from a difference across the thresholds' jumps by up to 10% on the small functionals and 0.3% on
the lift -- the adjoint is the derivative of the discrete J between the jumps, which is what an
optimiser wants, and the jumps shrink with mesh resolution.

**Cost** (`galerkin_gate --adjoint`, all seven functionals at once, 16 threads):

| case | unknowns | forward | adjoint: loads / 7 transposed GMRES / pair loop | total | in forward solves |
|---|---|---|---|---|---|
| trapezoid wing 20 x 48, tip to tip | 11,961 | 5.1 s | 0.02 / 39.6 s (355 it) / 20.4 s | 65 s | 12.7 |
| my_drone wing 44 x 70, half + image | 12,897 | 7.3 s | 0.02 / 36.4 s (508 it) / 32.7 s | 76 s | 10.5 |

The pair loop is the ~13 x forward assembly predicted; the transposed solves dominate because
the Jacobi-GMRES on this system needs 300-500 iterations (the same preconditioner problem as the
forward's), so a mass-matrix preconditioner would cut the adjoint's cost by half directly, and
with LU below 3,000 unknowns the solves are free. Against MachLine's adjoint-dev (575 s single-
threaded for 889 vertices, ~N^2.8): this is O(N^2) at a fixed multiple of the forward, and the
forward is the one the application already runs.

**Against MachLine's adjoint-dev** (the coarse full wing of `wing_chain_check`: 9 x 22, 2412
root to 0012 tip, quadratic twist; 500 vertices, 996 triangles; both codes with S_ref = 1):
MachLine Cz 1.863 in 115 s for its adjoint; this code CFz 2.113 (wake 2.104) in 1.2 s. The
per-vertex dCFz/dX fields correlate at 0.88 with an rms ratio of 2.2 (ours larger). The forces
themselves differ by 13% on this coarse cambered wing (the known coarse-mesh gap between the
codes), and per-vertex derivatives are discretisation-specific -- each scheme's own mesh
dependence is in them -- so the comparison that means something is dCF/dp along design
directions through the geometry Jacobian (step 7, `wing_chain_check`'s third column), where the
MachLine chain was shown to agree with rebuilt differences to 0.03-0.15%. One identity both must
satisfy: a rigid translation of the whole wing changes nothing, sum over vertices of dCFz/dz =
1.9e-12 here against -1.6e-5 for MachLine. A sampled trailing-edge polyline matched no edge of
this twisted wing (its curved edges' midpoints lie a millimetre off the chords); the aero copy's
polylines through the mesh vertices are the ones to use.

## 8. Into the chain and the application (step 7, 2026-12-22)

**The chain.** `tests/wing_chain_check.cpp` (run by hand) gained a fourth section: the AD
Jacobian of the half wing (`WingMeshSensitivity`), its mirror, the boolean weld
(`MeshBooleanDerivative`) and `galerkin::Adjoint` -- dCF/dp = sum over vertices of dCF/dX . dX/dp,
with no finite difference anywhere -- against (a) central differences of complete Galerkin solves
on the wing rebuilt at p +- h and (b) the directional difference along the AD direction, for the
span, both chords, the sweep and a twist pole. With one rule per pair and no far field the chain
matches both to 1e-6 relative (the sweep's tiny derivative to 4e-5), 19/19 checks; the whole
adjoint for the seven functionals costs 0.8 s against 1.1 s for the forward on this 1701-unknown
wing. With the production rules (the distance thresholds, the far-field switch) the same chain
reads 1% off the differences on the span and chords and 18% on the sweep: the differences
straddle the thresholds' jumps, the adjoint is the slope between them. A C1 blend of the rules
across each threshold would remove the jumps for about 10% more kernel evaluations; it is the
first thing to do before the optimiser uses this gradient. The trailing edge of a TWISTED wing is
a curve, so a polyline sampled on it must be matched with a tolerance that takes the mesh edges'
chord midpoints (4e-3 here), or the aero copy's own polylines used.

**The application.** `EAeroBackend::Galerkin = 2` beside the in-house code and MachLine: the
Panel Method dialog's Solver combo offers "Galerkin (quadratic doublet)", the document carries
the choice for the session (the Load Cases trims and the commandlets follow it), the environment
pins it headless (`AEROTELIC_AERO_BACKEND=galerkin`), and `SolveCaseNow` dispatches on
`backend_tag == 2` to `galerkin::Solve` with the same bodies, plane, wake rules and references,
handing back its `tripanel::Solution`. Verified headless on the Hershey bar through the Measure
commandlet (the project's grid, half with its image, alpha 4): Galerkin 3,597 unknowns, C_L 0.692
(wake 0.694), C_L,alpha 5.73/rad in 11 s; in-house 1,750 unknowns, 0.646 (wake 0.663), 5.25/rad in
4.2 s; lifting line for AR 20: 5.71/rad. Editor build green (140 s). Not done: the adjoint is not
reachable from the application yet (the optimiser's driver is the next stage), the Trefftz drag
functional, the cut-at-plane chain rule, the preconditioner.

## 9. The open items closed (2026-12-23)

**The C1 rule blend.** Each pair's outer rule is chosen by the distance from the test
centroid to the source polygon in units of the test extent against the thresholds 2 / 6 / 20.
Across a band of +-`blend_width` (0.15 of the threshold) on either side of each threshold both
neighbouring rules are integrated and combined with the weights (1 - w, w), w the smoothstep
3t^2 - 2t^3 of the position in the band; the far-field switch is blended the same way between
0.85 and 1.0 of `far_ratio`. J is then C1 in the vertex coordinates: the adjoint carries the
weights' own derivative (Dual<21>: the nine test corners and the source's corners) and the two
rules' difference. The production-rule adjoint now matches central differences to 1.6e-6 on the
wing (it was 1% to 18% across the jumps), and the chain check with the production rules reads
1e-8 on all five parameters for CFz, CFx and the induced drag (24/24). Cost: the pair loop grew
by about a third (27 s against 20 s on the 12k-unknown trapezoid wing; 41 s against 33 s on the
my_drone wing).

**The mass-matrix preconditioner.** P = (-M/2)^-1 with M the consistent P2 mass matrix assembled
from the element blocks (sparse, compressed rows), so A P = I - 2 K M^-1 is the identity plus the
double layer. The inner solve is a diagonally scaled conjugate gradient run inexactly (1e-3, at
most 30 steps) inside FLEXIBLE GMRES (Saad 1993: the preconditioned Krylov vectors are kept and
the update is x += Z y, so the preconditioner may vary); an exact inner solve costs as much per
GMRES step as the dense product and was measured slower. On a closed thick body the compact K
clusters the spectrum at one: the loft sphere converges in 7 iterations against Jacobi's 20. On
a thin wing it does NOT: the two faces talk through a nearly +-1/2 jump of the double layer and
its eigenvalues are not small, so the gain is a factor, not an order -- the half wing 186
against 240 iterations, the tip-to-tip wing 182 against 240, 21% less solve time (3.3 s against
4.2 s); the adjoint's transposed solves 280 against 355 iterations on the trapezoid wing (36.5 s
against 39.6 s) and 381 against 508 on the my_drone wing (36.5 s, unchanged in time: the
preconditioner's own cost ate the saving). The halving predicted in section 7 did not happen; a
preconditioner that helps a thin body must carry the near field (a sparse block of the near
interactions), which is a later item. `Options::preconditioner`, `mass_cg_tolerance`,
`mass_cg_max_iterations`; `galerkin_probe --precond` sweeps the settings.

**The Trefftz-plane induced drag.** Far downstream every shed strip is a straight trace in the
plane normal to the stream, carrying the doublet jump Gamma(s) (the edge's quadratic in the
three nodal values) with the sign sigma = (n_w x s_hat) . d of its shedding sense, and the
images with the opposite sign. With kappa = sigma dGamma/ds the induced drag is

    C_Di = -1 / (2 pi V^2 S) INT INT kappa(s) kappa(s') ln |r(s) - r(s')| ds ds'

(Munk; the sheet's kinetic energy in the Trefftz plane), the inner integral over a strip taken
in closed form as a 2-D linear source panel (the log kernel integrated against a linear density
over a segment), the outer by Gauss-Legendre (4 points on 6 sub-intervals per strip), so the
self term is exact to the outer rule. The elliptic loading test gives C_L^2 / (pi AR) to 2.2e-3;
the trapezoid wing's C_Di 0.00414 against the ideal 0.00397 (e = 0.96). It is the eighth
functional of the adjoint (`CDi_trefftz`, Dual<18> over the strip pairs' corners): its adjoint
matches central differences to 1e-6, and dCDi/dp through the chain to 1e-7.

**The symmetry-plane cut's chain rule.** `CutMeshByPlanes` records, per prepared vertex, its
source: an input vertex (identity), a crossing of input edge (a, b) at t = d_a / (d_a - d_b)
(a lerp, dt/dy_a = -(1 - t) / (y_b - y_a), dt/dy_b = -t / (y_b - y_a)), or a vertex snapped
onto the plane (its y frozen) -- every vertex within the snap distance is flagged, the ones
already on the plane included, because the perturbed solve snaps them too. `Sensitivity::
d_input_vertex` walks the records back: the wing cut at the plane (939 unknowns) matches central
differences of complete solves to 1.7e-7 on all eight functionals, an icosphere sliced through
its triangles (48 crossing vertices) to 2e-8.

**The uniform source shift**, asked for again: it was built with the forward (section 5,
`Options::zero_net_source`, the default) and is now demonstrated -- on the half wing the P1
source's net flux Q/(V S) is 9.3e-4 before the shift and 3e-18 after, and the shift's derivative
is in the adjoint.

**The adjoint reachable from the application.** `WingAeroMeshSensitivity` (wing_sensitivity.hpp)
differentiates the AERO COPY itself: `BuildAeroMesh` now exposes its loft grid (`AeroLoftInfo`:
rings with stations and parameters, the root bay's end, the port half's reflection map) and its
sealed-section closure (`AeroSection2DFunction`), and with the grid asked for the aero copy is
always the explicit loft over the loft's stations (flaps or not -- without flaps it is the same
surface as the viewport's body, not the same triangles). Each starboard ring vertex is the
planform's placement of the frozen 2-D point, in duals; a root-bay vertex the frozen blend of
the derived section and the section at the bay's end; a port vertex its source's row with y
negated; a vertex snapped onto the plane keeps dy = 0. Checked against central differences of
BuildAeroMesh (wing_ad_check section 5): the half, a symmetric NURBS wing whose root tilts (a
root bay) with a flap at zero, and with the flap at ten degrees, all to 1e-9 relative -- except
the deflected flap's hinge, a chord fraction read off the plan view that the twist turns, which
is frozen (6e-4 on the twist pole, noted). On the application side `FSetup::bGradient` makes
`BuildCase` keep the gradient's records -- per piece the entity, placement, the aero copy in
model coordinates and the placed body; per fused body the fuse steps with both operands as the
boolean took them (the nudged copy when it was) and the boolean's provenance -- and the
`AerotelicGradient` commandlet runs the chain: the planform Jacobian of every wing the
optimisation file names, placed and reflected (affine: the placed perturbed mesh less the placed
mesh), composed through the fuse steps by `MeshBooleanDerivative`, contracted with
`galerkin::Adjoint`'s `d_input_vertex` through the symmetry cut, for CFx..CMz, the wake lift,
the Trefftz drag and the wind-axis CL, CD, CY, Cl, Cm, Cn, at one angle of attack with the
solve's reference area and moment reference held fixed. Variables that are not
`entities[name=<wing>].model.planform.<parameter>` are listed as unsupported (thicknesses belong
to the inner sizing; placements and other bodies' parameters are not differentiated yet).
`tools/galerkin_gradient_opt.py` is the first single-level driver: SLSQP on those gradients
with the file's bounds, an aero objective and functional constraints ("CL_wake >= 0.45"), one
headless UE run per evaluation on a project copy with the trial values set by path, and
`--fd-check` for the end-to-end comparison of a gradient column with central differences of
complete evaluations. The TACS structural chain and its coupling stay with the range optimiser.

**What the end-to-end check found (2026-12-23).** On the Hershey bar (half + image, 3,074
unknowns, 75 s per evaluation) the twist pole's gradient column matched central differences of
complete UE evaluations to 1.7e-6 on all fourteen functionals, but the root chord's read 30% low
(CFz 0.38 against 0.55) at a step of 1.5e-3, and in core the same with the plane off, with
uniform rules and with any crease angle -- while at steps of 1e-4 and 1e-5 it matched to 1e-8. A
scan along the chord showed J smooth to 1e-4 and then jumping by 2e-4 in CFz between +1e-4 and
+2e-4 while every count (unknowns, clones, wake edges, capped panels) stayed and the vertices
moved linearly to 2e-13: the panels that moved were PAIRS of adjacent triangles on the root strip
with opposite Cp changes of 0.09 -- the two halves of a quad whose DIAGONAL had flipped. The loft
splits each strip quad along the shorter (or locally Delaunay) diagonal, a function of the
coordinates, so a design change of a part in ten thousand re-triangulates near-square quads and
the Galerkin solution on them jumps by a few parts in ten thousand. `LoftOptions::fixed_diagonals`
(on for the aero copy whenever its loft grid is asked for, which the gradient path always does)
freezes the diagonal; the only combinatorial rules left are the knife-edge ones, which do not read
the coordinates. With it the root and tip chords match to 5e-8 and 3e-7 at the same step. The
price is mesh quality on sheared strips (a swept or twisted wing's quads want the shorter
diagonal half the time): on my_drone's grid the fixed diagonal moved the Trefftz drag from 0.0621
to 0.0733 and the unknowns from 12,455 to 12,464 -- the same surface, a different and somewhat
worse triangulation, and a measure of how far that grid is from converged; the viewport's body
keeps its own rule, so the gradient path's values are its own. A per-strip majority rule would
keep the quality on sheared strips and still flip on near-square ones; the honest cure is
resolution. A soft
(C1) speed cap was tried against the same symptom first and REJECTED: the capped panels are tip-cap
needles whose normals face +-y, so they never touched CFz, and a differentiable cap made their
velocity derivative (a quadratic's gradient across a 1e-5 height) flow into CFy and CMz with a
size no difference could follow; the hard, frozen clamp stays. The lesson for the optimiser is
general: every piece of the discretisation that reads the geometry to make a discrete choice
is a jump in J, and the gradient is right between the jumps only -- the loft's diagonals were
the one such choice left in the wing's chain; the fuse (its seams move smoothly, its
combinatorics change only when bodies' intersections do) and the rule blend are the others, and
my_drone's unknown count did change (12,451 against 12,459) across a span step of 3e-4, so a fuse
flip is in reach of a line search there. The second thing the chord column exposed is not a
flaw: the project's references follow the planform (S_ref the wings' area, L_ref the root chord
and with it the wake length), so a difference of two complete evaluations differentiates the
coefficients' denominators too; the commandlet now takes `-ReferenceArea=` / `-ReferenceLength=`
and the driver holds the baseline's for every evaluation. With both in place the Hershey bar's
root-chord column matches the end-to-end differences to 8e-6 on all fourteen functionals.

## 10. What this is not (yet)

Flat facets: a quadratic potential on a flat triangle approximates a curved surface to second
order in the geometry, so the cubic convergence of P2 will not show on curved regions until the
mid-edge nodes are placed on the loft and the integrals go to quadrature (curved six-node
elements, Sauter & Schwab's rules for the singular pairs). Gaps under a panel still need
adaptive near-singular outer quadrature. The dense matrix is N^2 doubles. A thin-body
preconditioner that carries the near field. The reference area's own derivative, the trim, the
placement and the other bodies' parameters in the gradient; the structural chain.

References: Morino & Kuo 1974; Morino, Appl. Mech. Rev. 46 (1993) 445; Gennaretti, Calcagno,
Zamboni, Morino, "A high order boundary element formulation for potential incompressible
aerodynamics", Aeronautical Journal 102 (1998) 211; Sauter & Schwab, Boundary Element Methods
(Springer 2011); Steinbach, Numerical Approximation Methods for Elliptic Boundary Value Problems
(2008); Johnson, NASA CR-3079 (1980) appendix D; Graglia, IEEE Trans. AP 41 (1993) 1448;
Wilton et al., IEEE Trans. AP 32 (1984) 276; Dunavant, IJNME 21 (1985) 1129 (the triangle rules).
