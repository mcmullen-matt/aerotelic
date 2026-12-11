# MachLine as built for Aerotelic (2026-12-11)

Source: https://github.com/usuaero/MachLine (MIT; LICENSE beside this file),
cloned 2026-12-11 into `devel_1\machline_spike\MachLine`. `machline.exe` here is
the `default` Makefile target (`-O2 -fdefault-real-8 -fopenmp`) built on
Windows with conda-forge gfortran 15.2 from the Kratos environment
(`micromamba\envs\Kratos\Library\bin\gfortran.exe`); the five runtime DLLs
beside it come from the same place, so the executable needs nothing on PATH.

Source patches, all in the spike tree (not upstream):

1. **Format descriptors without commas** -- twenty `write` statements use
   formats such as `'(a i7 a)'` (`common/*.f90`, `src/*.f90`); gfortran 15
   refuses them at run time ("Missing comma between descriptors") on the first
   verbose line. A regex inserted the commas: `'(a, i7, a)'`. No behaviour change.

2. **Fixed-size clone array** -- `src/surface_mesh.f90`, subroutine
   `surface_mesh_clone_vertices`: `allocate(i_panels_between_all(20, N_boba+1))`
   with the comment "I'm hoping we don't ever have more than 20 panels here".
   A trailing-edge vertex of a lofted wing at its tip can carry more (24 on
   my_drone's wing), which was an out-of-bounds write (a silent exit 116 in the
   release build). Now sized to `this%vertices(i_jango)%panels%len()`.

3. **Prescribed wake** (2026-12-11, after my_drone's fused airframe came out
   as C_L 423) -- a new input key `geometry.wake_model.wake_edges_file`
   naming a plain-text file:

   ```
   N_strips N_points
   i1 i2            (per strip: the shedding edge's two vertices, 1-based in the mesh file's order)
   x y z            (N_points rows: the sheet's long edge leaving i1, the first row at the vertex)
   x y z            (N_points rows: the same leaving i2)
   ```

   When given, these edges shed (the shedding-angle rule is not consulted)
   and every strip's vertices follow its two rails instead of running
   straight along the freestream; `N_panels` becomes `N_points - 1`. Edges
   touching the mirror plane behave as before (the rails of a mirrored
   strip are mirrored). Files: `base_geom.f90` (`edge%wake_path`),
   `surface_mesh.f90` (`read_wake_edges_file`, `characterize_edges`,
   `init_wake`), `wake_mesh.f90` and `wake_strip.f90` (optional rails).
   Checked: on the fused airframe the same 76 edges with straight 2- and
   3-point rails reproduce MachLine's own result to eight digits.
   Aerotelic writes the file from `tripanel::PlanWakes` -- the tagged
   trailing edges, the rim/centreline/buried rules, the routing around
   bodies downstream -- so MachLine solves with the in-house wake.

4. **Control-point placement loop capped** -- `surface_mesh.f90`,
   `get_cp_locs_vertex_based_interior`: the `get_back_in_loop` reflections
   could cycle for ever (seen on a mesh whose triangles had been re-sorted by
   normal); they now stop after 50 with a warning.

Known limits met in use: at ~26,000 panels / 13,000 vertices MachLine stopped
with "Failed to find t_p for placing a cloned control point" (its clone
placement at a mirrored, cloned trailing-edge vertex); the `higher`
singularity order blew up (Cp -118) on my_drone's coarse wing where `lower`
was fine; the result moves ~12% between control-point offsets of 1.1e-5 and
1e-3 on that mesh.

MachLine's own wake rule and the fused airframe (2026-12-11 diagnosis): the
90-degree shedding angle flags a wing's tip-cap rim, a wing-fuselage junction
and a flat cowling nose's rim (a disc meeting a cylinder is exactly 90), and
a sheet from a nose rim runs back through its body (Cp -3e4); the "top" panel
of a shedding edge is whichever of its two triangles comes first in the file,
so a trailing edge whose pairs alternate in file order (a boolean's output)
loses its circulation wherever two neighbouring edges disagree; and a sheet
is always straight, so a boom's sheet ran through the fuselage tail (Cp
-1.6e5). Aerotelic therefore writes every shedding edge's triangles lower
side first and hands over its own planned wake (patch 3); MachLine's rule
stays available in the Panel dialog with a 120-degree default.
