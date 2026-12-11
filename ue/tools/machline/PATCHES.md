# MachLine as built for Aerotelic (2026-12-11)

Source: https://github.com/usuaero/MachLine (MIT; LICENSE beside this file),
cloned 2026-12-11 into `devel_1\machline_spike\MachLine`. `machline.exe` here is
the `default` Makefile target (`-O2 -fdefault-real-8 -fopenmp`) built on
Windows with conda-forge gfortran 15.2 from the Kratos environment
(`micromamba\envs\Kratos\Library\bin\gfortran.exe`); the five runtime DLLs
beside it come from the same place, so the executable needs nothing on PATH.

Two source patches, both in the spike tree (not upstream):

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

Known limits met in use: at ~26,000 panels / 13,000 vertices MachLine stopped
with "Failed to find t_p for placing a cloned control point" (its clone
placement at a mirrored, cloned trailing-edge vertex); the `higher`
singularity order blew up (Cp -118) on my_drone's coarse wing where `lower`
was fine; the result moves ~12% between control-point offsets of 1.1e-5 and
1e-3 on that mesh. The default 90-degree wake-shedding angle also flags a
wing's tip-cap rim edges (normals near perpendicular); 120 degrees sheds from
the trailing edge alone but leaves a Cp spike at the uncloned tip edge, so 90
is kept.
