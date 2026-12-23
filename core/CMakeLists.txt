cmake_minimum_required(VERSION 3.20)
project(aerotelic_core C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Where the fixture-check executables find their tests/*_fixtures.txt,
# wherever the repository is checked out.
add_compile_definitions(AEROTELIC_TESTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests")

# Reuses the OCCT 7.9.3 dev kit already installed for the Python/pythonocc-core
# build of Aerotelic (see environment.yml), instead of fetching/building OCCT
# separately -- same reasoning as the aerotelic_occt_spike UE plugin.
set(OCCT_ROOT "C:/Users/Matt/micromamba/envs/aerotelic/Library")
set(OCCT_LIBS
	TKernel TKMath TKG2d TKG3d TKGeomAlgo TKGeomBase
	TKBRep TKTopAlgo TKPrim TKBO TKBool TKShHealing TKMesh TKFillet TKOffset TKFeat
	TKDESTEP TKDE TKXSBase TKRWMesh
)
foreach(lib ${OCCT_LIBS})
	list(APPEND OCCT_LINK_LIBS "${OCCT_ROOT}/lib/${lib}.lib")
endforeach()

# yaml-cpp, for the project-file (de)serialization layer. Vendored from
# source and built as a static library with this project's own toolchain
# (third_party/yaml-cpp), rather than linked against the prebuilt
# conda-forge DLL: yaml-cpp's API crosses module boundaries carrying
# std::string/std::vector-heavy YAML::Node values, and a DLL built by a
# different toolchain/CRT config than the consumer caused a real
# STATUS_HEAP_CORRUPTION crash when embedded in Unreal Engine (allocated in
# one CRT heap, freed in another). A statically-linked, same-toolchain build
# has no separate heap to mismatch.
set(YAMLCPP_SRC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/yaml-cpp")
set(YAMLCPP_INCLUDE_DIR "${YAMLCPP_SRC_DIR}/include")
set(YAMLCPP_LIB "${YAMLCPP_SRC_DIR}/build/Release/yaml-cpp.lib")

add_library(aerotelic_core STATIC
	src/nurbs.cpp
	src/airfoil.cpp
	src/airfoil_dat.cpp
	src/primitive_model.cpp
	src/feature_tree.cpp
	src/wing_model.cpp
	src/section_cut.cpp
	src/panel_integrals.cpp
	src/panel_method.cpp
	src/wing_panels.cpp
	src/panel_loads.cpp
	# The panel method on the body triangulation (2026-11-15): constant
	# source/doublet triangles, the mesh every other analysis uses.
	src/tri_panel.cpp
	# The Galerkin panel method spike (2026-12-22): continuous quadratic
	# doublet, linear source, on the same triangulation and wake plan.
	src/galerkin_panel.cpp
	# Flight loads, stage 4 (2026-11-14): the rigid trim and the panel
	# pressures carried onto the structural shells.
	src/aero_trim.cpp
	src/aero_loads.cpp
	# Load cases (2026-11-15): the V-n envelope, the aero and structural
	# cases the analyses are run for, saved with the project.
	src/load_cases.cpp
	# The optimisation process file (2026-12-07): one standalone YAML per run
	# of range_opt.py -- variables, constraints, load-case choice, run settings.
	src/optimization_spec.cpp
	# Build-and-measure for the wing-authoring agent (2026-12-08): a wing
	# read back as the numbers a designer checks, and its JSON.
	src/wing_measure.cpp
	src/wing_sensitivity.cpp
	# and its translation layer: design quantities -> a wing spec.
	src/wing_author.cpp
	src/colormaps.cpp
	src/nacelle_model.cpp
	src/lofted_nacelle_model.cpp
	src/propeller_model.cpp
	src/fuselage_model.cpp
	src/project_yaml.cpp
	src/step_export.cpp
	src/mesh.cpp
	src/sdf.cpp
	src/mesh_boolean.cpp
	src/pdf3d.cpp
	src/dust_case.cpp
	src/mass_properties.cpp
	src/units.cpp
	src/materials.cpp
	# Composite laminates (2026-11-12): classical lamination theory, the
	# stacking notation, Tsai-Wu; and the kinematic drape of a ply over a
	# surface (the pin-jointed net), for the fibre directions the analysis
	# gives Kratos.
	src/laminate.cpp
	src/drape.cpp
	src/body_structure.cpp
	src/structure_plan.cpp
	src/mesh_cut.cpp
	# The rib discs in core (2026-12-11): a planar constrained Delaunay
	# triangulation and the discs with their node formulas (replaces rib_gmsh.py).
	src/cdt2.cpp
	src/rib_discs.cpp
	# Section aerodynamics: the in-house FFT (replaceable, see fft.hpp), the
	# spectral helpers and periodic spline it feeds, Theodorsen's map, and
	# the method registry with the shared viscous cues.
	src/fft.cpp
	src/fourier_periodic.cpp
	src/periodic_spline.cpp
	src/conformal_airfoil.cpp
	src/section_aero.cpp
	src/vortex_panel.cpp
	src/ibl_airfoil.cpp
	src/section_aero_panel.cpp
	# Shewchuk's exact geometric predicates (public domain), compiled as C
	# with strict IEEE rounding: the adaptive arithmetic is defeated by
	# fast-math style reassociation.
	third_party/predicates/predicates.c
)
set_source_files_properties(third_party/predicates/predicates.c PROPERTIES COMPILE_OPTIONS "/fp:strict")
# predicates.c has a routine called compress() (it compresses an expansion),
# which is also zlib's entry point: linking the standalone application, whose
# engine modules pull in zlibstatic, failed with LNK2005 "compress already
# defined". It is internal to that translation unit (predicates.h does not
# declare it), so it is renamed at compile time rather than patching the
# vendored source.
set_source_files_properties(third_party/predicates/predicates.c PROPERTIES COMPILE_DEFINITIONS "compress=aerotelic_predicates_compress")
target_include_directories(aerotelic_core PUBLIC include "${OCCT_ROOT}/include/opencascade" "${YAMLCPP_INCLUDE_DIR}")
target_link_libraries(aerotelic_core PUBLIC ${OCCT_LINK_LIBS} "${YAMLCPP_LIB}")
target_compile_definitions(aerotelic_core PUBLIC YAML_CPP_STATIC_DEFINE)

# The material presets are data, not code: data/materials_presets.yaml, a
# human-readable file whose every row cites a source that may be
# redistributed. Its bytes are embedded into the library (src/materials.cpp
# includes the generated array), so the application needs no file beside
# it at run time. The file is read at configure time; listing it as a
# configure dependency makes an edit re-run configure, and configure_file
# only touches the generated header when the bytes changed, so nothing
# recompiles needlessly. data/materials_restricted.yaml -- the sources
# whose terms restrict redistribution -- is deliberately NOT embedded; the
# tests read it from AEROTELIC_DATA_DIR to check that it parses.
set(MATERIALS_PRESETS_YAML "${CMAKE_CURRENT_SOURCE_DIR}/data/materials_presets.yaml")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${MATERIALS_PRESETS_YAML}")
file(READ "${MATERIALS_PRESETS_YAML}" MATERIALS_PRESETS_HEX HEX)
string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," MATERIALS_PRESETS_BYTES "${MATERIALS_PRESETS_HEX}")
string(REGEX REPLACE "((0x[0-9a-f][0-9a-f],){24})" "\\1\n" MATERIALS_PRESETS_BYTES "${MATERIALS_PRESETS_BYTES}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/generated/materials_presets_yaml.inc.tmp" "// Generated from core/data/materials_presets.yaml by CMake: edit the YAML, not this.\n${MATERIALS_PRESETS_BYTES}\n")
configure_file("${CMAKE_CURRENT_BINARY_DIR}/generated/materials_presets_yaml.inc.tmp" "${CMAKE_CURRENT_BINARY_DIR}/generated/materials_presets_yaml.inc" COPYONLY)
target_include_directories(aerotelic_core PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")
add_compile_definitions(AEROTELIC_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")

# The STEP writer the application runs as a separate process (see
# src/tools/step_writer.cpp): the STEP + XCAF toolkits, which the
# application itself must not load.
add_executable(aerotelic_step_writer src/tools/step_writer.cpp)
target_include_directories(aerotelic_step_writer PRIVATE "${OCCT_ROOT}/include/opencascade")
foreach(lib TKernel TKMath TKG2d TKG3d TKGeomBase TKGeomAlgo TKBRep TKTopAlgo
		TKDE TKXSBase TKDESTEP TKCDF TKLCAF TKXCAF TKVCAF TKV3d TKService)
	target_link_libraries(aerotelic_step_writer PRIVATE "${OCCT_ROOT}/lib/${lib}.lib")
endforeach()

add_executable(step_writer_check tests/step_writer_check.cpp)
target_link_libraries(step_writer_check PRIVATE aerotelic_core)
target_compile_definitions(step_writer_check PRIVATE AEROTELIC_STEP_WRITER="$<TARGET_FILE:aerotelic_step_writer>")
add_dependencies(step_writer_check aerotelic_step_writer)

# The span-loading optimiser (src/tools/span_load_optimizer.cpp): Nelder-Mead
# on a project's wing and tailplane chord and twist poles through the panel
# method, for a lift distribution as near an ellipse as they allow.
add_executable(span_load_optimizer src/tools/span_load_optimizer.cpp)
target_link_libraries(span_load_optimizer PRIVATE aerotelic_core)

add_executable(nurbs_fixture_check tests/nurbs_fixture_check.cpp)
target_link_libraries(nurbs_fixture_check PRIVATE aerotelic_core)

add_executable(airfoil_fixture_check tests/airfoil_fixture_check.cpp)
target_link_libraries(airfoil_fixture_check PRIVATE aerotelic_core)

add_executable(airfoil_blend_check tests/airfoil_blend_check.cpp)
target_link_libraries(airfoil_blend_check PRIVATE aerotelic_core)

add_executable(airfoil_dat_check tests/airfoil_dat_check.cpp)
target_link_libraries(airfoil_dat_check PRIVATE aerotelic_core)

add_executable(primitive_fixture_check tests/primitive_fixture_check.cpp)
target_link_libraries(primitive_fixture_check PRIVATE aerotelic_core)

add_executable(feature_tree_check tests/feature_tree_check.cpp)
target_link_libraries(feature_tree_check PRIVATE aerotelic_core)

add_executable(wing_fixture_check tests/wing_fixture_check.cpp)
target_link_libraries(wing_fixture_check PRIVATE aerotelic_core)

add_executable(wing_structure_check tests/wing_structure_check.cpp)
target_link_libraries(wing_structure_check PRIVATE aerotelic_core)

add_executable(frame_structure_check tests/frame_structure_check.cpp)
target_link_libraries(frame_structure_check PRIVATE aerotelic_core)

add_executable(wing_mesh_probe tests/wing_mesh_probe.cpp)
target_link_libraries(wing_mesh_probe PRIVATE aerotelic_core)

add_executable(make_test_internal_geometry tests/make_test_internal_geometry.cpp)
target_link_libraries(make_test_internal_geometry PRIVATE aerotelic_core)

add_executable(section_cut_check tests/section_cut_check.cpp)
target_link_libraries(section_cut_check PRIVATE aerotelic_core)

add_executable(flap_mesh_check tests/flap_mesh_check.cpp)
target_link_libraries(flap_mesh_check PRIVATE aerotelic_core)

add_executable(panel_integrals_check tests/panel_integrals_check.cpp)
target_link_libraries(panel_integrals_check PRIVATE aerotelic_core)

add_executable(panel_method_check tests/panel_method_check.cpp)
target_link_libraries(panel_method_check PRIVATE aerotelic_core)

add_executable(wing_panels_check tests/wing_panels_check.cpp)
target_link_libraries(wing_panels_check PRIVATE aerotelic_core)

add_executable(panel_loads_check tests/panel_loads_check.cpp)
target_link_libraries(panel_loads_check PRIVATE aerotelic_core)

add_executable(aero_trim_check tests/aero_trim_check.cpp)
target_link_libraries(aero_trim_check PRIVATE aerotelic_core)

add_executable(panel_p38_check tests/panel_p38_check.cpp)
target_link_libraries(panel_p38_check PRIVATE aerotelic_core)

add_executable(panel_scratch tests/panel_scratch.cpp)
target_link_libraries(panel_scratch PRIVATE aerotelic_core)
add_executable(panel_p38_config_check tests/panel_p38_config_check.cpp)
target_link_libraries(panel_p38_config_check PRIVATE aerotelic_core)
add_executable(tri_panel_check tests/tri_panel_check.cpp)
target_link_libraries(tri_panel_check PRIVATE aerotelic_core)
add_executable(galerkin_panel_check tests/galerkin_panel_check.cpp)
target_link_libraries(galerkin_panel_check PRIVATE aerotelic_core)
add_executable(galerkin_gate tests/galerkin_gate.cpp)   # the go/no-go study: sphere, wings; MachLine when present
target_link_libraries(galerkin_gate PRIVATE aerotelic_core)
add_executable(galerkin_probe tests/galerkin_probe.cpp)   # scratch diagnostics on a lifting wing
target_link_libraries(galerkin_probe PRIVATE aerotelic_core)
add_executable(wing_ad_check tests/wing_ad_check.cpp)
target_link_libraries(wing_ad_check PRIVATE aerotelic_core)
add_executable(rib_discs_check tests/rib_discs_check.cpp)
target_link_libraries(rib_discs_check PRIVATE aerotelic_core)

add_executable(nacelle_fixture_check tests/nacelle_fixture_check.cpp)
target_link_libraries(nacelle_fixture_check PRIVATE aerotelic_core)

add_executable(lofted_nacelle_fixture_check tests/lofted_nacelle_fixture_check.cpp)
target_link_libraries(lofted_nacelle_fixture_check PRIVATE aerotelic_core)

add_executable(propeller_fixture_check tests/propeller_fixture_check.cpp)
target_link_libraries(propeller_fixture_check PRIVATE aerotelic_core)

add_executable(fuselage_fixture_check tests/fuselage_fixture_check.cpp)
target_link_libraries(fuselage_fixture_check PRIVATE aerotelic_core)

add_executable(wing_propeller_roundtrip_check tests/wing_propeller_roundtrip_check.cpp)
target_link_libraries(wing_propeller_roundtrip_check PRIVATE aerotelic_core)

add_executable(project_yaml_check tests/project_yaml_check.cpp)
target_link_libraries(project_yaml_check PRIVATE aerotelic_core)

add_executable(optimization_spec_check tests/optimization_spec_check.cpp)
target_link_libraries(optimization_spec_check PRIVATE aerotelic_core)

add_executable(wing_measure_check tests/wing_measure_check.cpp)
target_link_libraries(wing_measure_check PRIVATE aerotelic_core)

add_executable(wing_author_check tests/wing_author_check.cpp)
target_link_libraries(wing_author_check PRIVATE aerotelic_core)

# The authoring agent's command line (ue/tools/wing_author.py runs it):
# intent -> project file + measurement, without the application.
add_executable(wing_author_cli tools/wing_author_cli.cpp)
target_link_libraries(wing_author_cli PRIVATE aerotelic_core)

add_executable(mesh_check tests/mesh_check.cpp)
target_link_libraries(mesh_check PRIVATE aerotelic_core)

add_executable(sdf_check tests/sdf_check.cpp)
target_link_libraries(sdf_check PRIVATE aerotelic_core)

add_executable(mesh_boolean_check tests/mesh_boolean_check.cpp)
target_link_libraries(mesh_boolean_check PRIVATE aerotelic_core)
add_executable(mesh_boolean_ad_check tests/mesh_boolean_ad_check.cpp)
target_link_libraries(mesh_boolean_ad_check PRIVATE aerotelic_core)
add_executable(wing_chain_check tests/wing_chain_check.cpp)   # needs MachLine's adjoint build; run by hand
target_link_libraries(wing_chain_check PRIVATE aerotelic_core)

add_executable(pdf3d_check tests/pdf3d_check.cpp)
target_link_libraries(pdf3d_check PRIVATE aerotelic_core)

add_executable(dust_case_check tests/dust_case_check.cpp)
target_link_libraries(dust_case_check PRIVATE aerotelic_core)

add_executable(mass_properties_check tests/mass_properties_check.cpp)
target_link_libraries(mass_properties_check PRIVATE aerotelic_core)

add_executable(units_check tests/units_check.cpp)
target_link_libraries(units_check PRIVATE aerotelic_core)

add_executable(body_structure_check tests/body_structure_check.cpp)
target_link_libraries(body_structure_check PRIVATE aerotelic_core)

add_executable(mesh_cut_check tests/mesh_cut_check.cpp)
target_link_libraries(mesh_cut_check PRIVATE aerotelic_core)

add_executable(fft_check tests/fft_check.cpp)
target_link_libraries(fft_check PRIVATE aerotelic_core)

add_executable(conformal_check tests/conformal_check.cpp)
target_link_libraries(conformal_check PRIVATE aerotelic_core)

add_executable(nurbs_approx_check tests/nurbs_approx_check.cpp)
target_link_libraries(nurbs_approx_check PRIVATE aerotelic_core)

add_executable(section_aero_check tests/section_aero_check.cpp)
target_link_libraries(section_aero_check PRIVATE aerotelic_core)

add_executable(vortex_panel_check tests/vortex_panel_check.cpp)
target_link_libraries(vortex_panel_check PRIVATE aerotelic_core)

add_executable(ibl_check tests/ibl_check.cpp)
target_link_libraries(ibl_check PRIVATE aerotelic_core)

add_executable(laminate_check tests/laminate_check.cpp)
target_link_libraries(laminate_check PRIVATE aerotelic_core)

add_executable(drape_check tests/drape_check.cpp)
target_link_libraries(drape_check PRIVATE aerotelic_core)

