cmake_minimum_required(VERSION 3.22)
project(box3d_solver_experiment LANGUAGES C CXX)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

# The repository applies this deterministic-math option directory-wide. The
# private experiment targets live in this parent directory, so mirror it on
# every experiment target (including the benchmark and shared humanoid code).
function(b3_experiment_set_deterministic_math target)
	if (CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
		if (CMAKE_C_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC")
			target_compile_options(${target} PRIVATE /clang:-ffp-contract=off)
		else()
			target_compile_options(${target} PRIVATE -ffp-contract=off)
		endif()
	endif()
endfunction()

# Reuse the repository's top-level configuration and compiler feature selection.
# The ordinary engine target is not linked into this experiment.
set(BOX3D_SAMPLES OFF CACHE BOOL "" FORCE)
set(BOX3D_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BOX3D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BOX3D_DOCS OFF CACHE BOOL "" FORCE)
# The native top-level build defaults heavy validation ON. Since Box3D is
# nested here, its PROJECT_IS_TOP_LEVEL option block is skipped unless we set
# this explicitly. Keep the candidate engine build comparable to native.
set(BOX3D_VALIDATE ON CACHE BOOL "Enable heavy validation" FORCE)
add_subdirectory(.. box3d)
set_target_properties(box3d PROPERTIES EXCLUDE_FROM_ALL TRUE)

set(BOX3D_EXPERIMENTAL_JOINT_BACKEND "CG" CACHE STRING "Articulated experiment backend (CG or LDLT)")
set_property(CACHE BOX3D_EXPERIMENTAL_JOINT_BACKEND PROPERTY STRINGS CG LDLT)
if (NOT BOX3D_EXPERIMENTAL_JOINT_BACKEND STREQUAL "CG" AND
	NOT BOX3D_EXPERIMENTAL_JOINT_BACKEND STREQUAL "LDLT")
	message(FATAL_ERROR "BOX3D_EXPERIMENTAL_JOINT_BACKEND must be CG or LDLT")
endif()

# Compile a private copy of the engine with only its solver translation unit
# replaced by the Experiment copy. Production src/ files remain untouched.
file(GLOB BOX3D_EXPERIMENT_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../src/*.c")
list(FILTER BOX3D_EXPERIMENT_SOURCES EXCLUDE REGEX "src/(solver|support_wide4|support_wide8)\\.c$")
if (BOX3D_EXPERIMENTAL_SUPPORT_CHAINS)
	# The repository adds these optional translation units only when this
	# feature is enabled. They were excluded from the GLOB above to avoid
	# empty translation units in the default configuration.
	list(APPEND BOX3D_EXPERIMENT_SOURCES
		"${CMAKE_CURRENT_SOURCE_DIR}/../src/support_wide4.c"
		"${CMAKE_CURRENT_SOURCE_DIR}/../src/support_wide8.c"
	)
endif()
list(APPEND BOX3D_EXPERIMENT_SOURCES
	"${CMAKE_CURRENT_SOURCE_DIR}/engine/solver.c"
	"${CMAKE_CURRENT_SOURCE_DIR}/linear_solver.c"
)

add_library(box3d_experiment STATIC ${BOX3D_EXPERIMENT_SOURCES})
target_include_directories(box3d_experiment
	PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../include"
	PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../src"
	"${CMAKE_CURRENT_SOURCE_DIR}"
)
set_target_properties(box3d_experiment PROPERTIES
	C_STANDARD 17
	C_STANDARD_REQUIRED YES
	C_EXTENSIONS YES
)
if (BOX3D_EXPERIMENTAL_JOINT_BACKEND STREQUAL "CG")
	target_compile_definitions(box3d_experiment PRIVATE BOX3D_EXPERIMENTAL_JOINT_BACKEND_CG)
else()
	target_compile_definitions(box3d_experiment PRIVATE BOX3D_EXPERIMENTAL_JOINT_BACKEND_LDLT)
endif()
set(BOX3D_EXPERIMENT_SIMD_DEFINITIONS "")
set(BOX3D_EXPERIMENT_SIMD_OPTIONS "")
if (BOX3D_DISABLE_SIMD)
	set(BOX3D_EXPERIMENT_SIMD_DEFINITIONS BOX3D_DISABLE_SIMD)
elseif (EMSCRIPTEN)
	set(BOX3D_EXPERIMENT_SIMD_OPTIONS -msimd128 -msse2)
endif()
target_compile_definitions(box3d_experiment PRIVATE ${BOX3D_EXPERIMENT_SIMD_DEFINITIONS})
if (BOX3D_VALIDATE)
	target_compile_definitions(box3d_experiment PRIVATE BOX3D_VALIDATE)
endif()
foreach(feature BOX3D_EXPERIMENTAL_AXIAL_STACKS BOX3D_EXPERIMENTAL_SUPPORT_CHAINS
		BOX3D_EXPERIMENTAL_JOINT_ISLAND_CHAINS BOX3D_EXPERIMENTAL_STATIONARY_GYRO_CHAINS)
	if (${feature})
		target_compile_definitions(box3d_experiment PRIVATE ${feature})
	endif()
endforeach()
target_compile_options(box3d_experiment PRIVATE ${BOX3D_EXPERIMENT_SIMD_OPTIONS})
b3_experiment_set_deterministic_math(box3d_experiment)
if (MSVC)
	if (CMAKE_C_COMPILER_ID STREQUAL "Clang")
		target_compile_options(box3d_experiment PRIVATE /W4 -Wmissing-prototypes)
	else()
		target_compile_options(box3d_experiment PRIVATE /Wall /wd4820 /wd5045 /wd4061 /wd4711 /wd4710)
	endif()
elseif (MINGW OR APPLE OR UNIX)
	target_compile_options(box3d_experiment PRIVATE -Wmissing-prototypes -Wall -Wextra -pedantic -Wno-unused-value)
endif()
if (MSVC AND NOT BOX3D_DISABLE_SIMD AND NOT CMAKE_C_COMPILER_ID STREQUAL "Clang" AND
	CMAKE_C_COMPILER_ARCHITECTURE_ID MATCHES "^(x64|X86)$")
	set_source_files_properties("${CMAKE_CURRENT_SOURCE_DIR}/../src/wide8.c" PROPERTIES COMPILE_OPTIONS "/arch:AVX2")
	if (BOX3D_EXPERIMENTAL_SUPPORT_CHAINS)
		set_source_files_properties("${CMAKE_CURRENT_SOURCE_DIR}/../src/support_wide8.c" PROPERTIES COMPILE_OPTIONS "/arch:AVX2")
	endif()
endif()
if (BOX3D_DOUBLE_PRECISION)
	target_compile_definitions(box3d_experiment PUBLIC BOX3D_DOUBLE_PRECISION)
endif()
if (BOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(box3d_experiment PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()
if (UNIX AND NOT APPLE AND NOT EMSCRIPTEN)
	target_link_libraries(box3d_experiment PUBLIC m)
endif()

# The humanoid benchmark needs only shared/human.c, not the entire shared library.
add_library(experiment_human STATIC ../shared/human.c ../shared/utils.c)
b3_experiment_set_deterministic_math(experiment_human)
target_include_directories(experiment_human PUBLIC ../shared)
target_link_libraries(experiment_human PUBLIC box3d_experiment)
set_target_properties(experiment_human PROPERTIES
	C_STANDARD 17
	C_STANDARD_REQUIRED YES
	C_EXTENSIONS NO
)

# This standalone test exercises BOTH CG and LDLT in one executable.
# Build it only in the CG configuration to avoid compiling/running an identical
# test binary twice across the two backend build directories.
if (BOX3D_EXPERIMENTAL_JOINT_BACKEND STREQUAL "CG")
	add_executable(experiment_linear_solver_checks linear_solver_checks.c)
	b3_experiment_set_deterministic_math(experiment_linear_solver_checks)
	target_include_directories(experiment_linear_solver_checks PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
	target_link_libraries(experiment_linear_solver_checks PRIVATE box3d_experiment)
	if (UNIX AND NOT APPLE AND NOT EMSCRIPTEN)
		target_link_libraries(experiment_linear_solver_checks PRIVATE m)
	endif()
	set_target_properties(experiment_linear_solver_checks PROPERTIES
		C_STANDARD 17
		C_STANDARD_REQUIRED YES
		C_EXTENSIONS NO
	)
	
endif()

# Build the identical benchmark harness against the untouched production engine.
# This is the differential reference for every experimental scene, including
# branching revolute trees; never compare different benchmark implementations.
add_library(experiment_human_native STATIC ../shared/human.c ../shared/utils.c)
b3_experiment_set_deterministic_math(experiment_human_native)
target_include_directories(experiment_human_native PUBLIC ../shared)
target_link_libraries(experiment_human_native PUBLIC box3d)
set_target_properties(experiment_human_native PROPERTIES
	C_STANDARD 17
	C_STANDARD_REQUIRED YES
	C_EXTENSIONS NO
)

add_executable(experiment_ragdoll_stability_native ragdoll_stability.cpp)
b3_experiment_set_deterministic_math(experiment_ragdoll_stability_native)
target_include_directories(experiment_ragdoll_stability_native PRIVATE ../shared engine)
target_compile_definitions(experiment_ragdoll_stability_native PRIVATE BOX3D_EXPERIMENT_NATIVE_REFERENCE)
target_link_libraries(experiment_ragdoll_stability_native PRIVATE experiment_human_native)
set_target_properties(experiment_ragdoll_stability_native PROPERTIES
	OUTPUT_NAME experiment_ragdoll_stability_native
	CXX_STANDARD 17
	CXX_STANDARD_REQUIRED YES
	CXX_EXTENSIONS NO
)

add_executable(experiment_ragdoll_stability ragdoll_stability.cpp)
b3_experiment_set_deterministic_math(experiment_ragdoll_stability)
target_include_directories(experiment_ragdoll_stability PRIVATE ../shared engine)
if (BOX3D_EXPERIMENTAL_JOINT_BACKEND STREQUAL "CG")
	target_compile_definitions(experiment_ragdoll_stability PRIVATE BOX3D_EXPERIMENTAL_JOINT_BACKEND_CG)
else()
	target_compile_definitions(experiment_ragdoll_stability PRIVATE BOX3D_EXPERIMENTAL_JOINT_BACKEND_LDLT)
endif()
set_target_properties(experiment_ragdoll_stability PROPERTIES
	CXX_STANDARD 17
	CXX_STANDARD_REQUIRED YES
	CXX_EXTENSIONS NO
)
target_link_libraries(experiment_ragdoll_stability PRIVATE experiment_human)

if (BOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(experiment_ragdoll_stability experiment_human PROPERTIES
		COMPILE_WARNING_AS_ERROR ON
	)
	if (TARGET experiment_linear_solver_checks)
		set_target_properties(experiment_linear_solver_checks PROPERTIES COMPILE_WARNING_AS_ERROR ON)
	endif()
endif()
