cmake_minimum_required(VERSION 3.22)
project(box3d_solver_experiment LANGUAGES C CXX)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

# Build the repository's normal engine as a dependency, without modifying its
# source list, solver selection, or public API.
set(BOX3D_SAMPLES OFF CACHE BOOL "" FORCE)
set(BOX3D_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BOX3D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BOX3D_DOCS OFF CACHE BOOL "" FORCE)
add_subdirectory(.. box3d)

# The copied ragdoll benchmark uses the repository's shared humanoid definition.
add_subdirectory(../shared shared)

add_executable(experiment_linear_solver_checks linear_solver_checks.c linear_solver.c)
target_include_directories(experiment_linear_solver_checks PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
set_target_properties(experiment_linear_solver_checks PROPERTIES
	C_STANDARD 17
	C_STANDARD_REQUIRED YES
	C_EXTENSIONS NO
)

add_executable(experiment_ragdoll_stability ragdoll_stability.cpp)
target_include_directories(experiment_ragdoll_stability PRIVATE ../shared)
set_target_properties(experiment_ragdoll_stability PROPERTIES
	CXX_STANDARD 17
	CXX_STANDARD_REQUIRED YES
	CXX_EXTENSIONS NO
)
target_link_libraries(experiment_ragdoll_stability PRIVATE box3d shared)

if (BOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(experiment_linear_solver_checks experiment_ragdoll_stability PROPERTIES
		COMPILE_WARNING_AS_ERROR ON
	)
endif()
