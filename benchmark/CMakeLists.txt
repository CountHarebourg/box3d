# Benchmark app

set(BOX3D_BENCHMARK_FILES
	main.c
	mesh_benchmark.c
	mesh_benchmark.h
)

add_executable(benchmark ${BOX3D_BENCHMARK_FILES})

set_target_properties(benchmark PROPERTIES
	C_STANDARD 17
	C_STANDARD_REQUIRED YES
	C_EXTENSIONS NO
)

if (BOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(benchmark PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()

target_link_libraries(benchmark PRIVATE box3d shared)

source_group(TREE ${CMAKE_CURRENT_SOURCE_DIR} PREFIX "" FILES ${BOX3D_BENCHMARK_FILES})
# Mesh drop soak. Uses internal threads, so it needs the static library.
if (NOT BUILD_SHARED_LIBS)
	add_executable(mesh_soak mesh_soak.c)

	set_target_properties(mesh_soak PROPERTIES
		C_STANDARD 17
		C_STANDARD_REQUIRED YES
		C_EXTENSIONS NO
	)

	if (BOX3D_COMPILE_WARNING_AS_ERROR)
		set_target_properties(mesh_soak PROPERTIES COMPILE_WARNING_AS_ERROR ON)
	endif()

	target_include_directories(mesh_soak PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
	target_link_libraries(mesh_soak PRIVATE box3d shared)
endif()

# Headless Ghost Collisions sample. Counts ghost manifolds per scene and body.
add_executable(ghost_scan ghost_scan.c)

set_target_properties(ghost_scan PROPERTIES
	C_STANDARD 17
	C_STANDARD_REQUIRED YES
	C_EXTENSIONS NO
)

if (BOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(ghost_scan PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()

target_link_libraries(ghost_scan PRIVATE box3d shared)

# Headless tall-stack stability and timing regression benchmark.
add_executable(stack_stability stack_stability.cpp)
set_target_properties(stack_stability PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
if (BOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(stack_stability PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()
target_link_libraries(stack_stability PRIVATE box3d)

if (BOX3D_EXPERIMENTAL_AXIAL_STACKS)
	add_executable(axial_stack_checks axial_stack_checks.cpp)
	set_target_properties(axial_stack_checks PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
	if (BOX3D_COMPILE_WARNING_AS_ERROR)
		set_target_properties(axial_stack_checks PROPERTIES COMPILE_WARNING_AS_ERROR ON)
	endif()
	target_link_libraries(axial_stack_checks PRIVATE box3d)
endif()

if (BOX3D_EXPERIMENTAL_SUPPORT_CHAINS)
    add_executable(support_chain_checks support_chain_checks.cpp)
    set_target_properties(support_chain_checks PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
    if (BOX3D_COMPILE_WARNING_AS_ERROR)
        set_target_properties(support_chain_checks PROPERTIES COMPILE_WARNING_AS_ERROR ON)
    endif()
    target_link_libraries(support_chain_checks PRIVATE box3d)
endif()

# Compare state fingerprints across native and experimental builds.
add_executable(joint_state_checks joint_state_checks.cpp)
set_target_properties(joint_state_checks PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
if (BOX3D_COMPILE_WARNING_AS_ERROR)
    set_target_properties(joint_state_checks PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()
target_link_libraries(joint_state_checks PRIVATE box3d)

# Exact differential body-motion checks for the general contact holdouts.
add_executable(general_state_checks general_state_checks.c)
set_target_properties(general_state_checks PROPERTIES C_STANDARD 17 C_STANDARD_REQUIRED YES C_EXTENSIONS NO)
if (BOX3D_COMPILE_WARNING_AS_ERROR)
    set_target_properties(general_state_checks PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()
target_link_libraries(general_state_checks PRIVATE box3d shared)

# Gameplay physics stability holdouts, independent of solver configuration.
add_executable(gameplay_stability gameplay_stability.cpp)
set_target_properties(gameplay_stability PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
if (BOX3D_COMPILE_WARNING_AS_ERROR)
    set_target_properties(gameplay_stability PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()
target_link_libraries(gameplay_stability PRIVATE box3d)

if (BOX3D_EXPERIMENTAL_STATIONARY_GYRO_CHAINS)
    add_executable(stationary_gyro_checks stationary_gyro_checks.cpp)
    set_target_properties(stationary_gyro_checks PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
    if (BOX3D_COMPILE_WARNING_AS_ERROR)
        set_target_properties(stationary_gyro_checks PROPERTIES COMPILE_WARNING_AS_ERROR ON)
    endif()
    target_link_libraries(stationary_gyro_checks PRIVATE box3d)
endif()

# Public-API chain and existing humanoid impact holdouts.
add_executable(ragdoll_stability ragdoll_stability.cpp)
set_target_properties(ragdoll_stability PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
if (BOX3D_COMPILE_WARNING_AS_ERROR)
    set_target_properties(ragdoll_stability PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()
target_link_libraries(ragdoll_stability PRIVATE box3d shared)
