cmake_minimum_required(VERSION 3.22)
project(PrizeClawPhysics LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_HEADLESS_TEST "Build Linux headless 100-cycle Jolt physics stress test" OFF)

# Locate JoltPhysics root relative to this CMakeLists.txt (app/src/main/cpp -> repo/third_party/JoltPhysics)
get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
set(JOLT_ROOT "${REPO_ROOT}/third_party/JoltPhysics")

if(NOT EXISTS "${JOLT_ROOT}/Build/CMakeLists.txt")
    message(FATAL_ERROR "JoltPhysics not found at ${JOLT_ROOT}. Run ./scripts/fetch_jolt.sh first.")
endif()

# Configure JoltPhysics for lean mobile + deterministic builds
set(TARGET_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(TARGET_HELLO_WORLD OFF CACHE BOOL "" FORCE)
set(TARGET_PERFORMANCE_TEST OFF CACHE BOOL "" FORCE)
set(TARGET_SAMPLES OFF CACHE BOOL "" FORCE)
set(TARGET_VIEWER OFF CACHE BOOL "" FORCE)
set(USE_STATIC_MSVC_RUNTIME_LIBRARY OFF CACHE BOOL "" FORCE)
set(INTERPROCEDURAL_OPTIMIZATION OFF CACHE BOOL "" FORCE)
set(CROSS_PLATFORM_DETERMINISTIC ON CACHE BOOL "" FORCE)
set(ENABLE_ALL_WARNINGS OFF CACHE BOOL "" FORCE)
set(DEBUG_RENDERER_IN_DEBUG_AND_RELEASE OFF CACHE BOOL "" FORCE)
set(PROFILER_IN_DEBUG_AND_RELEASE OFF CACHE BOOL "" FORCE)
if(BUILD_HEADLESS_TEST)
    # Pin portable SSE4.2 deterministic SIMD across Linux CI/devbox CPUs (avoid host AVX/FMA drift).
    set(USE_AVX OFF CACHE BOOL "" FORCE)
    set(USE_AVX2 OFF CACHE BOOL "" FORCE)
    set(USE_AVX512 OFF CACHE BOOL "" FORCE)
    set(USE_F16C OFF CACHE BOOL "" FORCE)
    set(USE_FMADD OFF CACHE BOOL "" FORCE)
endif()

add_subdirectory("${JOLT_ROOT}/Build" "${CMAKE_BINARY_DIR}/jolt_build" EXCLUDE_FROM_ALL)

add_library(claw_world STATIC
    ClawWorld.h
    ClawWorld.cpp
)
target_include_directories(claw_world PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(claw_world PUBLIC Jolt)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(claw_world PRIVATE -ffp-contract=off)
endif()

if(ANDROID)
    find_library(log-lib log)
    add_library(prizeclaw_physics SHARED
        JniBridge.cpp
    )
    target_link_libraries(prizeclaw_physics PRIVATE claw_world ${log-lib})
endif()

if(BUILD_HEADLESS_TEST)
    add_executable(prizeclaw_stress_test
        StressTestMain.cpp
    )
    target_link_libraries(prizeclaw_stress_test PRIVATE claw_world)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(prizeclaw_stress_test PRIVATE -ffp-contract=off)
    endif()
endif()
