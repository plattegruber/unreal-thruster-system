cmake_minimum_required(VERSION 3.21)
project(jetselect VERSION 1.0.0 LANGUAGES CXX)
set(CMAKE_CXX_EXTENSIONS OFF)

option(JETSELECT_BUILD_TESTS "Build the contract tests" ${PROJECT_IS_TOP_LEVEL})
option(JETSELECT_BUILD_BENCHMARKS "Build the benchmark, along with the tests" OFF)
option(JETSELECT_BUILD_EXAMPLES "Build the examples" ${PROJECT_IS_TOP_LEVEL})
set(JETSELECT_MAX_THRUSTERS 128 CACHE STRING "Compile-time thruster capacity per ship")

# CMake turns MSVC exceptions on globally. We choose per target instead.
if(MSVC)
  string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
  string(REPLACE "/GR" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
endif()

# Warnings used by everything we own.
add_library(jetselect_warnings INTERFACE)
if(MSVC)
  target_compile_options(jetselect_warnings INTERFACE /W4 /WX /permissive-)
else()
  target_compile_options(jetselect_warnings INTERFACE
    -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Werror)
endif()

# Unreal's compiler rules: no exceptions, no RTTI. Plus predictable floating point.
add_library(jetselect_strict INTERFACE)
target_link_libraries(jetselect_strict INTERFACE jetselect_warnings)
if(MSVC)
  target_compile_options(jetselect_strict INTERFACE /GR- /fp:precise)
  target_compile_definitions(jetselect_strict INTERFACE _HAS_EXCEPTIONS=0)
else()
  target_compile_options(jetselect_strict INTERFACE
    -fno-exceptions -fno-rtti -ffp-contract=off)
endif()

set(JETSELECT_SOURCES
  ${PROJECT_SOURCE_DIR}/core/src/allocate.cpp
  ${PROJECT_SOURCE_DIR}/core/src/analysis.cpp
  ${PROJECT_SOURCE_DIR}/core/src/attainable.cpp
  ${PROJECT_SOURCE_DIR}/core/src/closest.cpp
  ${PROJECT_SOURCE_DIR}/core/src/control.cpp
  ${PROJECT_SOURCE_DIR}/core/src/guidance.cpp
  ${PROJECT_SOURCE_DIR}/core/src/layout.cpp
  ${PROJECT_SOURCE_DIR}/core/src/least_squares.cpp
  ${PROJECT_SOURCE_DIR}/core/src/linear_program.cpp
  ${PROJECT_SOURCE_DIR}/core/src/step.cpp
  ${PROJECT_SOURCE_DIR}/core/src/swivel.cpp
  ${PROJECT_SOURCE_DIR}/core/src/validate.cpp)
add_library(jetselect STATIC ${JETSELECT_SOURCES})
add_library(jetselect::jetselect ALIAS jetselect)
target_include_directories(jetselect PUBLIC core/include)
target_compile_features(jetselect PUBLIC cxx_std_20)
target_compile_definitions(jetselect PUBLIC JETSELECT_MAX_THRUSTERS=${JETSELECT_MAX_THRUSTERS})
target_link_libraries(jetselect PRIVATE $<BUILD_INTERFACE:jetselect_strict>)

if(JETSELECT_BUILD_TESTS OR JETSELECT_BUILD_EXAMPLES)
  enable_testing()
endif()
if(JETSELECT_BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()
if(JETSELECT_BUILD_TESTS)
  add_subdirectory(tests)
endif()
