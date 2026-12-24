# Tests for the parts of the Unreal plugin that do not need Unreal: unit conversion, reading and
# pushing a body, and turning orders into commands.
#
#   cmake -S unreal/tests -B build-unreal && cmake --build build-unreal && ctest --test-dir build-unreal
#
# They run against the packaged plugin, so they also check tools/package_unreal.py.
cmake_minimum_required(VERSION 3.21)
project(jetselect_unreal_tests LANGUAGES CXX)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/../..)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
file(GLOB_RECURSE inputs CONFIGURE_DEPENDS ${REPO}/core/src/* ${REPO}/core/include/*
  ${REPO}/unreal/Jetselect/* ${REPO}/tools/package_unreal.py)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${inputs})
execute_process(
  COMMAND ${Python3_EXECUTABLE} ${REPO}/tools/package_unreal.py ${CMAKE_BINARY_DIR}/Plugins
  COMMAND_ERROR_IS_FATAL ANY)
set(PLUGIN ${CMAKE_BINARY_DIR}/Plugins/Jetselect/Source)

# Stands in for the one Unreal header that the packaged core includes.
file(CONFIGURE OUTPUT ${CMAKE_BINARY_DIR}/stub/HAL/Platform.h
  CONTENT "#pragma once\n#define DLLEXPORT\n#define DLLIMPORT\n")

if(MSVC)
  string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
  set(warnings /W4 /WX /permissive-)
  set(strict /GR- /fp:precise)
else()
  set(warnings -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion -Werror)
  set(strict -fno-exceptions -fno-rtti -ffp-contract=off)
endif()

file(GLOB core ${PLUGIN}/JetselectCore/Private/Core/*.cpp)
add_library(plugin_core STATIC ${core}
  ${PLUGIN}/JetselectRuntime/Private/JetselectFlight.cpp
  ${PLUGIN}/JetselectRuntime/Private/JetselectOrder.cpp)
set_target_properties(plugin_core PROPERTIES
  UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)  # all in one file, as Unreal may do
target_include_directories(plugin_core PUBLIC ${PLUGIN}/JetselectCore/Public
  ${PLUGIN}/JetselectRuntime/Public ${PLUGIN}/JetselectRuntime/Private ${CMAKE_BINARY_DIR}/stub)
target_compile_definitions(plugin_core PUBLIC JETSELECT_API=DLLEXPORT JETSELECT_MAX_THRUSTERS=128)
target_compile_options(plugin_core PRIVATE ${warnings} ${strict})

include(FetchContent)
FetchContent_Declare(Catch2
  URL https://github.com/catchorg/Catch2/archive/refs/tags/v3.16.1.tar.gz
  URL_HASH SHA256=d16bd1b8b2364918bd472cb216394acb93bde6784890df0d91bccfb3f28d777d
  DOWNLOAD_EXTRACT_TIMESTAMP ON
  SYSTEM)
if(MSVC)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /EHsc")
endif()
FetchContent_MakeAvailable(Catch2)

add_executable(jetselect_unreal_tests test_flight.cpp test_order.cpp test_units.cpp)
target_link_libraries(jetselect_unreal_tests PRIVATE plugin_core Catch2::Catch2WithMain)
target_compile_options(jetselect_unreal_tests PRIVATE ${warnings})
enable_testing()
list(APPEND CMAKE_MODULE_PATH ${Catch2_SOURCE_DIR}/extras)
include(Catch)
catch_discover_tests(jetselect_unreal_tests)
add_test(NAME "Packaging again keeps a raised thruster limit" COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/test_package.py ${REPO}/tools/package_unreal.py)
