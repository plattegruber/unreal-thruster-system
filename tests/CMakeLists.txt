include(FetchContent)
FetchContent_Declare(Catch2
  URL https://github.com/catchorg/Catch2/archive/refs/tags/v3.16.1.tar.gz
  URL_HASH SHA256=d16bd1b8b2364918bd472cb216394acb93bde6784890df0d91bccfb3f28d777d
  DOWNLOAD_EXTRACT_TIMESTAMP ON
  SYSTEM)
# The test framework needs exceptions; the library under test is still built without.
if(MSVC)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /EHsc")
endif()
FetchContent_MakeAvailable(Catch2)

add_executable(jetselect_tests
  sim.cpp
  test_allocate.cpp
  test_allocate_oracle.cpp
  test_allocate_properties.cpp
  test_analysis.cpp
  test_api_contract.cpp
  test_control_attitude.cpp
  test_control_automatic.cpp
  test_control_translation.cpp
  test_gimbal_allocate.cpp
  test_gimbal_control.cpp
  test_guidance.cpp
  test_math.cpp
  test_missions.cpp
  test_no_allocation.cpp
  test_onoff_allocate.cpp
  test_onoff_control.cpp
  test_orders.cpp
  test_sim.cpp
  test_passing.cpp
  test_solver.cpp
  test_stopping.cpp
  test_validate.cpp)
target_link_libraries(jetselect_tests PRIVATE
  jetselect::jetselect jetselect_warnings Catch2::Catch2WithMain)
# Some tests look at the solvers directly.
target_include_directories(jetselect_tests PRIVATE ${PROJECT_SOURCE_DIR}/core/src)
target_compile_definitions(jetselect_tests PRIVATE
  JETSELECT_ORACLE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/oracle/cases.txt")
list(APPEND CMAKE_MODULE_PATH ${Catch2_SOURCE_DIR}/extras)
include(Catch)
catch_discover_tests(jetselect_tests)

# Every public header must compile on its own under Unreal's compiler rules.
file(GLOB headers CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR}/core/include
  ${PROJECT_SOURCE_DIR}/core/include/jetselect/*.h)
set(header_checks)
foreach(header ${headers})
  string(MAKE_C_IDENTIFIER ${header} id)
  set(source ${CMAKE_CURRENT_BINARY_DIR}/header_checks/${id}.cpp)
  file(CONFIGURE OUTPUT ${source} CONTENT "#include \"${header}\"\n")
  list(APPEND header_checks ${source})
endforeach()
add_library(jetselect_header_checks OBJECT ${header_checks})
target_link_libraries(jetselect_header_checks PRIVATE jetselect::jetselect jetselect_strict)

# Unreal merges source files into one. Make sure ours survive that.
add_library(jetselect_unity_check OBJECT ${JETSELECT_SOURCES})
set_target_properties(jetselect_unity_check PROPERTIES
  UNITY_BUILD ON UNITY_BUILD_BATCH_SIZE 0)  # 0: all in one
target_link_libraries(jetselect_unity_check PRIVATE jetselect::jetselect jetselect_strict)

# Timings, printed rather than checked. Build in Release and run it by hand.
if(JETSELECT_BUILD_BENCHMARKS)
  add_executable(jetselect_benchmark benchmark.cpp)
  target_include_directories(jetselect_benchmark PRIVATE ${PROJECT_SOURCE_DIR}/core/src)
  target_link_libraries(jetselect_benchmark PRIVATE jetselect::jetselect jetselect_warnings)
endif()
