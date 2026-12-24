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
  test_api_contract.cpp
  test_guidance.cpp
  test_math.cpp
  test_sim.cpp
  test_validate.cpp)
target_link_libraries(jetselect_tests PRIVATE
  jetselect::jetselect jetselect_warnings Catch2::Catch2WithMain)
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
add_library(jetselect_unity_check OBJECT
  ${PROJECT_SOURCE_DIR}/core/src/analysis.cpp
  ${PROJECT_SOURCE_DIR}/core/src/guidance.cpp
  ${PROJECT_SOURCE_DIR}/core/src/step.cpp
  ${PROJECT_SOURCE_DIR}/core/src/validate.cpp)
set_target_properties(jetselect_unity_check PROPERTIES UNITY_BUILD ON)
target_link_libraries(jetselect_unity_check PRIVATE jetselect::jetselect jetselect_strict)
