# How csCamera is used. Added by the library, and a project of its own: csfoundation builds it alone, on a clean
# machine, against the package just made, and starts it on another one.
cmake_minimum_required(VERSION 3.31)
include(csCMakeSetup)
cs_macos_deployment_target(13.3)
project(csCameraSample VERSION 1.0.0 LANGUAGES CXX)

if(PROJECT_IS_TOP_LEVEL)
  include(csCMake)
  cs_initialize_project(
    NAMESPACE csCameraSample
    CXX_STANDARD 17
    DEFAULT_CONFIG Release
    DEFAULT_COMPILE_PROFILES cscmake_checks_standard
  )
endif()

cs_add_executable(csCameraSample)
if(NOT TARGET csCamera::csCamera)
  cs_find_package(csCameraSample PRIVATE csCamera REQUIRED CONFIG)
endif()
cs_target_sources(csCameraSample PRIVATE main.cpp)
cs_target_link_libraries(csCameraSample PRIVATE csCamera::csCamera)

# in the library's build, a test too: run in every configuration
if(NOT PROJECT_IS_TOP_LEVEL)
  add_test(NAME csCameraSample COMMAND csCameraSample)
endif()

cs_deployment(sample TARGETS csCameraSample)
