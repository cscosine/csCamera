cmake_minimum_required(VERSION 3.31)

# before project(): the oldest macOS the binaries run on (csCore)
include(csCMakeSetup)
cs_macos_deployment_target(13.3)

project(csCameraSol VERSION 0.2.1 LANGUAGES CXX)

# add the csCMake system
include(csCMake)

cs_initialize_project(
  NAMESPACE csCamera
  CXX_STANDARD 17
  # the default configurations supported by this project; Paranoid (Debug with every standard library check), Coverage
  # and Sanitize (based on Paranoid) are csCMake's
  DEFAULT_CONFIG Debug Release Paranoid Coverage Sanitize
  DEFAULT_CONFIG_MAPPED RelWithDebInfo
  MAPPED_TO "RelWithDebInfo,Release,"
  # the coverage of the tests may not drop below (percent; measured with csCMake 1.4.0: 82.08 / 90.00)
  COVERAGE_MINIMUM_LINES 80
  COVERAGE_MINIMUM_BRANCHES 88
)

# add libs, executables, etc
add_subdirectory(csCamera)
