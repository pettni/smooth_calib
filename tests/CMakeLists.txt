include(GoogleTest)
find_package(GTest REQUIRED)

configure_file(
  ${CMAKE_ROOT}/Modules/DartConfiguration.tcl.in
  ${PROJECT_BINARY_DIR}/DartConfiguration.tcl
)

add_library(TestConfig INTERFACE)
target_compile_options(
  TestConfig
  INTERFACE
  -Wall
  -Wextra
  -Wshadow
  -Wnon-virtual-dtor
  -Wold-style-cast
  -Wcast-align
  -Wunused
  -Woverloaded-virtual
  -Wpedantic
  -Wconversion
  -Wsign-conversion
  -Wnull-dereference
  -Wdouble-promotion
  -Wimplicit-fallthrough
  -Werror
)
target_link_libraries(
  TestConfig
  INTERFACE
  calib
  GTest::Main
  # -fsanitize=undefined,address
)

add_executable(test_math test_math.cpp)
target_link_libraries(test_math PRIVATE TestConfig)
gtest_discover_tests(test_math)

add_executable(test_sensors test_sensors.cpp)
target_link_libraries(test_sensors PRIVATE TestConfig)
gtest_discover_tests(test_sensors)

add_executable(test_residuals test_residuals.cpp)
target_link_libraries(test_residuals PRIVATE TestConfig)
gtest_discover_tests(test_residuals)

add_executable(test_calibrate test_calibrate.cpp)
target_link_libraries(test_calibrate PRIVATE TestConfig)
gtest_discover_tests(test_calibrate)

add_executable(test_ndt test_ndt.cpp)
target_link_libraries(test_ndt PRIVATE TestConfig)
gtest_discover_tests(test_ndt)

