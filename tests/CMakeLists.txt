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
  # -Wconversion        TODO enable and fix
  # -Wsign-conversion   TODO enable and fix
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
  -fsanitize=undefined,address
)

add_executable(test_sensors test_sensors.cpp)
target_link_libraries(test_sensors PRIVATE TestConfig)
gtest_discover_tests(test_sensors)

# add_executable(test_calibrate test_calibrate.cpp)
# target_link_libraries(test_calibrate PRIVATE TestConfig)
# gtest_discover_tests(test_calibrate)

