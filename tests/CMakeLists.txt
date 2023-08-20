include(GoogleTest)
find_package(GTest REQUIRED)

configure_file(
  ${CMAKE_ROOT}/Modules/DartConfiguration.tcl.in
  ${PROJECT_BINARY_DIR}/DartConfiguration.tcl
)

add_library(TestConfig INTERFACE)
target_compile_options(TestConfig
INTERFACE
  -fdiagnostics-color=always
  -Wall
  -Wcast-align
  -Wconversion
  -Wdouble-promotion
  # -Werror
  -Wextra
  -Wimplicit-fallthrough
  -Wnon-virtual-dtor
  -Wnull-dereference
  -Wold-style-cast
  -Woverloaded-virtual
  -Wpedantic
  -Wshadow
  -Wsign-conversion
  -Wunused
)
target_link_libraries(
  TestConfig
  INTERFACE
  calib
  GTest::Main
  third_party_libs
)

# add_executable(test_math test_math.cpp)
# target_link_libraries(test_math PRIVATE TestConfig)
# gtest_discover_tests(test_math)
#
# add_executable(test_residuals test_residuals.cpp)
# target_link_libraries(test_residuals PRIVATE TestConfig)
# gtest_discover_tests(test_residuals)
#
# add_executable(test_calibrate test_calibrate.cpp)
# target_link_libraries(test_calibrate PRIVATE TestConfig)
# gtest_discover_tests(test_calibrate)
#
# add_executable(test_solver test_solver.cpp)
# target_link_libraries(test_solver PRIVATE TestConfig)
# gtest_discover_tests(test_solver)
#
# add_executable(test_imu test_imu.cpp)
# target_link_libraries(test_imu PRIVATE TestConfig)
# gtest_discover_tests(test_imu)
#
# add_executable(test_calibrate_converge test_calibrate_converge.cpp)
# target_link_libraries(test_calibrate_converge PRIVATE TestConfig)
# gtest_discover_tests(test_calibrate_converge)
#
# add_executable(test_config test_config.cpp)
# target_link_libraries(test_config PRIVATE TestConfig ${YAML_CPP_LIBRARIES})
# gtest_discover_tests(test_config)
#
# add_executable(test_yaml test_yaml.cpp)
# target_link_libraries(test_yaml PRIVATE TestConfig ${YAML_CPP_LIBRARIES})
# gtest_discover_tests(test_yaml)
#
# add_executable(test_data_transforms test_data_transforms.cpp)
# target_link_libraries(test_data_transforms PRIVATE TestConfig ${YAML_CPP_LIBRARIES})
# gtest_discover_tests(test_data_transforms)
#
# add_executable(test_savitzky_golay test_savitzky_golay.cpp)
# target_link_libraries(test_savitzky_golay PRIVATE TestConfig)
# gtest_discover_tests(test_savitzky_golay)
#
add_executable(test_ndt test_ndt.cpp)
target_link_libraries(test_ndt PRIVATE TestConfig Open3D::Open3D)
gtest_discover_tests(test_ndt)

#
# add_executable(test_loss test_loss.cpp)
# target_link_libraries(test_loss PRIVATE TestConfig)
# gtest_discover_tests(test_loss)
#
# add_executable(test_spline_var test_spline_var.cpp)
# target_link_libraries(test_spline_var PRIVATE TestConfig)
# gtest_discover_tests(test_spline_var)
#
# add_executable(test_kinematic_variable test_kinematic_variable.cpp)
# target_link_libraries(test_kinematic_variable PRIVATE TestConfig)
# gtest_discover_tests(test_kinematic_variable)
#
# add_executable(test_VAR test_VAR.cpp)
# target_include_directories(test_VAR PRIVATE ${CMAKE_SOURCE_DIR}/include)
# target_link_libraries(test_VAR PRIVATE smooth::smooth GTest::Main)
# gtest_discover_tests(test_VAR)

add_executable(test_expr test_expr.cpp)
target_include_directories(test_expr PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(test_expr PRIVATE TestConfig)
gtest_discover_tests(test_expr)

add_executable(test_expr_derivative test_expr_derivative.cpp)
target_include_directories(test_expr_derivative PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(test_expr_derivative PRIVATE TestConfig)
gtest_discover_tests(test_expr_derivative)

add_executable(test_expr_var test_expr_var.cpp)
target_include_directories(test_expr_var PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(test_expr_var PRIVATE TestConfig)
gtest_discover_tests(test_expr_var)

add_executable(test_traj test_traj.cpp)
target_include_directories(test_traj PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(test_traj PRIVATE TestConfig)
gtest_discover_tests(test_traj)

add_executable(test_traj_spline test_traj_spline.cpp)
target_include_directories(test_traj_spline PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(test_traj_spline PRIVATE TestConfig)
gtest_discover_tests(test_traj_spline)

add_executable(test_traj_product test_traj_product.cpp)
target_include_directories(test_traj_product PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(test_traj_product PRIVATE TestConfig)
gtest_discover_tests(test_traj_product)

add_executable(test_residuals2 test_residuals2.cpp)
target_include_directories(test_residuals2 PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(test_residuals2 PRIVATE TestConfig)
gtest_discover_tests(test_residuals2)

add_executable(test_sensor test_sensor.cpp)
target_include_directories(test_sensor PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(test_sensor PRIVATE TestConfig ${YAML_CPP_LIBRARIES})
gtest_discover_tests(test_sensor)
