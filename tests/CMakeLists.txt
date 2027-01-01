include(GoogleTest)
find_package(GTest REQUIRED)

configure_file(
  ${CMAKE_ROOT}/Modules/DartConfiguration.tcl.in ${PROJECT_BINARY_DIR}/DartConfiguration.tcl
)

add_library(TestConfig INTERFACE)
target_compile_options(
  TestConfig
  INTERFACE -fdiagnostics-color=always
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
target_link_libraries(TestConfig INTERFACE calib GTest::Main third_party_libs)

function(add_calib_test name)
  set(options)
  set(oneValueArgs)
  set(multiValueArgs LINK_LIBRARIES)
  cmake_parse_arguments(
    add_calib_test
    "${options}"
    "${oneValueArgs}"
    "${multiValueArgs}"
    ${ARGN}
  )
  message(STATUS "adding test '${name}' (extra libraries '${add_calib_test_LINK_LIBRARIES}')")
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE TestConfig ${add_calib_test_LINK_LIBRARIES})
  gtest_discover_tests(${name})
endfunction()

add_calib_test(test_calibration)
add_calib_test(test_config LINK_LIBRARIES ${YAML_CPP_LIBRARIES})
add_calib_test(test_data_transforms LINK_LIBRARIES ${YAML_CPP_LIBRARIES})
add_calib_test(test_expr)
add_calib_test(test_expr_derivative)
add_calib_test(test_expr_var)
add_calib_test(test_factor_window)
add_calib_test(test_imu)
add_calib_test(test_loss)
add_calib_test(test_marginalization)
add_calib_test(test_math)
add_calib_test(test_ndt LINK_LIBRARIES Open3D::Open3D)
add_calib_test(test_prefix_replay)
add_calib_test(test_problem)
add_calib_test(test_residuals)
add_calib_test(test_savitzky_golay)
add_calib_test(test_sensor LINK_LIBRARIES ${YAML_CPP_LIBRARIES})
add_calib_test(test_traj)
add_calib_test(test_traj_product)
add_calib_test(test_traj_spline)
