cmake_minimum_required(VERSION 3.15)

project(smooth_calib VERSION 0.0.1)

include(GNUInstallDirs)

option(BUILD_EXAMPLES "Build the examples." OFF)
option(BUILD_TESTS "Build the tests." OFF)
option(ENABLE_COVERAGE "Collect coverage from the calibration library" OFF)
option(ENABLE_SANITIZERS "Enable sanitizers for debug build" OFF)

find_package(Boost REQUIRED)
find_package(Eigen3 3.4 CONFIG REQUIRED)
find_package(Open3D CONFIG REQUIRED)
find_package(autodiff CONFIG REQUIRED)
find_package(fmt CONFIG REQUIRED)
find_package(geometry_msgs CONFIG REQUIRED)
find_package(nav_msgs CONFIG REQUIRED)
find_package(rclcpp CONFIG REQUIRED)
find_package(rosbag2_cpp CONFIG REQUIRED)
find_package(sensor_msgs CONFIG REQUIRED)
find_package(smooth CONFIG REQUIRED)
find_package(spdlog CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)

find_package(Python REQUIRED COMPONENTS Interpreter Development NumPy)

# ---------------------------------------------------------------------------------------
# TARGETS
# ---------------------------------------------------------------------------------------

add_library(third_party_libs INTERFACE)
target_include_directories(
  third_party_libs SYSTEM
  INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/magic_enum
            ${CMAKE_CURRENT_SOURCE_DIR}/third_party/matplotlib
)

add_library(
  calib SHARED
  src/algebra/exprs/constant.cpp
  src/algebra/exprs/derivative.cpp
  src/algebra/exprs/expr.cpp
  src/algebra/exprs/expr_base.cpp
  src/algebra/exprs/product.cpp
  src/algebra/exprs/var.cpp
  src/algebra/trajs/constant.cpp
  src/algebra/trajs/product.cpp
  src/algebra/trajs/traj.cpp
  src/algebra/trajs/traj_base.cpp
  src/algebra/traversal.cpp
  src/config.cpp
  src/data/data_source.cpp
  src/data/plot.cpp
  src/data/rosbag_source.cpp
  src/data/rosbag_topic_readers.cpp
  src/data/transforms/frame.cpp
  src/data/transforms/smoothen.cpp
  src/data/transforms/subsample.cpp
  src/data/transforms/transform.cpp
  src/imu/integration.cpp
  src/losses/cauchy.cpp
  src/losses/german_mcclure.cpp
  src/losses/huber.cpp
  src/losses/loss.cpp
  src/losses/soft_l1.cpp
  src/losses/square.cpp
  src/losses/truncated_square.cpp
  src/losses/tukey.cpp
  src/math/savitzky_golay.cpp
  src/problem.cpp
  src/residuals/acceleration.cpp
  src/residuals/dynamics.cpp
  src/residuals/landmark_pixel.cpp
  src/residuals/magnetic_field.cpp
  src/residuals/ndt_residual.cpp
  src/residuals/prior_residual.cpp
  src/residuals/rate.cpp
  src/residuals/residual.cpp
  src/sensors/accelerometer.cpp
  src/sensors/camera.cpp
  src/sensors/dynamics.cpp
  src/sensors/gyro.cpp
  src/sensors/lidar.cpp
  src/sensors/magnetometer.cpp
  src/sensors/sensor.cpp
  src/sensors/three_axis_sensor.cpp
  src/visualizer.cpp
)
set_source_files_properties(src/data/plot.cpp PROPERTIES INCLUDE_DIRECTORIES "${Python_NumPy_INCLUDE_DIRS}")
add_library(smooth::calib ALIAS calib)
target_compile_features(calib PUBLIC cxx_std_20)
target_include_directories(
  calib
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  PRIVATE ${YAML_CPP_INCLUDE_DIR}
)
target_include_directories(
  calib SYSTEM PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/ezconfig/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/smooth_calib/vendor>
)
target_link_libraries(
  calib
  PUBLIC Eigen3::Eigen fmt::fmt smooth::smooth Boost::headers
         nav_msgs::nav_msgs__rosidl_typesupport_cpp sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
  PRIVATE ${YAML_CPP_LIBRARIES}
          Open3D::Open3D
          Python::Python
          Python::NumPy
          autodiff::autodiff
          cgraph
          geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
          rclcpp::rclcpp
          rosbag2_cpp::rosbag2_cpp
          spdlog::spdlog
          third_party_libs
)
target_compile_options(
  calib
  PRIVATE -fdiagnostics-color=always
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

if(ENABLE_COVERAGE)
  target_compile_options(calib PRIVATE $<$<CONFIG:Release>:--coverage>)
  target_link_options(calib PRIVATE $<$<CONFIG:Release>:--coverage>)
endif()

if(ENABLE_SANITIZERS)
  target_compile_options(calib PUBLIC $<BUILD_INTERFACE:$<$<CONFIG:Debug>:-fsanitize=undefined,address>>)
  target_link_options(calib PUBLIC $<BUILD_INTERFACE:$<$<CONFIG:Debug>:-fsanitize=undefined,address>>)
endif()

# ---------------------------------------------------------------------------------------
# INSTALLATION
# ---------------------------------------------------------------------------------------

# Keep the pinned ezconfig API isolated from standalone ezconfig installations.
install(DIRECTORY third_party/ezconfig/include/ezconfig DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/smooth_calib/vendor)
install(FILES third_party/ezconfig/LICENSE DESTINATION ${CMAKE_INSTALL_DATADIR}/smooth_calib/ezconfig)

# Header files
install(DIRECTORY ${PROJECT_SOURCE_DIR}/include/smooth DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

# Targets
install(
  TARGETS calib
  EXPORT ${PROJECT_NAME}_targets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)

# ---------------------------------------------------------------------------------------
# CMAKE CONFIGURATION
# ---------------------------------------------------------------------------------------

set(export_dest_dir ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME})

# Generate TARGETS files
install(
  EXPORT ${PROJECT_NAME}_targets
  FILE ${PROJECT_NAME}Targets.cmake
  NAMESPACE smooth::
  DESTINATION ${export_dest_dir}
)

# Generate CONFIG file
include(CMakePackageConfigHelpers)
configure_package_config_file(
  cmake/ConfigTemplate.cmake.in ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake
  INSTALL_DESTINATION ${export_dest_dir}
)

# Generate VERSION file
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)

# Install CONFIG and VERSION files
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake
              ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake
        DESTINATION ${export_dest_dir}
)

# ---------------------------------------------------------------------------------------
# EXECUTABLES
# ---------------------------------------------------------------------------------------

if(BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()

if(BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
