find_package(Open3D CONFIG REQUIRED)
find_package(cxxopts CONFIG REQUIRED)

add_executable(calibrate calibrate.cpp)
target_link_libraries(calibrate calib)

add_executable(rosbag_test rosbag_test.cpp)
target_include_directories(rosbag_test PRIVATE ${YAML_CPP_INCLUDE_DIR})
target_link_libraries(
  rosbag_test
  PRIVATE ${YAML_CPP_LIBRARIES}
          Open3D::Open3D
          calib
          cxxopts::cxxopts
          rosbag2_cpp::rosbag2_cpp
)
