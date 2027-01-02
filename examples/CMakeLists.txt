add_executable(rosbag_test rosbag_test.cpp)
target_link_libraries(rosbag_test PRIVATE calib third_party_libs)

add_executable(prefix_replay prefix_replay.cpp)
target_link_libraries(prefix_replay PRIVATE calib third_party_libs)
