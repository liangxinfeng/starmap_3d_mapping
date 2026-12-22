# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target super_lio_slam::super_lio_slam
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${super_lio_slam_TARGETS}.
if(super_lio_slam_TARGETS AND NOT TARGET super_lio_slam::super_lio_slam)
  add_library(super_lio_slam::super_lio_slam INTERFACE IMPORTED)
  set_target_properties(super_lio_slam::super_lio_slam PROPERTIES
    INTERFACE_LINK_LIBRARIES "${super_lio_slam_TARGETS}")
endif()
