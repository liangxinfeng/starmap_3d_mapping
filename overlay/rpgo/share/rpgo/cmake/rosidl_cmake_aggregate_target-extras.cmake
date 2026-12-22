# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target rpgo::rpgo
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${rpgo_TARGETS}.
if(rpgo_TARGETS AND NOT TARGET rpgo::rpgo)
  add_library(rpgo::rpgo INTERFACE IMPORTED)
  set_target_properties(rpgo::rpgo PROPERTIES
    INTERFACE_LINK_LIBRARIES "${rpgo_TARGETS}")
endif()
