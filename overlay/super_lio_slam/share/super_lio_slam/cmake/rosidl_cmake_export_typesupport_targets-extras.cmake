# generated from
# rosidl_cmake/cmake/template/rosidl_cmake_export_typesupport_targets.cmake.in

set(_exported_typesupport_targets
  "__rosidl_generator_c:super_lio_slam__rosidl_generator_c;__rosidl_typesupport_fastrtps_c:super_lio_slam__rosidl_typesupport_fastrtps_c;__rosidl_typesupport_introspection_c:super_lio_slam__rosidl_typesupport_introspection_c;__rosidl_typesupport_c:super_lio_slam__rosidl_typesupport_c;__rosidl_generator_cpp:super_lio_slam__rosidl_generator_cpp;__rosidl_typesupport_fastrtps_cpp:super_lio_slam__rosidl_typesupport_fastrtps_cpp;__rosidl_typesupport_introspection_cpp:super_lio_slam__rosidl_typesupport_introspection_cpp;__rosidl_typesupport_cpp:super_lio_slam__rosidl_typesupport_cpp;:super_lio_slam__rosidl_generator_py")

# populate super_lio_slam_TARGETS_<suffix>
if(NOT _exported_typesupport_targets STREQUAL "")
  # loop over typesupport targets
  foreach(_tuple ${_exported_typesupport_targets})
    string(REPLACE ":" ";" _tuple "${_tuple}")
    list(GET _tuple 0 _suffix)
    list(GET _tuple 1 _target)

    set(_target "super_lio_slam::${_target}")
    if(NOT TARGET "${_target}")
      # the exported target must exist
      message(WARNING "Package 'super_lio_slam' exports the typesupport target '${_target}' which doesn't exist")
    else()
      list(APPEND super_lio_slam_TARGETS${_suffix} "${_target}")
    endif()
  endforeach()
endif()
