# generated from
# rosidl_cmake/cmake/template/rosidl_cmake_export_typesupport_targets.cmake.in

set(_exported_typesupport_targets
  "__rosidl_generator_c:rpgo__rosidl_generator_c;__rosidl_typesupport_fastrtps_c:rpgo__rosidl_typesupport_fastrtps_c;__rosidl_typesupport_introspection_c:rpgo__rosidl_typesupport_introspection_c;__rosidl_typesupport_c:rpgo__rosidl_typesupport_c;__rosidl_generator_cpp:rpgo__rosidl_generator_cpp;__rosidl_typesupport_fastrtps_cpp:rpgo__rosidl_typesupport_fastrtps_cpp;__rosidl_typesupport_introspection_cpp:rpgo__rosidl_typesupport_introspection_cpp;__rosidl_typesupport_cpp:rpgo__rosidl_typesupport_cpp;:rpgo__rosidl_generator_py")

# populate rpgo_TARGETS_<suffix>
if(NOT _exported_typesupport_targets STREQUAL "")
  # loop over typesupport targets
  foreach(_tuple ${_exported_typesupport_targets})
    string(REPLACE ":" ";" _tuple "${_tuple}")
    list(GET _tuple 0 _suffix)
    list(GET _tuple 1 _target)

    set(_target "rpgo::${_target}")
    if(NOT TARGET "${_target}")
      # the exported target must exist
      message(WARNING "Package 'rpgo' exports the typesupport target '${_target}' which doesn't exist")
    else()
      list(APPEND rpgo_TARGETS${_suffix} "${_target}")
    endif()
  endforeach()
endif()
