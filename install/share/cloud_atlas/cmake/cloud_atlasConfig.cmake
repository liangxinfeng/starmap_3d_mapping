# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_cloud_atlas_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED cloud_atlas_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(cloud_atlas_FOUND FALSE)
  elseif(NOT cloud_atlas_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(cloud_atlas_FOUND FALSE)
  endif()
  return()
endif()
set(_cloud_atlas_CONFIG_INCLUDED TRUE)

# output package information
if(NOT cloud_atlas_FIND_QUIETLY)
  message(STATUS "Found cloud_atlas: 1.0.4 (${cloud_atlas_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'cloud_atlas' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT cloud_atlas_DEPRECATED_QUIET)
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(cloud_atlas_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${cloud_atlas_DIR}/${_extra}")
endforeach()
