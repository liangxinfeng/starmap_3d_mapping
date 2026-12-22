#----------------------------------------------------------------
# Generated CMake target import file for configuration "Release".
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "rpgo::rpgo" for configuration "Release"
set_property(TARGET rpgo::rpgo APPEND PROPERTY IMPORTED_CONFIGURATIONS RELEASE)
set_target_properties(rpgo::rpgo PROPERTIES
  IMPORTED_LINK_DEPENDENT_LIBRARIES_RELEASE "gtsam"
  IMPORTED_LOCATION_RELEASE "${_IMPORT_PREFIX}/lib/librpgo.so"
  IMPORTED_SONAME_RELEASE "librpgo.so"
  )

list(APPEND _cmake_import_check_targets rpgo::rpgo )
list(APPEND _cmake_import_check_files_for_rpgo::rpgo "${_IMPORT_PREFIX}/lib/librpgo.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
