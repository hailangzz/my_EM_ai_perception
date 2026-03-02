#----------------------------------------------------------------
# Generated CMake target import file for configuration "Release".
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "utils" for configuration "Release"
set_property(TARGET utils APPEND PROPERTY IMPORTED_CONFIGURATIONS RELEASE)
set_target_properties(utils PROPERTIES
  IMPORTED_LOCATION_RELEASE "${_IMPORT_PREFIX}/lib/utils/libutils.so"
  IMPORTED_SONAME_RELEASE "libutils.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS utils )
list(APPEND _IMPORT_CHECK_FILES_FOR_utils "${_IMPORT_PREFIX}/lib/utils/libutils.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
