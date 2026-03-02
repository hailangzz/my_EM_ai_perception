#----------------------------------------------------------------
# Generated CMake target import file for configuration "Release".
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "adu_utils" for configuration "Release"
set_property(TARGET adu_utils APPEND PROPERTY IMPORTED_CONFIGURATIONS RELEASE)
set_target_properties(adu_utils PROPERTIES
  IMPORTED_LOCATION_RELEASE "${_IMPORT_PREFIX}/lib/adu_utils/libadu_utils.so"
  IMPORTED_SONAME_RELEASE "libadu_utils.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS adu_utils )
list(APPEND _IMPORT_CHECK_FILES_FOR_adu_utils "${_IMPORT_PREFIX}/lib/adu_utils/libadu_utils.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
