# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_tb4_asldwa_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED tb4_asldwa_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(tb4_asldwa_FOUND FALSE)
  elseif(NOT tb4_asldwa_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(tb4_asldwa_FOUND FALSE)
  endif()
  return()
endif()
set(_tb4_asldwa_CONFIG_INCLUDED TRUE)

# output package information
if(NOT tb4_asldwa_FIND_QUIETLY)
  message(STATUS "Found tb4_asldwa: 0.0.0 (${tb4_asldwa_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'tb4_asldwa' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${tb4_asldwa_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(tb4_asldwa_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${tb4_asldwa_DIR}/${_extra}")
endforeach()
