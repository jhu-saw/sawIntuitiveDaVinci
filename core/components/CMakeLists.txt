#
# (C) Copyright 2011-2021 Johns Hopkins University (JHU), All Rights Reserved.
#
# --- begin cisst license - do not edit ---
#
# This software is provided "as is" under an open source license, with
# no warranty.  The complete license can be found in license.txt and
# http://www.cisst.org/cisst/license.txt.
#
# --- end cisst license ---

cmake_minimum_required (VERSION 3.16)
project (sawIntuitiveDaVinci VERSION 2.0.0)

find_package (cisst 1.5 REQUIRED COMPONENTS
  cisstCommon
  cisstOSAbstraction
  cisstMultiTask
  cisstParameterTypes)

find_package (isi_api QUIET CONFIG)
if (NOT isi_api_FOUND)
  message (STATUS "Skipping sawIntuitiveDaVinci. Set isi_api_DIR to the Intuitive Surgical SDK's CMake directory.")
  return ()
endif ()

if (NOT CISST_USE_SI_UNITS)
  message (FATAL_ERROR "sawIntuitiveDaVinci requires cisst built with CISST_USE_SI_UNITS=ON")
endif ()

cisst_set_output_path ()
if (NOT LIBRARY_OUTPUT_PATH)
  set (LIBRARY_OUTPUT_PATH "${sawIntuitiveDaVinci_BINARY_DIR}/lib")
endif ()

set (sawIntuitiveDaVinci_INCLUDE_DIR "${sawIntuitiveDaVinci_SOURCE_DIR}/include"
                                    "${sawIntuitiveDaVinci_BINARY_DIR}/include")
set (sawIntuitiveDaVinci_HEADER_DIR "${sawIntuitiveDaVinci_SOURCE_DIR}/include/sawIntuitiveDaVinci")
set (sawIntuitiveDaVinci_LIBRARY_DIR "${LIBRARY_OUTPUT_PATH}")
set (sawIntuitiveDaVinci_LIBRARIES sawIntuitiveDaVinci)
if (CISST_HAS_QT)
  list (PREPEND sawIntuitiveDaVinci_LIBRARIES sawIntuitiveDaVinciQt)
endif ()
# The final executable must link the SDK archive after the SAW libraries.
list (APPEND sawIntuitiveDaVinci_LIBRARIES ${isi_api_LIBRARIES})

cisst_add_config_files (sawIntuitiveDaVinci)

add_library (sawIntuitiveDaVinci ${IS_SHARED}
  "${sawIntuitiveDaVinci_HEADER_DIR}/sawIntuitiveDaVinciExport.h"
  "${sawIntuitiveDaVinci_HEADER_DIR}/mtsIntuitiveDaVinci.h"
  "${sawIntuitiveDaVinci_BINARY_DIR}/include/sawIntuitiveDaVinci/sawIntuitiveDaVinciRevision.h"
  code/mtsIntuitiveDaVinci.cpp)
set_target_properties (sawIntuitiveDaVinci PROPERTIES
  VERSION ${sawIntuitiveDaVinci_VERSION}
  FOLDER "sawIntuitiveDaVinci")

target_include_directories (sawIntuitiveDaVinci
  PUBLIC
    $<BUILD_INTERFACE:${sawIntuitiveDaVinci_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${sawIntuitiveDaVinci_BINARY_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE "${isi_api_INCLUDE_DIR}")
target_link_libraries (sawIntuitiveDaVinci PUBLIC ${cisst_LIBRARIES})

# The Linux SDK archive is not PIC. Link it into the executable in shared builds.
if (NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR NOT CISST_BUILD_SHARED_LIBS)
  target_link_libraries (sawIntuitiveDaVinci PRIVATE ${isi_api_LIBRARIES})
endif ()

if (CISST_HAS_QT)
  add_subdirectory (code/Qt)
endif ()

install (DIRECTORY "${sawIntuitiveDaVinci_SOURCE_DIR}/include/sawIntuitiveDaVinci"
                   "${sawIntuitiveDaVinci_BINARY_DIR}/include/sawIntuitiveDaVinci"
  DESTINATION include
  COMPONENT sawIntuitiveDaVinci-dev)
install (TARGETS sawIntuitiveDaVinci
  COMPONENT sawIntuitiveDaVinci
  RUNTIME DESTINATION bin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib)
