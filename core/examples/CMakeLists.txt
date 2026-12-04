# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2009-2024 Johns Hopkins University

cmake_minimum_required (VERSION 3.16)
project (sawIntuitiveDaVinciExamples VERSION 2.0.0)

find_package (cisst 1.5 REQUIRED COMPONENTS cisstCommonQt cisstMultiTask)
find_package (sawIntuitiveDaVinci 2.0 REQUIRED)

cisst_set_output_path ()

add_executable (sawIntuitiveDaVinciConsoleQt console.cpp)
set_target_properties (sawIntuitiveDaVinciConsoleQt PROPERTIES FOLDER "sawIntuitiveDaVinci")
target_include_directories (sawIntuitiveDaVinciConsoleQt PRIVATE ${sawIntuitiveDaVinci_INCLUDE_DIR})
target_link_directories (sawIntuitiveDaVinciConsoleQt PRIVATE ${sawIntuitiveDaVinci_LIBRARY_DIR})
target_link_libraries (sawIntuitiveDaVinciConsoleQt PRIVATE ${sawIntuitiveDaVinci_LIBRARIES} ${cisst_LIBRARIES})

# The Linux SDK archive was built without position-independent code.
if (CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_options (sawIntuitiveDaVinciConsoleQt PRIVATE -no-pie)
endif ()

install (TARGETS sawIntuitiveDaVinciConsoleQt
  COMPONENT sawIntuitiveDaVinci-Examples
  RUNTIME DESTINATION bin)
