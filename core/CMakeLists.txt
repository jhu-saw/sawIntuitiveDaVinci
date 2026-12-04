# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2011-2024 Johns Hopkins University

# Authors: Anton Deguet
# Created on: 2011-01-20

cmake_minimum_required (VERSION 3.16)
project (sawIntuitiveDaVinciCore VERSION 2.0.0)

find_package (cisst 1.5 REQUIRED)
cisst_cpack_settings (
  VENDOR "JHU"
  MAINTAINER "anton.deguet@jhu.edu")

add_subdirectory (components)

if (TARGET sawIntuitiveDaVinciQt)
  set (sawIntuitiveDaVinci_DIR "${sawIntuitiveDaVinciCore_BINARY_DIR}/components")
  add_subdirectory (examples)
endif ()

include (CPack)
cpack_add_component (sawIntuitiveDaVinci)
cpack_add_component (sawIntuitiveDaVinci-dev
                     DEPENDS sawIntuitiveDaVinci)
cpack_add_component (sawIntuitiveDaVinci-Qt
                     DEPENDS sawIntuitiveDaVinci)
cpack_add_component (sawIntuitiveDaVinci-Examples
                     DEPENDS sawIntuitiveDaVinci sawIntuitiveDaVinci-Qt)
