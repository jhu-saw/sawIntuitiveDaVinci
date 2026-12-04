# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2013-2024 Johns Hopkins University

find_package (cisst 1.5 REQUIRED COMPONENTS
  cisstMultiTaskQt
  cisstParameterTypesQt)

add_library (sawIntuitiveDaVinciQt ${IS_SHARED}
  "${sawIntuitiveDaVinci_HEADER_DIR}/mtsIntuitiveDaVinciQt.h"
  "${sawIntuitiveDaVinci_HEADER_DIR}/mtsIntuitiveDaVinciArmQtWidget.h"
  mtsIntuitiveDaVinciQt.cpp
  mtsIntuitiveDaVinciArmQtWidget.cpp)
set_target_properties (sawIntuitiveDaVinciQt PROPERTIES
  AUTOMOC ON
  VERSION ${sawIntuitiveDaVinci_VERSION}
  FOLDER "sawIntuitiveDaVinci")
target_link_libraries (sawIntuitiveDaVinciQt PUBLIC sawIntuitiveDaVinci ${cisst_LIBRARIES})

install (TARGETS sawIntuitiveDaVinciQt
  COMPONENT sawIntuitiveDaVinci-Qt
  RUNTIME DESTINATION bin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib)
