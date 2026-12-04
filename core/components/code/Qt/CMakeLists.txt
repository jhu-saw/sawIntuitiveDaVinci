#
# (C) Copyright 2013-2024 Johns Hopkins University (JHU), All Rights Reserved.
#
# --- begin cisst license - do not edit ---
#
# This software is provided "as is" under an open source license, with
# no warranty.  The complete license can be found in license.txt and
# http://www.cisst.org/cisst/license.txt.
#
# --- end cisst license ---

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
