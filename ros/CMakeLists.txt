#
# (C) Copyright 2009-2024 Johns Hopkins University (JHU), All Rights Reserved.
#
# --- begin cisst license - do not edit ---
#
# This software is provided "as is" under an open source license, with
# no warranty.  The complete license can be found in license.txt and
# http://www.cisst.org/cisst/license.txt.
#
# --- end cisst license ---

cmake_minimum_required (VERSION 3.16)
project (intuitive_da_vinci VERSION 1.1.0)

find_package (cisst 1.5 REQUIRED COMPONENTS cisstMultiTask cisstParameterTypes)

set (ROS1_depends cisst_ros_crtk roscpp roslib)
find_package (catkin QUIET COMPONENTS ${ROS1_depends})
if (catkin_FOUND)
  catkin_package (CATKIN_DEPENDS ${ROS1_depends})
else ()
  find_package (ament_cmake REQUIRED)
  set (ROS2_depends
    rclcpp std_msgs std_srvs geometry_msgs sensor_msgs diagnostic_msgs
    tf2_ros tf2_msgs cisst_msgs crtk_msgs cisst_ros_bridge cisst_ros_crtk)
  foreach (_dep IN LISTS ROS2_depends)
    find_package (${_dep} REQUIRED)
  endforeach ()
endif ()

find_package (sawIntuitiveDaVinci 2.0 QUIET)

if (CISST_HAS_QT AND sawIntuitiveDaVinci_FOUND)
  find_package (cisst 1.5 REQUIRED COMPONENTS cisstCommonQt cisstMultiTask cisstParameterTypes)
  cisst_set_output_path ()

  add_executable (intuitive_da_vinci
    include/isi_ros/isi_ros.h
    src/isi_ros.cpp
    src/isi_console.cpp)
  target_include_directories (intuitive_da_vinci PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    ${sawIntuitiveDaVinci_INCLUDE_DIR}
    ${catkin_INCLUDE_DIRS})
  target_link_directories (intuitive_da_vinci PRIVATE ${sawIntuitiveDaVinci_LIBRARY_DIR})
  target_link_libraries (intuitive_da_vinci PRIVATE
    ${sawIntuitiveDaVinci_LIBRARIES}
    ${catkin_LIBRARIES}
    ${cisst_LIBRARIES})

  # The Linux SDK archive was built without position-independent code.
  if (CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_options (intuitive_da_vinci PRIVATE -no-pie)
  endif ()

  if (ament_cmake_FOUND)
    ament_target_dependencies (intuitive_da_vinci PUBLIC ${ROS2_depends})
  endif ()

  install (TARGETS intuitive_da_vinci RUNTIME DESTINATION lib/${PROJECT_NAME})
else ()
  message (STATUS "Skipping intuitive_da_vinci. The ROS console requires sawIntuitiveDaVinci and cisst Qt support.")
endif ()

if (ament_cmake_FOUND)
  ament_package ()
endif ()
