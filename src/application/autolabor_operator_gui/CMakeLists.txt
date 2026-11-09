cmake_minimum_required(VERSION 3.0.2)
project(autolabor_operator_gui)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)

find_package(catkin REQUIRED COMPONENTS
  actionlib_msgs
  autolabor_coverage
  autolabor_canbus_driver
  autolabor_fod_msgs
  diagnostic_msgs
  dynamic_reconfigure
  geometry_msgs
  nav_msgs
  roscpp
  roslib
  rviz
  sensor_msgs
  std_msgs
  std_srvs
  sweeper_mcp
  tf2_ros
)

find_package(Qt5 REQUIRED COMPONENTS
  Core
  Concurrent
  Widgets
  Network
)

# MapDisplay exposes its loaded texture dimensions only from RViz's default
# plugin library.  The GUI links it directly so startup can verify that the
# embedded display (not merely a parallel /map subscriber) is actually ready.
find_library(RVIZ_DEFAULT_PLUGIN_LIBRARY
  NAMES rviz_default_plugin
  HINTS ${catkin_LIBRARY_DIRS}
)
if(NOT RVIZ_DEFAULT_PLUGIN_LIBRARY)
  message(FATAL_ERROR "RViz default plugin library is required")
endif()

catkin_package(
  CATKIN_DEPENDS
    actionlib_msgs
    autolabor_coverage
    autolabor_canbus_driver
    autolabor_fod_msgs
    diagnostic_msgs
    dynamic_reconfigure
    geometry_msgs
    nav_msgs
    roscpp
    roslib
    rviz
    sensor_msgs
    std_msgs
    std_srvs
    sweeper_mcp
    tf2_ros
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}_support STATIC
  src/coverage_region_store.cpp
  include/autolabor_operator_gui/coverage_region_store.h
)

target_link_libraries(${PROJECT_NAME}_support
  Qt5::Core
)

add_library(${PROJECT_NAME}_window STATIC
  src/ros_graph_reconnect.cpp
  src/ai_control.cpp
  src/auto_initial_pose.cpp
  src/main_window.cpp
  src/surround_integration.cpp
  src/bev_integration.cpp
  src/navigation_tuning_page.cpp
  include/autolabor_operator_gui/main_window.h
)

add_dependencies(${PROJECT_NAME}_window
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(${PROJECT_NAME}_window
  ${PROJECT_NAME}_support
  ${PROJECT_NAME}_surround
  Qt5::Concurrent
  Qt5::Widgets
  ${RVIZ_DEFAULT_PLUGIN_LIBRARY}
  ${catkin_LIBRARIES}
)

add_library(${PROJECT_NAME}_surround STATIC
  src/surround_preview_client.cpp
  src/bev_preview_client.cpp
  include/autolabor_operator_gui/surround_preview_client.h
  include/autolabor_operator_gui/bev_preview_client.h
)
target_link_libraries(${PROJECT_NAME}_surround Qt5::Widgets Qt5::Network)

add_executable(${PROJECT_NAME}_node src/main.cpp)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_window)
# Keep optimized field builds useful for post-mortem backtraces.
target_compile_options(${PROJECT_NAME}_window PRIVATE -g -fno-omit-frame-pointer)
target_compile_options(${PROJECT_NAME}_node PRIVATE -g -fno-omit-frame-pointer)

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_gtest(test_bev_preview test/test_bev_preview.cpp)
  if(TARGET test_bev_preview)
    target_link_libraries(test_bev_preview ${PROJECT_NAME}_surround Qt5::Widgets Qt5::Network)
  endif()
  catkin_add_gtest(test_surround_preview test/test_surround_preview.cpp)
  if(TARGET test_surround_preview)
    target_link_libraries(test_surround_preview ${PROJECT_NAME}_surround Qt5::Widgets Qt5::Network)
  endif()
  add_rostest_gtest(test_rviz_callback_isolation
    test/rviz_callback_isolation.test
    test/test_rviz_callback_isolation.cpp
  )
  target_link_libraries(test_rviz_callback_isolation ${PROJECT_NAME}_window)
  catkin_add_nosetests(test/test_operator_gui_contract.py)
  catkin_add_gtest(test_minimum_rectangle test/test_minimum_rectangle.cpp)
  if(TARGET test_minimum_rectangle)
    target_link_libraries(test_minimum_rectangle ${catkin_LIBRARIES})
  endif()
  catkin_add_gtest(test_coverage_region_store
    test/test_coverage_region_store.cpp
  )
  if(TARGET test_coverage_region_store)
    target_link_libraries(test_coverage_region_store
      ${PROJECT_NAME}_support
      Qt5::Core
    )
  endif()
endif()

install(TARGETS ${PROJECT_NAME}_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES README.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
