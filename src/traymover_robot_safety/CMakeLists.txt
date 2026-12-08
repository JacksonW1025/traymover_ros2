cmake_minimum_required(VERSION 3.8)
project(traymover_robot_safety)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

set(CMAKE_AUTOMOC ON)

set(HDR_FILES
  include/traymover_robot_safety/estop_panel.hpp
  include/traymover_robot_safety/map_edit_tool.hpp
  include/traymover_robot_safety/map_editor_panel.hpp
  include/traymover_robot_safety/map_editor_state.hpp
  include/traymover_robot_safety/option20_health_panel.hpp
  include/traymover_robot_safety/option22_camera_panel.hpp
  include/traymover_robot_safety/option22_lidar_panel.hpp
  include/traymover_robot_safety/option22_map_follow_panel.hpp
)

qt5_wrap_cpp(MOC_FILES ${HDR_FILES})

add_library(${PROJECT_NAME} SHARED
  src/estop_panel.cpp
  src/map_edit_tool.cpp
  src/map_editor_panel.cpp
  src/map_editor_state.cpp
  src/option20_health_panel.cpp
  src/option22_camera_panel.cpp
  src/option22_lidar_panel.cpp
  src/option22_map_follow_panel.cpp
  ${HDR_FILES}
  ${MOC_FILES}
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rviz_common
  rviz_rendering
  sensor_msgs
  std_msgs
  std_srvs
)

target_link_libraries(${PROJECT_NAME}
  Qt5::Widgets
)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

add_library(depth_estop_evaluator STATIC
  src/depth_estop_evaluator.cpp
)
set_target_properties(depth_estop_evaluator PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(depth_estop_evaluator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(depth_estop_evaluator sensor_msgs)

add_executable(traymover_auto_estop
  src/auto_estop_node.cpp
)
target_link_libraries(traymover_auto_estop depth_estop_evaluator)
ament_target_dependencies(traymover_auto_estop
  rclcpp
  sensor_msgs
  std_msgs
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS traymover_auto_estop
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  PROGRAMS scripts/traymover_estop_keyboard
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_environment_hooks(env/realsense.sh)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(
    test_depth_estop_evaluator
    test/test_depth_estop_evaluator.cpp
  )
  target_link_libraries(test_depth_estop_evaluator depth_estop_evaluator)
  ament_target_dependencies(test_depth_estop_evaluator sensor_msgs)
  ament_add_gtest(test_option20_health_panel test/test_option20_health_panel.cpp)
  target_link_libraries(test_option20_health_panel ${PROJECT_NAME} Qt5::Widgets)
  ament_target_dependencies(test_option20_health_panel rclcpp rviz_common std_msgs)
  ament_add_gtest(test_option22_rviz_panels test/test_option22_rviz_panels.cpp)
  target_link_libraries(test_option22_rviz_panels ${PROJECT_NAME} Qt5::Widgets)
  ament_target_dependencies(test_option22_rviz_panels rclcpp rviz_common sensor_msgs std_msgs)
  ament_add_gtest(test_map_editor_rviz test/test_map_editor_rviz.cpp)
  target_link_libraries(test_map_editor_rviz ${PROJECT_NAME} Qt5::Widgets)
  ament_target_dependencies(test_map_editor_rviz rclcpp rviz_common rviz_rendering std_msgs)
  ament_add_pytest_test(
    test_safety_config
    test/test_safety_config.py
  )
  ament_add_pytest_test(
    test_auto_estop_reason
    test/test_auto_estop_reason.py
    ENV "TRAYMOVER_AUTO_ESTOP_BINARY=$<TARGET_FILE:traymover_auto_estop>"
    TIMEOUT 90
  )
endif()

ament_export_dependencies(
  rclcpp
  rviz_common
  rviz_rendering
  sensor_msgs
  std_msgs
  std_srvs
)
ament_export_libraries(${PROJECT_NAME})

ament_package()
