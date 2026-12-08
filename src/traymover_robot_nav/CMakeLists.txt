cmake_minimum_required(VERSION 3.5)
project(traymover_robot_nav)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_lifecycle_manager REQUIRED)
find_package(nav2_navfn_planner REQUIRED)
find_package(nav2_regulated_pure_pursuit_controller REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "srv/UpdateOption22Path.srv" DEPENDENCIES nav_msgs)
rosidl_get_typesupport_target(option22_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

set(dependencies
  geometry_msgs
  nav2_core
  pluginlib
  rclcpp
  rclcpp_lifecycle
  rcl_interfaces
)

add_library(${PROJECT_NAME}_progress_checker SHARED
  src/yaw_progress_checker.cpp
)
ament_target_dependencies(${PROJECT_NAME}_progress_checker ${dependencies})

add_library(${PROJECT_NAME}_straight_line_planner SHARED src/straight_line_planner.cpp)
ament_target_dependencies(${PROJECT_NAME}_straight_line_planner
  nav2_core nav2_costmap_2d nav2_navfn_planner pluginlib tf2_geometry_msgs)

add_library(${PROJECT_NAME}_straight_tracking_controller SHARED src/straight_tracking_controller.cpp)
ament_target_dependencies(${PROJECT_NAME}_straight_tracking_controller
  nav2_core nav2_costmap_2d nav2_regulated_pure_pursuit_controller nav2_util pluginlib
  std_msgs tf2_geometry_msgs)

add_library(${PROJECT_NAME}_option22_local_detour SHARED src/option22_local_detour.cpp)
ament_target_dependencies(${PROJECT_NAME}_option22_local_detour
  nav2_core nav2_costmap_2d pluginlib sensor_msgs std_msgs tf2_geometry_msgs tf2_ros)
target_link_libraries(${PROJECT_NAME}_option22_local_detour ${option22_typesupport})

add_library(${PROJECT_NAME}_option22_bt SHARED src/option22_bt.cpp)
ament_target_dependencies(${PROJECT_NAME}_option22_bt behaviortree_cpp_v3 nav2_behavior_tree)
target_link_libraries(${PROJECT_NAME}_option22_bt ${option22_typesupport})
target_compile_definitions(${PROJECT_NAME}_option22_bt PRIVATE BT_PLUGIN_EXPORT)

add_executable(option18_lifecycle_manager src/option18_lifecycle_manager.cpp)
ament_target_dependencies(option18_lifecycle_manager nav2_lifecycle_manager tf2_ros)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_straight_tracking test/test_straight_tracking.cpp)
  if(TARGET test_straight_tracking)
    ament_target_dependencies(test_straight_tracking nav2_costmap_2d nav_msgs)
    target_link_libraries(test_straight_tracking ${PROJECT_NAME}_straight_line_planner)
  endif()
  ament_add_pytest_test(test_option21_launch test/test_option21_launch.py)
  ament_add_pytest_test(test_option22 test/test_option22.py TIMEOUT 150)
  ament_add_pytest_test(test_map_2d_editor test/test_map_2d_editor.py)
  ament_add_pytest_test(test_fastlio_bag_storage test/test_fastlio_bag_storage.py)
  ament_add_pytest_test(test_launcher_cleanup test/test_launcher_cleanup.py)
  ament_add_pytest_test(test_option21_simulation test/test_option21_simulation.py)
  ament_add_pytest_test(test_option21_airport test/test_option21_airport.py)
  ament_add_pytest_test(test_option21_replay test/test_option21_replay.py)
  ament_add_pytest_test(test_option21_full_chain test/test_option21_full_chain.py)
  ament_add_pytest_test(test_option21_navigation_scene test/test_option21_navigation_scene.py)
  ament_add_pytest_test(test_static_tf_cleanup test/test_static_tf_cleanup.py)
  foreach(option20_test map sensors guard config)
    ament_add_pytest_test(
      test_option20_${option20_test}
      test/test_option20_${option20_test}.py
    )
  endforeach()
  ament_add_pytest_test(
    test_pcd2pgm
    test/test_pcd2pgm.py
  )
  ament_add_pytest_test(
    test_fastlio_online_map_filter
    test/test_fastlio_online_map_filter.py
  )
  ament_add_pytest_test(
    test_pointcloud_angular_filter
    test/test_pointcloud_angular_filter.py
  )
  ament_add_pytest_test(
    test_pcd_clean
    test/test_pcd_clean.py
  )
  ament_add_pytest_test(
    test_nav_simple_config
    test/test_nav_simple_config.py
  )
  ament_add_pytest_test(
    test_nav_clearance_config
    test/test_nav_clearance_config.py
  )
  ament_add_pytest_test(
    test_nav_clearance_planning
    test/test_nav_clearance_planning.py
    TIMEOUT 120
  )
  ament_add_pytest_test(
    test_ndt_replay_tools
    test/test_ndt_replay_tools.py
  )
  ament_add_pytest_test(
    test_motion_diagnostics
    test/test_motion_diagnostics.py
  )
  ament_add_pytest_test(
    test_option10_logging
    test/test_option10_logging.py
  )
  ament_add_pytest_test(
    test_option18_menu
    test/test_option18_menu.py
  )
  ament_add_pytest_test(
    test_option18_launch_graph
    test/test_option18_launch_graph.py
  )
  ament_add_pytest_test(
    test_option18_action_endpoints
    test/test_option18_action_endpoints.py
  )
  ament_add_pytest_test(
    test_option18_navigation_smoke
    test/test_option18_navigation_smoke.py
    TIMEOUT 90
  )
  ament_add_pytest_test(
    test_option18_lifecycle_manager
    test/test_option18_lifecycle_manager.py
    TIMEOUT 90
  )
  ament_add_pytest_test(test_simple_detour test/test_simple_detour.py)
  ament_add_pytest_test(test_detour_forward_progress test/test_detour_forward_progress.py)
  ament_add_pytest_test(
    test_option18_depth_policy
    test/test_option18_depth_policy.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_ndt_height_launch
    test/test_ndt_height_launch.py
  )
  ament_add_pytest_test(
    test_ndt_auto_correction_launch
    test/test_ndt_auto_correction_launch.py
  )
  foreach(detour_test gate core config supervisor goal_proxy velocity_chain)
    ament_add_pytest_test(
      test_detour_${detour_test}
      test/test_detour_${detour_test}.py
    )
  endforeach()
  foreach(guided_test config node test)
    ament_add_pytest_test(
      test_guided_detour_${guided_test}
      test/test_guided_detour_${guided_test}.py
    )
  endforeach()
endif()

install(
  DIRECTORY launch config map rviz behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY scripts/
  DESTINATION lib/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

install(
  TARGETS ${PROJECT_NAME}_progress_checker ${PROJECT_NAME}_straight_line_planner
    ${PROJECT_NAME}_straight_tracking_controller
    ${PROJECT_NAME}_option22_local_detour ${PROJECT_NAME}_option22_bt
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS option18_lifecycle_manager DESTINATION lib/${PROJECT_NAME})

ament_export_libraries(${PROJECT_NAME}_progress_checker)
ament_export_dependencies(${dependencies})
ament_export_dependencies(rosidl_default_runtime)
pluginlib_export_plugin_description_file(nav2_core plugins.xml)

ament_package()
