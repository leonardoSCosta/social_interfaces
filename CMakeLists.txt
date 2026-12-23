cmake_minimum_required(VERSION 3.8)
project(social_interfaces)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(social_signs_msgs REQUIRED)
find_package(sd_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(people_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(SQLite3 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SDL2 REQUIRED sdl2)
pkg_check_modules(SDL2_MIXER REQUIRED SDL2_mixer)

set(SOCIAL_INTERFACES_DEPS
  rclcpp
  rclcpp_action
  ament_index_cpp
  social_signs_msgs
  sd_msgs
  behaviortree_cpp
  nav2_msgs
  people_msgs
  diagnostic_msgs
  std_msgs
  geometry_msgs
  visualization_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# Shared core library (audio + led + SIM arbiter + CARE + BT nodes + ROS nodes)
add_library(social_interfaces_core SHARED
  src/audio/audio_catalog.cpp
  src/audio/audio_player.cpp
  src/audio/audio_arbiter.cpp
  src/audio/audio_interface_node.cpp
  src/led/led_catalog.cpp
  src/led/led_driver.cpp
  src/led/predictive_nav_led.cpp
  src/led/led_arbiter.cpp
  src/led/led_rviz_visualizer.cpp
  src/led/led_interface_node.cpp
  src/sim/care_catalog.cpp
  src/sim/media_channel_arbiter.cpp
  src/sim/world_state_bridge.cpp
  src/sim/nav2_param_modulator.cpp
  src/sim/bt_nodes.cpp
  src/sim/sim_bt_monitor.cpp
  src/sim/social_interface_manager_node.cpp
)
target_include_directories(social_interfaces_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${SDL2_INCLUDE_DIRS}
  ${SDL2_MIXER_INCLUDE_DIRS}
)
target_link_libraries(social_interfaces_core
  yaml-cpp
  SQLite::SQLite3
  ${SDL2_LIBRARIES}
  ${SDL2_MIXER_LIBRARIES}
)
ament_target_dependencies(social_interfaces_core ${SOCIAL_INTERFACES_DEPS})

# Executable 1: Audio Interface Node
add_executable(audio_interface_node
  src/audio/audio_interface_main.cpp
)
target_link_libraries(audio_interface_node social_interfaces_core)
ament_target_dependencies(audio_interface_node ${SOCIAL_INTERFACES_DEPS})

# Executable 2: LED Strip Interface Node
add_executable(led_interface_node
  src/led/led_interface_main.cpp
)
target_link_libraries(led_interface_node social_interfaces_core)
ament_target_dependencies(led_interface_node ${SOCIAL_INTERFACES_DEPS})

# Executable 3: Social Interface Manager (SIM) BT.CPP v4 Server
add_executable(social_interface_manager_node
  src/sim/social_interface_manager_main.cpp
)
target_link_libraries(social_interface_manager_node social_interfaces_core)
ament_target_dependencies(social_interface_manager_node ${SOCIAL_INTERFACES_DEPS})

install(TARGETS
  social_interfaces_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  audio_interface_node
  led_interface_node
  social_interface_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config behavior_trees launch sounds docs web_monitor
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/compile_sonic_pi.py
  scripts/bt_monitor_web.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_audio_arbiter
    test/test_audio_arbiter.cpp
  )
  target_link_libraries(test_audio_arbiter social_interfaces_core)
  ament_target_dependencies(test_audio_arbiter ${SOCIAL_INTERFACES_DEPS})

  ament_add_gtest(test_media_channel_arbiter
    test/test_media_channel_arbiter.cpp
  )
  target_link_libraries(test_media_channel_arbiter social_interfaces_core)
  ament_target_dependencies(test_media_channel_arbiter ${SOCIAL_INTERFACES_DEPS})

  ament_add_gtest(test_sim_behavior_tree
    test/test_sim_behavior_tree.cpp
  )
  target_link_libraries(test_sim_behavior_tree social_interfaces_core)
  ament_target_dependencies(test_sim_behavior_tree ${SOCIAL_INTERFACES_DEPS})

  ament_add_gtest(test_led_arbiter
    test/test_led_arbiter.cpp
  )
  target_link_libraries(test_led_arbiter social_interfaces_core)
  ament_target_dependencies(test_led_arbiter ${SOCIAL_INTERFACES_DEPS})

  ament_add_gtest(test_predictive_nav_led
    test/test_predictive_nav_led.cpp
  )
  target_link_libraries(test_predictive_nav_led social_interfaces_core)
  ament_target_dependencies(test_predictive_nav_led ${SOCIAL_INTERFACES_DEPS})

  ament_add_gtest(test_led_rviz_visualizer
    test/test_led_rviz_visualizer.cpp
  )
  target_link_libraries(test_led_rviz_visualizer social_interfaces_core)
  ament_target_dependencies(test_led_rviz_visualizer ${SOCIAL_INTERFACES_DEPS})

  ament_add_gtest(test_sim_bt_monitor
    test/test_sim_bt_monitor.cpp
  )
  target_link_libraries(test_sim_bt_monitor social_interfaces_core SQLite::SQLite3)
  ament_target_dependencies(test_sim_bt_monitor ${SOCIAL_INTERFACES_DEPS})
endif()

ament_export_include_directories(include)
ament_export_libraries(social_interfaces_core)
ament_export_dependencies(${SOCIAL_INTERFACES_DEPS})
ament_package()
