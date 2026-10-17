cmake_minimum_required(VERSION 3.16)
project(rar_gz_watchdog)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_common_vendor REQUIRED)
find_package(gz-common REQUIRED)

# gz-sim system plugin, found by gz through GZ_SIM_SYSTEM_PLUGIN_PATH (set by rar_sim_bringup's launch file).
add_library(rar_cmd_vel_watchdog SHARED src/cmd_vel_watchdog.cpp)
target_include_directories(rar_cmd_vel_watchdog PRIVATE include)
target_link_libraries(rar_cmd_vel_watchdog
  gz-sim::gz-sim gz-transport::gz-transport gz-msgs::gz-msgs gz-plugin::register gz-common::gz-common)
install(TARGETS rar_cmd_vel_watchdog LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_command_watchdog test/test_command_watchdog.cpp)
  target_include_directories(test_command_watchdog PRIVATE include)
endif()

ament_package()
