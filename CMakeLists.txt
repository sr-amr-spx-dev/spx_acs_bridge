# =============================================================================
# @file CMakeLists.txt
# @brief CMake build configuration for spx_acs_bridge
# @author SPX Development Team
# @date 2025-12-27
#
# @copyright Copyright (c) 2025 Syscon Robotics
# @license Apache-2.0
# =============================================================================

cmake_minimum_required(VERSION 3.0.2)
project(spx_acs_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Core ROS dependencies
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  pluginlib
  spx_common
  spx_task_msgs
)

find_package(Boost REQUIRED COMPONENTS system)
find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)

# Paho MQTT C++ library (optional - for full functionality)
set(PAHO_MQTT_FOUND FALSE)
find_package(PahoMqttCpp QUIET)
if(PahoMqttCpp_FOUND)
  set(PAHO_MQTT_FOUND TRUE)
  set(PAHO_MQTT_LIBRARIES PahoMqttCpp::paho-mqttpp3)
  set(PAHO_MQTT_INCLUDE_DIRS "")
  message(STATUS "Found Paho MQTT C++ via CMake")
else()
  # Fallback: try pkg-config
  find_package(PkgConfig QUIET)
  if(PkgConfig_FOUND)
    pkg_check_modules(PAHO_MQTT_CPP QUIET paho-mqttpp3)
    if(PAHO_MQTT_CPP_FOUND)
      set(PAHO_MQTT_FOUND TRUE)
      set(PAHO_MQTT_LIBRARIES ${PAHO_MQTT_CPP_LIBRARIES})
      set(PAHO_MQTT_INCLUDE_DIRS ${PAHO_MQTT_CPP_INCLUDE_DIRS})
      message(STATUS "Found Paho MQTT C++ via pkg-config")
    endif()
  endif()
endif()

if(NOT PAHO_MQTT_FOUND)
  message(WARNING "Paho MQTT C++ library not found. Building with stub implementation.")
  message(WARNING "Install paho.mqtt.cpp for full MQTT functionality:")
  message(WARNING "  sudo apt-get install libpaho-mqttpp-dev libpaho-mqtt-dev")
  set(SPX_NO_PAHO_MQTT TRUE)
endif()

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}_mqtt_client ${PROJECT_NAME}_node
  CATKIN_DEPENDS roscpp std_msgs std_srvs geometry_msgs sensor_msgs pluginlib spx_common spx_task_msgs
  DEPENDS Boost
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
  ${PAHO_MQTT_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIRS}
)

# Define SPX_ROS1 for ROS Noetic
add_definitions(-DSPX_ROS1)

# Library - MQTT Client
add_library(${PROJECT_NAME}_mqtt_client
  src/mqtt_client.cpp
)

if(SPX_NO_PAHO_MQTT)
  target_compile_definitions(${PROJECT_NAME}_mqtt_client PRIVATE SPX_NO_PAHO_MQTT)
  target_link_libraries(${PROJECT_NAME}_mqtt_client
    ${Boost_LIBRARIES}
    Threads::Threads
  )
elseif(PAHO_MQTT_FOUND)
  target_link_libraries(${PROJECT_NAME}_mqtt_client
    ${PAHO_MQTT_LIBRARIES}
    ${Boost_LIBRARIES}
    Threads::Threads
  )
endif()

# Library - ACS Bridge Node
add_library(${PROJECT_NAME}_node
  src/acs_bridge_node.cpp
)

target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}_mqtt_client
  ${catkin_LIBRARIES}
  ${Boost_LIBRARIES}
  Threads::Threads
  yaml-cpp
)

add_dependencies(${PROJECT_NAME}_node
  ${catkin_EXPORTED_TARGETS}
)

# Executable - ACS Bridge Node
add_executable(acs_bridge_node_exe
  src/nodes/acs_bridge_node_exe.cpp
)

target_link_libraries(acs_bridge_node_exe
  ${PROJECT_NAME}_node
  ${catkin_LIBRARIES}
)

add_dependencies(acs_bridge_node_exe
  ${catkin_EXPORTED_TARGETS}
)

# Install
install(TARGETS 
  ${PROJECT_NAME}_mqtt_client
  ${PROJECT_NAME}_node
  acs_bridge_node_exe
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.hpp"
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

# Testing
if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  
  # Unit tests for MQTT client
  catkin_add_gtest(test_mqtt_client test/test_mqtt_client.cpp)
  if(TARGET test_mqtt_client)
    target_link_libraries(test_mqtt_client 
      ${PROJECT_NAME}_mqtt_client
      ${catkin_LIBRARIES}
      Threads::Threads
    )
  endif()
endif()
