cmake_minimum_required(VERSION 3.16)
project(rebotarm_hardware LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

find_package(ament_cmake REQUIRED)
find_package(motorbridge_vendor REQUIRED)
foreach(dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${dependency} REQUIRED)
endforeach()

add_library(${PROJECT_NAME} SHARED
  src/rebotarm_dm_hardware.cpp
  src/rebotarm_rs_hardware.cpp
  src/robstride_protocol.cpp
  src/usb2can_serial.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(${PROJECT_NAME} PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})
target_link_libraries(${PROJECT_NAME} PRIVATE motorbridge_vendor::motor_abi)

pluginlib_export_plugin_description_file(hardware_interface rebotarm_hardware_plugins.xml)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rebotarm_dm_hardware test/test_rebotarm_dm_hardware.cpp)
  ament_target_dependencies(test_rebotarm_dm_hardware hardware_interface pluginlib rclcpp)
  ament_add_gtest(test_rebotarm_rs_hardware test/test_rebotarm_rs_hardware.cpp)
  ament_target_dependencies(test_rebotarm_rs_hardware hardware_interface pluginlib rclcpp)
  ament_add_gtest(test_rebotarm_rs_lifecycle test/test_rebotarm_rs_lifecycle.cpp)
  ament_target_dependencies(
    test_rebotarm_rs_lifecycle hardware_interface pluginlib rclcpp rclcpp_lifecycle)
  ament_add_gtest(test_robstride_protocol test/test_robstride_protocol.cpp)
  target_link_libraries(test_robstride_protocol ${PROJECT_NAME})
endif()

ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
