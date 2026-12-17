
cmake_minimum_required(VERSION 3.8)
project(panda_custom_controllers)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ControllerDebug.msg"
  DEPENDENCIES builtin_interfaces
)

add_library(panda_trajectory STATIC
  src/quintic_trajectory.cpp
)

target_compile_features(panda_trajectory PUBLIC cxx_std_17)

target_include_directories(panda_trajectory PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

set_target_properties(panda_trajectory PROPERTIES
  POSITION_INDEPENDENT_CODE ON
)

add_library(panda_controller_plugin SHARED
  src/panda_effort_controller.cpp
)

target_compile_features(panda_controller_plugin PUBLIC cxx_std_17)
target_include_directories(panda_controller_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(panda_controller_plugin
  rclcpp
  controller_interface
  hardware_interface
  pluginlib
  realtime_tools
  builtin_interfaces
)

rosidl_get_typesupport_target(
  cpp_typesupport_target
  ${PROJECT_NAME}
  "rosidl_typesupport_cpp"
)

target_link_libraries(
  panda_controller_plugin
  "${cpp_typesupport_target}"
  panda_trajectory
)

set_target_properties(
  panda_controller_plugin
  PROPERTIES OUTPUT_NAME "${PROJECT_NAME}"
)

pluginlib_export_plugin_description_file(
  controller_interface
  panda_custom_controllers.xml
)

install(
  TARGETS panda_controller_plugin
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config description launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES panda_custom_controllers.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  rclcpp
  controller_interface
  hardware_interface
  pluginlib
  realtime_tools
  builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_quintic_trajectory
    test/test_quintic_trajectory.cpp
  )

  if(TARGET test_quintic_trajectory)
    target_link_libraries(test_quintic_trajectory
      panda_trajectory
    )
  endif()
endif()

ament_package()

