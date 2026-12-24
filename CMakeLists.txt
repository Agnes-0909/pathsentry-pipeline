cmake_minimum_required(VERSION 3.16)
project(pathsentry LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(PATHSENTRY_X5 "Build the SC132GS/BPU nodes (requires the X5 SDK)" ON)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Threads REQUIRED)
include(CTest)

set(comm "${CMAKE_CURRENT_SOURCE_DIR}/09_communacation")
rosidl_generate_interfaces(${PROJECT_NAME}
  "${comm}:msg/CameraFrame.msg"
  "${comm}:msg/Detection.msg"
  "${comm}:msg/Perception.msg"
  "${comm}:msg/Location.msg"
  "${comm}:msg/ControlStatus.msg"
  DEPENDENCIES std_msgs geometry_msgs)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
ament_export_dependencies(rosidl_default_runtime)

function(pipeline_node name)
  add_executable(${name} ${ARGN})
  target_include_directories(${name} PRIVATE "${comm}/include")
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  ament_target_dependencies(${name} rclcpp std_msgs std_srvs geometry_msgs)
  target_link_libraries(${name} "${typesupport}")
  install(TARGETS ${name} DESTINATION lib/${PROJECT_NAME})
endfunction()

if(PATHSENTRY_X5)
  set(dev "${CMAKE_CURRENT_SOURCE_DIR}/06_deploy")
  add_library(x5_core STATIC
    ${dev}/src/vio_pipeline.cpp ${dev}/src/cleanup_stack.cpp
    ${dev}/src/sc132gs_linear_1088x1280_raw10_30fps_1lane.c
    ${dev}/src/raw_head_runner.cpp)
  target_include_directories(x5_core PUBLIC ${dev}/include)
  target_link_directories(x5_core PUBLIC /usr/hobot/lib)
  target_link_libraries(x5_core PUBLIC dnn cam vpf hbmem hbrt_bayes_aarch64 cnn_intf alog rt dl)
  pipeline_node(perception_node ${dev}/ros2/perception_node.cpp)
  ament_target_dependencies(perception_node ament_index_cpp)
  target_link_libraries(perception_node x5_core)
  install(FILES ${dev}/models/h2_raw_head.bin DESTINATION share/${PROJECT_NAME}/models)
endif()

pipeline_node(location_node 07_location/src/location_node.cpp)
add_library(c10b STATIC 08_control/src/controller.cpp 08_control/src/protocol.cpp)
target_include_directories(c10b PUBLIC 08_control/include)
target_compile_options(c10b PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(c10b PUBLIC Threads::Threads)
pipeline_node(control_node 08_control/src/control_node.cpp)
target_link_libraries(control_node c10b)
install(DIRECTORY "${comm}/launch" DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  foreach(test IN ITEMS protocol controller)
    add_executable(test_${test} 08_control/tests/${test}.cpp)
    target_link_libraries(test_${test} PRIVATE c10b util)
    add_test(NAME ${test} COMMAND test_${test})
  endforeach()
  add_executable(test_workers 06_deploy/tests/runtime_workers_test.cpp 06_deploy/src/logger.cpp)
  target_include_directories(test_workers PRIVATE 06_deploy/include)
  target_compile_options(test_workers PRIVATE -UNDEBUG)
  target_link_libraries(test_workers PRIVATE Threads::Threads)
  add_test(NAME workers COMMAND test_workers)

  add_executable(test_pipeline "${comm}/tests/pipeline.cpp")
  target_include_directories(test_pipeline PRIVATE "${comm}/include")
  target_compile_options(test_pipeline PRIVATE -Wall -Wextra -Wpedantic -O0)
  ament_target_dependencies(test_pipeline rclcpp std_msgs std_srvs geometry_msgs)
  target_link_libraries(test_pipeline "${typesupport}" c10b util)
  add_dependencies(test_pipeline location_node control_node)
  foreach(mode IN ITEMS mock serial)
    add_test(NAME ros_${mode} COMMAND test_pipeline ${mode})
    set_tests_properties(ros_${mode} PROPERTIES TIMEOUT 35
      ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=74;LD_LIBRARY_PATH=${CMAKE_BINARY_DIR}:$ENV{LD_LIBRARY_PATH}")
  endforeach()
endif()

ament_package()
