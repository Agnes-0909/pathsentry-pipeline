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
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs video calib3d)
find_package(nav_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
add_executable(read_gs130w 07_location/tools/read_gs130w.cpp)
install(TARGETS read_gs130w DESTINATION lib/${PROJECT_NAME})
install(FILES 11_visualization/trajectory.rviz DESTINATION share/${PROJECT_NAME})
install(DIRECTORY 07_location/calibration DESTINATION share/${PROJECT_NAME})
include(CTest)

set(comm "${CMAKE_CURRENT_SOURCE_DIR}/09_communacation")
rosidl_generate_interfaces(${PROJECT_NAME}
  "${comm}:msg/CameraFrame.msg"
  "${comm}:msg/Detection.msg"
  "${comm}:msg/Perception.msg"
  "${comm}:msg/StereoPair.msg"
  "${comm}:msg/Visual.msg"
  "${comm}:msg/Obstacles.msg"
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
  target_link_libraries(perception_node x5_core opencv_core)
  if(EXISTS "${CMAKE_SOURCE_DIR}/3rdlibrary/RDK_CAMERA/include" AND NOT EXISTS "/usr/include/hbn_api.h")
    foreach(sdk DNN RDK_CAMERA)
      set(base "${CMAKE_SOURCE_DIR}/3rdlibrary/${sdk}")
      target_include_directories(x5_core SYSTEM PUBLIC "${base}/include")
      target_link_directories(x5_core PUBLIC "${base}/lib")
      target_link_options(x5_core PUBLIC "-Wl,-rpath-link,${base}/lib" "-Wl,--allow-shlib-undefined")
    endforeach()
  endif()
  install(FILES ${dev}/models/h2_raw_head.bin DESTINATION share/${PROJECT_NAME}/models)
endif()

add_library(stereo_core STATIC 07_location/src/stereo.cpp 07_location/src/depth.cpp)
target_include_directories(stereo_core PUBLIC 07_location/include)
target_link_libraries(stereo_core PUBLIC ${OpenCV_LIBS} Threads::Threads)
add_executable(stereo_replay 07_location/tools/replay.cpp)
target_link_libraries(stereo_replay PRIVATE stereo_core)
install(TARGETS stereo_replay DESTINATION lib/${PROJECT_NAME})
pipeline_node(visual_node 07_location/src/visual_node.cpp)
pipeline_node(fusion_node 07_location/src/fusion_node.cpp)
add_library(planning INTERFACE)
target_link_libraries(planning INTERFACE stereo_core)
target_include_directories(planning INTERFACE 08_control/include 10_planning/include)
pipeline_node(planner_node 10_planning/src/planner_node.cpp)
target_link_libraries(planner_node planning)
foreach(t visual_node fusion_node planner_node)
  ament_target_dependencies(${t} ament_index_cpp nav_msgs tf2_msgs)
  target_link_libraries(${t} stereo_core)
endforeach()
pipeline_node(location_node 07_location/src/location_node.cpp)
add_library(c10b STATIC 08_control/src/controller.cpp 08_control/src/protocol.cpp)
target_include_directories(c10b PUBLIC 08_control/include)
target_compile_options(c10b PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(c10b PUBLIC Threads::Threads)
pipeline_node(control_node 08_control/src/control_node.cpp)
target_link_libraries(control_node c10b)
install(DIRECTORY "${comm}/launch" DESTINATION share/${PROJECT_NAME})

if(PATHSENTRY_X5)
  add_executable(run_auto_driving 08_control/src/run_auto_driving.cpp)
  pipeline_node(auto_node 08_control/src/auto_node.cpp 11_visualization/live/map_feed.cpp)
  target_include_directories(auto_node PRIVATE 11_visualization/live)
  install(FILES 11_visualization/live/map_server.py 11_visualization/live/index.html
          DESTINATION share/${PROJECT_NAME}/live)
  ament_target_dependencies(auto_node ament_index_cpp nav_msgs)
  target_link_libraries(auto_node planning)
  target_compile_options(auto_node PRIVATE -O2)
  add_dependencies(run_auto_driving auto_node perception_node visual_node fusion_node)
endif()

if(BUILD_TESTING)
  if(PATHSENTRY_X5)
    add_test(NAME map_server COMMAND /usr/bin/python3 -B
      "${CMAKE_CURRENT_SOURCE_DIR}/11_visualization/live/test_map_server.py")
  endif()
  add_executable(return_replay 08_control/tests/return_replay.cpp)
  add_test(NAME return_replay COMMAND return_replay
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/reports/left_after_update_20261226/timing.csv)
  add_executable(arc_depth_replay 08_control/tests/arc_depth_replay.cpp)
  add_test(NAME arc_depth_replay COMMAND arc_depth_replay
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/reports/left_20261226/depth_timing.csv)
  add_executable(stereo_snapshot EXCLUDE_FROM_ALL 07_location/tools/stereo_snapshot.cpp)
  ament_target_dependencies(stereo_snapshot rclcpp std_msgs)
  target_link_libraries(stereo_snapshot "${typesupport}")
  target_compile_options(stereo_snapshot PRIVATE -Wall -Wextra -Wpedantic -O0)
  add_executable(test_rolling "${comm}/tests/rolling.cpp")
  target_link_libraries(test_rolling PRIVATE planning)
  target_compile_options(test_rolling PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME rolling COMMAND test_rolling
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/return60.yaml)
  add_executable(test_distance_task "${comm}/tests/distance_task.cpp")
  target_link_libraries(test_distance_task PRIVATE planning)
  add_test(NAME distance_task COMMAND test_distance_task
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/return60.yaml)
  add_executable(replay_distance 10_planning/tools/replay_distance.cpp)
  target_link_libraries(replay_distance PRIVATE planning)
  add_executable(test_distance_replan "${comm}/tests/distance_replan.cpp")
  target_link_libraries(test_distance_replan PRIVATE planning)
  add_test(NAME distance_replan COMMAND test_distance_replan
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/return60.yaml
    ${CMAKE_CURRENT_SOURCE_DIR}/10_planning/reports/distance3_20261226b)
  add_executable(test_line_trial "${comm}/tests/line_trial.cpp")
  add_executable(steering_course "${comm}/tests/steering_course.cpp")
  target_link_libraries(steering_course PRIVATE planning)
  add_test(NAME steering_course COMMAND steering_course
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/camera_to_base.yaml
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/gs130w.yaml
    ${CMAKE_CURRENT_SOURCE_DIR}/10_planning/reports/course4_cells_20261226.csv)
  add_test(NAME completed_arcs COMMAND steering_course
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/camera_to_base.yaml
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/gs130w.yaml
    ${CMAKE_CURRENT_SOURCE_DIR}/10_planning/reports/course4_cells_20261226.csv --completed-arcs)
  target_link_libraries(test_line_trial PRIVATE planning)
  add_test(NAME line_trial COMMAND test_line_trial
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/camera_to_base.yaml
    ${CMAKE_CURRENT_SOURCE_DIR}/10_planning/reports/course4_cells_20261226.csv)
  add_executable(trial_ros EXCLUDE_FROM_ALL "${comm}/tests/trial_ros.cpp")
  target_include_directories(trial_ros PRIVATE "${comm}/include")
  target_compile_options(trial_ros PRIVATE -Wall -Wextra -O0)
  ament_target_dependencies(trial_ros rclcpp ament_index_cpp std_msgs std_srvs nav_msgs geometry_msgs)
  target_link_libraries(trial_ros "${typesupport}" planning c10b util)
  add_dependencies(trial_ros planner_node fusion_node control_node)
  add_executable(preview_timing EXCLUDE_FROM_ALL 10_planning/tools/preview_timing.cpp)
  ament_target_dependencies(preview_timing rclcpp std_msgs geometry_msgs)
  target_link_libraries(preview_timing "${typesupport}")
  target_compile_options(preview_timing PRIVATE -Wall -Wextra -Wpedantic -O0)
  add_executable(odometry_log EXCLUDE_FROM_ALL 07_location/tools/odometry_log.cpp)
  ament_target_dependencies(odometry_log rclcpp std_msgs geometry_msgs nav_msgs)
  target_link_libraries(odometry_log "${typesupport}")
  target_compile_options(odometry_log PRIVATE -Wall -Wextra -Wpedantic -O0)
  if(PATHSENTRY_X5)
    # Explicit hardware test only. CTest must remain independent of the cameras.
    add_executable(test_stereo_sync 06_deploy/tests/stereo_sync_x5.cpp)
    target_link_libraries(test_stereo_sync PRIVATE x5_core)
    # Opt-in only. The attended bench executable is never installed or run by CTest.
    add_executable(c10b_bench EXCLUDE_FROM_ALL 08_control/tests/c10b_bench.cpp)
    ament_target_dependencies(c10b_bench rclcpp std_msgs std_srvs geometry_msgs nav_msgs)
    target_link_libraries(c10b_bench "${typesupport}")
    target_compile_options(c10b_bench PRIVATE -Wall -Wextra -O0)
    add_executable(zero_silence EXCLUDE_FROM_ALL 08_control/tests/zero_silence.cpp)
    target_link_libraries(zero_silence PRIVATE c10b)
    add_executable(guard_stand EXCLUDE_FROM_ALL 08_control/tests/guard_stand.cpp)
    target_compile_options(guard_stand PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(guard_stand PRIVATE c10b)
    add_executable(feedback_off EXCLUDE_FROM_ALL 08_control/tests/feedback_off.cpp)
    target_link_libraries(feedback_off PRIVATE c10b)
    add_executable(bench_pty EXCLUDE_FROM_ALL 08_control/tests/bench_pty.cpp)
    ament_target_dependencies(bench_pty rclcpp std_msgs)
    target_compile_options(bench_pty PRIVATE -O0 -Wall -Wextra)
    target_link_libraries(bench_pty c10b util "${typesupport}")
    add_dependencies(bench_pty c10b_bench planner_node auto_node)
  endif()
  add_executable(test_trial_trace 08_control/tests/test_trial_trace.cpp)
  add_test(NAME trial_trace COMMAND test_trial_trace)
  add_executable(test_inspection_gate 08_control/tests/test_inspection_gate.cpp)
  add_test(NAME inspection_gate COMMAND test_inspection_gate)
  add_executable(test_serial_guard 08_control/tests/serial_guard.cpp 08_control/firmware/serial_guard.c)
  target_include_directories(test_serial_guard PRIVATE 08_control/firmware)
  target_compile_options(test_serial_guard PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(test_serial_guard PRIVATE c10b)
  add_test(NAME serial_guard COMMAND test_serial_guard)
  add_executable(test_c10b_transaction 08_control/tests/c10b_transaction.cpp)
  target_link_libraries(test_c10b_transaction PRIVATE c10b)
  add_test(NAME c10b_transaction COMMAND test_c10b_transaction)
  add_executable(guard_trial_pty 08_control/tests/guard_trial_pty.cpp)
  target_compile_options(guard_trial_pty PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(guard_trial_pty PRIVATE c10b util)
  add_test(NAME guard_trial_pty COMMAND guard_trial_pty)
  set_tests_properties(guard_trial_pty PROPERTIES TIMEOUT 75)
  add_executable(test_wheel_replay "${comm}/tests/wheel_replay.cpp")
  target_link_libraries(test_wheel_replay PRIVATE stereo_core)
  add_test(NAME wheel_replay COMMAND test_wheel_replay
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/reports/wheel_20261226.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/camera_to_base.yaml)
  add_executable(test_straight_replay "${comm}/tests/straight_replay.cpp")
  target_link_libraries(test_straight_replay PRIVATE planning)
  add_test(NAME straight_replay COMMAND test_straight_replay
    ${CMAKE_CURRENT_SOURCE_DIR}/08_control/reports/straight_20261226.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/08_control/reports/straight_status_20261226.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/camera_to_base.yaml)
  add_test(NAME segment_replay COMMAND test_straight_replay --series
    ${CMAKE_CURRENT_SOURCE_DIR}/08_control/reports/segments_20261226.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/08_control/reports/segments_20261226_status.csv)
  add_test(NAME push_replay COMMAND test_straight_replay --push
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/reports/push30_20261226.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/reports/push30_20261226_preview.csv)
  add_executable(test_preview_replay "${comm}/tests/preview_replay.cpp")
  target_link_libraries(test_preview_replay PRIVATE planning)
  add_test(NAME preview_replay COMMAND test_preview_replay
    ${CMAKE_CURRENT_SOURCE_DIR}/10_planning/reports/preview_timing_20261226.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/camera_to_base.yaml)
  add_executable(test_straight_window "${comm}/tests/straight_window.cpp")
  target_link_libraries(test_straight_window PRIVATE planning)
  add_test(NAME straight_window COMMAND test_straight_window
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/camera_to_base.yaml
    ${CMAKE_CURRENT_SOURCE_DIR}/10_planning/reports/straight_clouds_20261226.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/10_planning/reports/straight_timing_20261226.csv)
  add_test(NAME short_correction COMMAND test_preview_replay
    ${CMAKE_CURRENT_SOURCE_DIR}/10_planning/reports/straight_timing_20261226.csv
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/camera_to_base.yaml --line)
  add_executable(test_navigation "${comm}/tests/navigation.cpp")
  target_include_directories(test_navigation PRIVATE 11_visualization)
  target_link_libraries(test_navigation PRIVATE planning)
  add_test(NAME navigation COMMAND test_navigation
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/camera_to_base.yaml
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/gs130w.yaml)
  add_test(NAME stationary_replay COMMAND test_navigation
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/camera_to_base.yaml
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/calibration/gs130w.yaml
    ${CMAKE_CURRENT_SOURCE_DIR}/07_location/reports/stationary_20261226.csv)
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
  add_executable(test_stereo "${comm}/tests/stereo.cpp")
  target_include_directories(test_stereo PRIVATE "${comm}/include")
  target_compile_options(test_stereo PRIVATE -Wall -Wextra -Wpedantic -O0)
  ament_target_dependencies(test_stereo rclcpp ament_index_cpp nav_msgs tf2_msgs)
  target_link_libraries(test_stereo "${typesupport}" stereo_core)
  # Limit simultaneous template-heavy compilations on the 3 GB X5.
  add_dependencies(test_stereo test_pipeline planner_node visual_node fusion_node)
  add_test(NAME ros_stereo COMMAND test_stereo sim)
  add_test(NAME ros_preview COMMAND test_stereo preview)
  add_test(NAME ros_arc_preview COMMAND test_stereo arc_preview)
  add_test(NAME ros_return60 COMMAND test_stereo return60)
  add_test(NAME ros_wheel_conflict COMMAND test_stereo wheel_conflict)
  set_tests_properties(ros_stereo ros_preview ros_arc_preview ros_return60 ros_wheel_conflict PROPERTIES TIMEOUT 35
    ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=75;LD_LIBRARY_PATH=${CMAKE_BINARY_DIR}:$ENV{LD_LIBRARY_PATH}")
  foreach(mode IN ITEMS mock serial)
    add_test(NAME ros_${mode} COMMAND test_pipeline ${mode})
    set_tests_properties(ros_${mode} PROPERTIES TIMEOUT 35
      ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=74;LD_LIBRARY_PATH=${CMAKE_BINARY_DIR}:$ENV{LD_LIBRARY_PATH}")
  endforeach()
endif()

ament_package()
