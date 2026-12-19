cmake_minimum_required(VERSION 3.8)
project(d455f_aruco_tracker)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Marker.msg"
  "msg/MarkerArray.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

install(PROGRAMS tracker_node.py DESTINATION lib/${PROJECT_NAME} RENAME tracker_node)
find_package(gz-transport12 QUIET)
find_package(gz-msgs9 QUIET)
if(gz-transport12_FOUND AND gz-msgs9_FOUND)
  find_package(rclcpp REQUIRED)
  add_executable(mirror_node mirror_node.cpp)
  target_compile_features(mirror_node PRIVATE cxx_std_17)
  ament_target_dependencies(mirror_node rclcpp std_msgs)
  rosidl_get_typesupport_target(tracker_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
  target_link_libraries(mirror_node ${tracker_typesupport} gz-transport12::gz-transport12 gz-msgs9::gz-msgs9)
  install(TARGETS mirror_node DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY launch worlds DESTINATION share/${PROJECT_NAME})
else()
  message(STATUS "Gazebo Garden development libraries unavailable; building the camera tracker only")
endif()
get_filename_component(tracker_root "../.." ABSOLUTE)
install(FILES
  "${tracker_root}/d455f_aruco_swarm.py"
  "${tracker_root}/d455f_aruco_localization.py"
  "${tracker_root}/drone_pose_ros.py"
  "${tracker_root}/drone_pose_reports.py"
  "${tracker_root}/kalman_compare.py"
  "${tracker_root}/swarm_world.py"
  "${tracker_root}/realsense_aruco_json.py"
  "${tracker_root}/realsense_box_json.py"
  "${tracker_root}/realsense_gravity_alignment.py"
  "${tracker_root}/latency_metrics.py"
  "${tracker_root}/preview_stream.py"
  "${tracker_root}/network_source.py"
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
