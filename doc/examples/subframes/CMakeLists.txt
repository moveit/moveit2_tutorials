find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(subframes_tutorial src/subframes_tutorial.cpp)
target_link_libraries(subframes_tutorial PUBLIC
  moveit_ros_planning::moveit_planning_scene_monitor
  moveit_ros_planning_interface::moveit_move_group_interface
  rclcpp::rclcpp
  tf2_eigen::tf2_eigen
  tf2_geometry_msgs::tf2_geometry_msgs
)

install(TARGETS subframes_tutorial
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
