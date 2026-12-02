add_executable(planning_scene_tutorial
    src/planning_scene_tutorial.cpp)
target_include_directories(planning_scene_tutorial
    PUBLIC include)
target_link_libraries(planning_scene_tutorial PUBLIC rclcpp::rclcpp moveit_ros_planning::moveit_robot_model_loader)

install(TARGETS planning_scene_tutorial
    DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ros_testing REQUIRED)
  add_ros_test(test/planning_scene_tutorial.test.py TIMEOUT 120)
endif()
