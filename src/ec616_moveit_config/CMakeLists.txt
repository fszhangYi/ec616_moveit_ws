cmake_minimum_required(VERSION 3.5)
project(ec616_moveit_config)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/plan_r5_demo.py
  scripts/compare_with_arm_planner.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
