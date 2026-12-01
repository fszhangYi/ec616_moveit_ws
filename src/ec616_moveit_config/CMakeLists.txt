cmake_minimum_required(VERSION 3.5)
project(ec616_moveit_config)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/plan_r5_demo.py
  scripts/compare_with_arm_planner.py
  scripts/sync_from_planner.py
  scripts/ec616_joint_state_bridge.py
  scripts/ec616_fake_traj_controller.py
  scripts/ec616_path_latch.py
  scripts/run_plan_r5_demo.sh
  scripts/run_compare_with_arm_planner.sh
  scripts/run_sync_from_planner.sh
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
