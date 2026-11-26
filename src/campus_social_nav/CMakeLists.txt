cmake_minimum_required(VERSION 3.0.2)
project(campus_social_nav)

find_package(catkin REQUIRED COMPONENTS
  rospy
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  tf2_ros
  actionlib
  move_base_msgs
)

catkin_python_setup()

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  scripts/campus_crowd_sim_node.py
  scripts/rgbd_human_detector_node.py
  scripts/human_tracker_node.py
  scripts/intent_predictor_node.py
  scripts/social_velocity_regulator.py
  scripts/bt_task_manager.py
  scripts/metrics_evaluator_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
