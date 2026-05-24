cmake_minimum_required(VERSION 3.0.2)
project(lss_autonomy)

find_package(catkin REQUIRED COMPONENTS
  rospy
  geometry_msgs
  nav_msgs
  std_msgs
  visualization_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  # --- Node real robot ---
  scripts/mission_control.py
  scripts/obstacle_avoidance.py
  scripts/waypoint_loader.py
  # --- Node simulasi USV ---
  scripts/path_planning.py
  scripts/rviz_visualizer.py
  scripts/usv_dynamics.py
  scripts/lmpc_controller.py
  scripts/ilos_pid_controller.py
  scripts/usv_sim_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
