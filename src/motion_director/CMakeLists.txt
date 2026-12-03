cmake_minimum_required(VERSION 3.0.2)
project(motion_director)

find_package(catkin REQUIRED COMPONENTS rospy std_msgs message_generation)

# Módulos Python sin ROS (src/motion_director/*.py)
catkin_python_setup()

add_message_files(FILES HandState.msg)
generate_messages(DEPENDENCIES std_msgs)

catkin_package(CATKIN_DEPENDS rospy std_msgs message_runtime)

catkin_install_python(PROGRAMS
  scripts/teleop_node.py
  scripts/robot_interface.py
  scripts/experiment_logger.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
