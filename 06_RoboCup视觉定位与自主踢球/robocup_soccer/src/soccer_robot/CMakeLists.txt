cmake_minimum_required(VERSION 3.0.2)
project(soccer_robot)
find_package(catkin REQUIRED COMPONENTS rospy geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs gazebo_msgs tf cv_bridge visualization_msgs message_filters)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS scripts/truth_adapter.py scripts/scene_setup.py
  scripts/leg_odometry.py scripts/visual_localizer.py scripts/pose_ekf.py
  scripts/ball_kicker.py scripts/referee.py scripts/record_match.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
