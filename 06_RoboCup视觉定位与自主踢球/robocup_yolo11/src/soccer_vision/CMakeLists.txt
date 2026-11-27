cmake_minimum_required(VERSION 3.0.2)
project(soccer_vision)
find_package(catkin REQUIRED COMPONENTS rospy sensor_msgs std_msgs gazebo_msgs cv_bridge tf)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS scripts/collect_images.py scripts/annotate.py
  scripts/prepare_dataset.py scripts/record_video.py scripts/detect_ros.py
  scripts/collect_reference.py scripts/collect_live_reference.py scripts/check_dataset.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch worlds config models DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
