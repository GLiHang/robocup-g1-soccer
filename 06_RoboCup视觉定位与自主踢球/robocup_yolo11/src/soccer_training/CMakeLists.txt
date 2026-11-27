cmake_minimum_required(VERSION 3.0.2)
project(soccer_training)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/train.py scripts/validate.py scripts/predict.py
  scripts/export.py scripts/setup_environment.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
