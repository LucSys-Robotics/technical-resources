cmake_minimum_required(VERSION 3.0.2)
project(auto_recharge_ros)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/auto_recharger.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES scripts/Charger_Position.json DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)
