cmake_minimum_required(VERSION 3.8)
project(delta_juhdi)

if(POLICY CMP0009)
  cmake_policy(SET CMP0009 NEW)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes urdf rviz tools worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "log" EXCLUDE
)

install(
  PROGRAMS
    scripts/delta_demo.py
    scripts/delta_slider.py
    scripts/delta_gz_commander.py
    scripts/delta_slider_gz.py
    scripts/vacuum_gripper.py
    scripts/delta_pick_place.py
    scripts/delta_vision.py
    scripts/getpos_vision.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES
    scripts/delta_kinematics.py
    scripts/delta_gz_utils.py
    scripts/pick_place_logic.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
