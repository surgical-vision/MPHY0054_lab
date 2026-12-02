cmake_minimum_required(VERSION 3.5)
project(cw2q7)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  src/cw2q7.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME cw2q7
)

install(DIRECTORY launch config urdf bag
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)



ament_package()
