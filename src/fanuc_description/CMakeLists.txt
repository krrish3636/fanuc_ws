cmake_minimum_required(VERSION 3.8)
project(fanuc_description)

find_package(ament_cmake REQUIRED)

# Copy these folders into install/fanuc_description/share/fanuc_description/
install(DIRECTORY urdf launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
