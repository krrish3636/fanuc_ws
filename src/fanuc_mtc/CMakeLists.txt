cmake_minimum_required(VERSION 3.8)
project(fanuc_mtc)
 
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra)
endif()
 
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(tf2_eigen REQUIRED)
 
# One program: task_manager = services + status + the MTC pick-and-place task
add_executable(task_manager
  src/task_manager.cpp
  src/pick_place_task.cpp
  src/workcell.cpp)
target_include_directories(task_manager PRIVATE include)
ament_target_dependencies(task_manager
  rclcpp std_msgs std_srvs geometry_msgs moveit_msgs shape_msgs moveit_core
  moveit_ros_planning_interface moveit_task_constructor_core ament_index_cpp tf2_eigen)
target_link_libraries(task_manager yaml-cpp)
 
install(TARGETS task_manager DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
 
ament_package()
