cmake_minimum_required(VERSION 3.8)
project(bt_xml_loader)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)

add_executable(load_tree src/load_tree.cpp)
ament_target_dependencies(load_tree behaviortree_cpp)

install(TARGETS load_tree DESTINATION lib/${PROJECT_NAME})
ament_package()
