cmake_minimum_required(VERSION 3.5)
project(livox_multi_lidar_driver LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs)
find_package(Threads REQUIRED)

catkin_package(CATKIN_DEPENDS roscpp sensor_msgs)

add_subdirectory(third_party)

add_executable(${PROJECT_NAME}_node src/main.cpp src/config.cpp src/supervisor.cpp src/receiver.cpp src/packet.cpp)
target_include_directories(${PROJECT_NAME}_node PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}_node PRIVATE
  ${catkin_LIBRARIES}
  ${PROJECT_NAME}_livox_sdk2
  ${PROJECT_NAME}_yaml_cpp
  ${PROJECT_NAME}_jsoncpp
  Threads::Threads)
target_compile_options(${PROJECT_NAME}_node PRIVATE -Wall -Wextra)

install(TARGETS ${PROJECT_NAME}_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
