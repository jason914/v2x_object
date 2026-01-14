cmake_minimum_required(VERSION 3.8)
project(v2x_object)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(autoware_perception_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
add_executable(v2x_object src/v2x_object.cpp)
ament_target_dependencies(v2x_object
  rclcpp
  geometry_msgs
  autoware_perception_msgs
  nlohmann_json
)
target_include_directories(v2x_object PUBLIC
$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
$<INSTALL_INTERFACE:include>)

target_compile_features(v2x_object PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
install(TARGETS v2x_object
  DESTINATION lib/${PROJECT_NAME})
  
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()
ament_package()
