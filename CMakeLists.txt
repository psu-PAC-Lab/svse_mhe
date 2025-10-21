cmake_minimum_required(VERSION 3.8)
project(svse_mhe)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(zono_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# ZonoOpt dependency
add_subdirectory(extern/ZonoOpt)

# add executable
add_executable(svse_mhe
  src/svse_mhe_node.cpp
)

target_link_libraries(svse_mhe ZonoOpt Eigen3::Eigen)

target_include_directories(svse_mhe PUBLIC
  include/svse_mhe
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(svse_mhe
  rclcpp
  sensor_msgs
  control_msgs
  geometry_msgs
  zono_msgs
)

install(TARGETS svse_mhe
  DESTINATION lib/${PROJECT_NAME}
)

# install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# install config files
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
) 


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
