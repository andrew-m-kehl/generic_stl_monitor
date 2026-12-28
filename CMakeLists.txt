cmake_minimum_required(VERSION 3.8)
project(stl_monitor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ROS2 dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(turtlesim REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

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

# --- STL Monitoring & Adapter Nodes ---
add_executable(generic_stl_monitor src/generic_stl_monitor.cpp)
ament_target_dependencies(generic_stl_monitor rclcpp std_msgs)

add_executable(event_listener src/event_listener.cpp)
ament_target_dependencies(event_listener rclcpp std_msgs)

add_executable(turtlesim_adapter src/turtlesim_adapter.cpp)
ament_target_dependencies(turtlesim_adapter rclcpp std_msgs turtlesim geometry_msgs)

add_executable(odom_adapter src/odom_adapter.cpp)
ament_target_dependencies(odom_adapter rclcpp std_msgs nav_msgs geometry_msgs)

add_executable(safety_supervisor src/safety_supervisor.cpp)
ament_target_dependencies(safety_supervisor rclcpp std_msgs turtlesim)

# Link the external STLRom Engine (defaults to ros2_ws/deps/STLRom)
set(STLROM_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../deps/STLRom"
    CACHE PATH "Path to the cloned STLRom repository")
get_filename_component(STLROM_ABS_DIR "${STLROM_DIR}" ABSOLUTE)

if(NOT EXISTS "${STLROM_ABS_DIR}/build/libstlromlib.so")
  message(FATAL_ERROR
    "Could not find '${STLROM_ABS_DIR}/build/libstlromlib.so'.\n"
    "Clone and build STLRom first, or pass an absolute path:\n"
    "  colcon build --symlink-install --cmake-args -DSTLROM_DIR=/full/path/to/STLRom")
endif()

# target_include_directories(generic_stl_monitor SYSTEM PUBLIC
#   "${STLROM_ABS_DIR}/include"
#   "${STLROM_ABS_DIR}/src"
#   "${STLROM_ABS_DIR}/build"
# )

target_compile_options(generic_stl_monitor PRIVATE
  "-iquote${STLROM_ABS_DIR}/include"
  "-iquote${STLROM_ABS_DIR}/src"
  -Wno-unknown-pragmas
  -Wno-reorder
  -Wno-unused-parameter
  -Wno-sign-compare
  -Wno-unused-variable
)

target_link_directories(generic_stl_monitor PUBLIC
  "${STLROM_ABS_DIR}/build"
)

target_link_libraries(generic_stl_monitor stlromlib)
set_target_properties(generic_stl_monitor PROPERTIES
  INSTALL_RPATH "${STLROM_ABS_DIR}/build"
)

# --- Driver Nodes ---
add_executable(odom_driver src/odom_driver.cpp)
ament_target_dependencies(odom_driver rclcpp geometry_msgs turtlesim)

add_executable(manual_driver src/manual_driver.cpp)
ament_target_dependencies(manual_driver rclcpp geometry_msgs)

add_executable(robustness_driver src/robustness_driver.cpp)
ament_target_dependencies(robustness_driver rclcpp geometry_msgs std_msgs turtlesim)

# --- Install C++ Executables ---
install(TARGETS
  generic_stl_monitor
  event_listener
  turtlesim_adapter
  odom_adapter
  safety_supervisor
  odom_driver
  manual_driver
  robustness_driver
  DESTINATION lib/${PROJECT_NAME}
)

# --- Install Python Package & Plotter Executable ---
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  ${PROJECT_NAME}/stl_plotter.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME stl_plotter
)

# --- Install Config, Launch, and Waypoint Directories ---
install(DIRECTORY
  formulas
  launch
  waypoints
  DESTINATION share/${PROJECT_NAME}
)

ament_package()