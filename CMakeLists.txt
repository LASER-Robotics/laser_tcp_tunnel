cmake_minimum_required(VERSION 3.5)
project(laser_tcp_tunnel)

# ── C++ standard ──────────────────────────────────────────────────────────────
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── Dependências ──────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp      REQUIRED)
find_package(nav_msgs    REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PkgConfig   REQUIRED)
pkg_check_modules(ZSTD REQUIRED libzstd)

# ── Includes / deps comuns ────────────────────────────────────────────────────
set(COMMON_INCLUDE_DIRS
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${ZSTD_INCLUDE_DIRS}
)
set(ROS_DEPS rclcpp nav_msgs sensor_msgs)

# ── tcp_bridge ────────────────────────────────────────────────────────────────
add_executable(tcp_bridge
  src/tcp_bridge.cpp
  src/tcp_bridge_main.cpp
)
target_include_directories(tcp_bridge PUBLIC ${COMMON_INCLUDE_DIRS})
ament_target_dependencies(tcp_bridge ${ROS_DEPS})
target_link_libraries(tcp_bridge ${ZSTD_LIBRARIES})

# ── tcp_receive ───────────────────────────────────────────────────────────────
add_executable(tcp_receive
  src/tcp_receive.cpp
  src/tcp_receive_main.cpp
)
target_include_directories(tcp_receive PUBLIC ${COMMON_INCLUDE_DIRS})
ament_target_dependencies(tcp_receive ${ROS_DEPS})
target_link_libraries(tcp_receive ${ZSTD_LIBRARIES})

# ── Instalação ────────────────────────────────────────────────────────────────
install(TARGETS tcp_bridge tcp_receive
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

install(CODE "
  set(_share_dir \"\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}\")
  file(MAKE_DIRECTORY \"\${_share_dir}\")

  file(REMOVE_RECURSE \"\${_share_dir}/config\")

  execute_process(COMMAND \${CMAKE_COMMAND} -E create_symlink
    \"${CMAKE_CURRENT_SOURCE_DIR}/config\"
    \"\${_share_dir}/config\")
")

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.py"
)

# ── Testes ────────────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
