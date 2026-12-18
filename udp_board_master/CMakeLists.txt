cmake_minimum_required(VERSION 3.16)
project(unistackbot_udp_board VERSION 0.1.0 LANGUAGES CXX)

include(CMakePackageConfigHelpers)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(unistackbot_common REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(unistackbot_protocol REQUIRED)
find_package(unistackbot_statemachine REQUIRED)
find_package(unistackbot_bus REQUIRED)
find_package(Threads REQUIRED)

# UDP 电控板主站 (纯总线骨架零 ROS; 2026-11-02 组合上收 bringup/BusSystem):
# UdpMaster = MasterBase 第三实现 (总线骨架/IO 工程); 协议内芯住 unistackbot_protocol
# (board_protocol 聚合帧族), 状态机住 unistackbot_statemachine (BoardSafety)。
add_library(${PROJECT_NAME} SHARED
  src/udp_master.cpp
  src/board_assembly.cpp
)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  unistackbot_common::unistackbot_common
  yaml-cpp
  unistackbot_protocol::unistackbot_protocol
  unistackbot_statemachine::unistackbot_statemachine
  unistackbot_bus::unistackbot_bus
  Threads::Threads
)

add_executable(fake_board_daemon src/fake_board_daemon.cpp)
target_compile_features(fake_board_daemon PUBLIC cxx_std_17)
target_link_libraries(fake_board_daemon unistackbot_protocol::unistackbot_protocol unistackbot_common::unistackbot_common Threads::Threads)
install(TARGETS fake_board_daemon DESTINATION lib/${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(FILES package.xml DESTINATION share/${PROJECT_NAME})

set(config_dir lib/cmake/${PROJECT_NAME})
configure_package_config_file(cmake/${PROJECT_NAME}Config.cmake.in
  ${PROJECT_NAME}Config.cmake INSTALL_DESTINATION ${config_dir})
write_basic_package_version_file(${PROJECT_NAME}ConfigVersion.cmake
  COMPATIBILITY SameMajorVersion)
install(EXPORT ${PROJECT_NAME}Targets NAMESPACE ${PROJECT_NAME}::
  DESTINATION ${config_dir})
install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake"
  DESTINATION ${config_dir})
