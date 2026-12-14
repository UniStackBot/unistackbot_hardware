cmake_minimum_required(VERSION 3.16)
project(unistackbot_protocol VERSION 0.1.0 LANGUAGES CXX)

include(CMakePackageConfigHelpers)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 纯协议库 (2026-09-24 开包+切片1落地): 协议内芯(一芯三面)+中立机(粗态)+工厂注册表。
# 零 ROS 依赖——核心文件纯 std, g++ 直编离线测 (同 ulog/algorithm 先例, 见 test/)。
# 总线骨架 (unistackbot_hardware) 消费本包; 依赖单向 protocol←hardware。
# 加新协议 = src/protocol_factory.cpp 注册表加一行 (设计 §2.1)。
add_library(${PROJECT_NAME}
  src/unitree_im_core.cpp
  src/dm_motor_core.cpp
  src/protocol_factory.cpp
  src/board_protocol.cpp
  src/fake_board.cpp
)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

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
