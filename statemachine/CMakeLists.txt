cmake_minimum_required(VERSION 3.16)
project(unistackbot_statemachine VERSION 0.1.0 LANGUAGES CXX)

include(CMakePackageConfigHelpers)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(unistackbot_protocol REQUIRED)

# 状态机轴 (2026-10-10 重构归位, 同 protocol/bus 组织): NodeSafety 父类 (中立骨架,
# header-only) + UnitreeImSafety 子类 (MIT 语义) + 工厂。零 ROS 依赖, g++ 直编离线测
# (见 test/)。加新协议安全机 = node_safety_factory.cpp 注册表加一行。
add_library(${PROJECT_NAME}
  src/unitree_im_safety.cpp
  src/cia402_safety.cpp
  src/dm_safety.cpp
  src/board_safety.cpp
  src/board_chassis_safety.cpp
  src/node_safety_factory.cpp
)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  unistackbot_protocol::unistackbot_protocol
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
