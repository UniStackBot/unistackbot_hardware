cmake_minimum_required(VERSION 3.16)
project(unistackbot_serial VERSION 0.1.0 LANGUAGES CXX)

include(CMakePackageConfigHelpers)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(unistackbot_common REQUIRED)
find_package(unistackbot_protocol REQUIRED)
find_package(unistackbot_statemachine REQUIRED)
find_package(unistackbot_bus REQUIRED)
find_package(Threads REQUIRED)

# 串口总线骨架 (2026-09-24 切片1步3-4): 五件套 IO 层 + SerialMaster (MasterBase 实现)。
add_library(${PROJECT_NAME}
  src/framer.cpp
  src/termios_transport.cpp
  src/serial_master.cpp
)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  unistackbot_common::unistackbot_common
  unistackbot_protocol::unistackbot_protocol
  unistackbot_statemachine::unistackbot_statemachine
  unistackbot_bus::unistackbot_bus
  Threads::Threads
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
