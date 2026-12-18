cmake_minimum_required(VERSION 3.16)
project(unistackbot_bus VERSION 0.1.0 LANGUAGES CXX)

include(CMakePackageConfigHelpers)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(yaml-cpp REQUIRED)
find_package(unistackbot_common REQUIRED)
find_package(unistackbot_protocol REQUIRED)
find_package(unistackbot_statemachine REQUIRED)

# 总线主站轴 (2026-09-24 立轴): MasterBase 父类 (master.hpp 五要素最小集代码化,
# 纯交换零线程可见) + 工厂。交换类型自持 (BusCommand/BusState) —— 零 ROS 链:
# interface ← protocol ← statemachine ← bus。
# 子类: SerialMaster 随切片1步4 (串口泵骨架) 落地并在 master_factory.cpp 注册 "serial"。
add_library(${PROJECT_NAME}
  src/master_factory.cpp
  src/hardware_config.cpp
)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PRIVATE yaml-cpp)
target_link_libraries(${PROJECT_NAME} PUBLIC
  unistackbot_common::unistackbot_common
  unistackbot_protocol::unistackbot_protocol
  unistackbot_statemachine::unistackbot_statemachine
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

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
