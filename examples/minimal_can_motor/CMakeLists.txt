cmake_minimum_required(VERSION 3.16)
project(minimal_can_motor LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(unistackbot_canfd CONFIG REQUIRED)

add_executable(minimal_can_motor main.cpp)
target_link_libraries(minimal_can_motor PRIVATE unistackbot_canfd::unistackbot_canfd)
