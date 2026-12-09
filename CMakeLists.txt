cmake_minimum_required(VERSION 3.14)
project(surgical_arm_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(arm src/kinematics.cpp src/alignment.cpp)
target_include_directories(arm PUBLIC include)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(arm PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(align_demo apps/align_demo.cpp)
target_link_libraries(align_demo PRIVATE arm)

add_executable(error_budget apps/error_budget.cpp)
target_link_libraries(error_budget PRIVATE arm)

enable_testing()
add_executable(arm_tests tests/test_arm.cpp)
target_link_libraries(arm_tests PRIVATE arm)
add_test(NAME arm_tests COMMAND arm_tests)
