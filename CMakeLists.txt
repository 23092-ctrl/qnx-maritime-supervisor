cmake_minimum_required(VERSION 3.16)
project(qnx_maritime_supervisor C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -O2)

include_directories(supervisor/include)
add_library(svcore STATIC supervisor/src/supervisor.c)
target_link_libraries(svcore m)

if(CMAKE_SYSTEM_NAME STREQUAL "QNX")
  # Real target: channels, pulses, timer, resource manager.
  add_executable(maritime-supervisor supervisor/src/main_qnx.c)
  target_link_libraries(maritime-supervisor svcore socket)
else()
  # Host build: same safety core with a POSIX loop, used for tests and the Linux baseline.
  add_executable(maritime-supervisor-posix supervisor/src/main_posix.c)
  target_link_libraries(maritime-supervisor-posix svcore)

  enable_testing()
  add_executable(test_supervisor tests/test_supervisor.c)
  target_link_libraries(test_supervisor svcore)
  add_test(NAME supervisor_core COMMAND test_supervisor)
endif()
