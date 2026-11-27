# Copyright 2026 全为具身科技有限公司 (OmniX Robotics)
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.10)
project(poinsot C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(POINSOT_SRC cpp/poinsot.c cpp/shape_ref.c cpp/pose_ik.c)

add_library(poinsot SHARED ${POINSOT_SRC})
add_library(poinsot_static STATIC ${POINSOT_SRC})
foreach(t poinsot poinsot_static)
  target_include_directories(${t} PUBLIC cpp)
  target_compile_definitions(${t} PRIVATE _DEFAULT_SOURCE _USE_MATH_DEFINES)
  if(NOT MSVC)
    target_compile_options(${t} PRIVATE -Wall -Wextra)
    target_link_libraries(${t} PUBLIC m)
  endif()
endforeach()
set_target_properties(poinsot_static PROPERTIES OUTPUT_NAME poinsot)

install(TARGETS poinsot poinsot_static LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(FILES cpp/poinsot.h cpp/shape_ref.h cpp/pose_ik.h DESTINATION include/poinsot)
