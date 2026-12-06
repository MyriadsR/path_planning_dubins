cmake_minimum_required(VERSION 3.16)
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    project(rrt_planner LANGUAGES C)
    include(../cmake/Project.cmake)
endif()
require_module(collision_checker collision_checker)

add_library(rrt_planner STATIC
    src/rrt_planner.c
    src/rrt_star_planner.c
    src/rrt_star_geo.c)
target_include_directories(rrt_planner PUBLIC include)
target_link_libraries(rrt_planner PUBLIC collision_checker)
example(test_rrt src/test.c rrt_planner)
