cmake_minimum_required(VERSION 3.16)
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    project(dubins_curve LANGUAGES C)
    include(../cmake/Project.cmake)
endif()
require_module(collision_checker collision_checker)

add_library(dubins_curve STATIC
    src/dubins_curve.c
    src/route.c)
target_include_directories(dubins_curve PUBLIC include)
target_link_libraries(dubins_curve PUBLIC collision_checker)
example(test_dubins src/test.c dubins_curve)
example(test_rrt_dubins src/test_rrt_dubins.c dubins_curve)
target_compile_definitions(test_rrt_dubins PRIVATE
    SAMPLE_RECORDS="${CMAKE_CURRENT_SOURCE_DIR}/../sample_planning/bin")
