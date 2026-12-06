cmake_minimum_required(VERSION 3.16)
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    project(collision_checker LANGUAGES C)
    include(../cmake/Project.cmake)
endif()
require_module(math_help math_help)

add_library(collision_checker STATIC
    src/safe_corridor.c
    src/obstacle_set.c
    src/chk_line_exp_collision.c
    src/chk_arc_poly_collision.c
    src/chk_dubins_collision.c
    src/chk_cross_collision.c
    src/gen_obs.c)
target_include_directories(collision_checker PUBLIC include)
target_link_libraries(collision_checker PUBLIC math_help)
example(test_chk src/test.c collision_checker)
example(test_cross src/test_cross.c collision_checker)
