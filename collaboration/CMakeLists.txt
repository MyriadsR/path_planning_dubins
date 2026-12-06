cmake_minimum_required(VERSION 3.16)
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    project(collaboration LANGUAGES C)
    include(../cmake/Project.cmake)
endif()
require_module(dubins_curve dubins_curve)
require_module(sample_planning rrt_planner)

add_library(collaboration STATIC
    src/elongation_strategy.c
    src/routes.c)
target_include_directories(collaboration PUBLIC include)
target_link_libraries(collaboration PUBLIC dubins_curve rrt_planner)
example(test_collaboration_dubins src/test_elongation.c collaboration)
example(test_xietong src/test_xietong.c collaboration)
example(test_rrt_elongation src/test_rrt_dubins_elongation.c collaboration)
example(main src/main.c collaboration)
configure_file(record/obs.txt obs.txt COPYONLY)
configure_file(bin/degree.csv degree.csv COPYONLY)
target_compile_definitions(test_rrt_elongation PRIVATE
    SAMPLE_OBSTACLES="${CMAKE_CURRENT_SOURCE_DIR}/../sample_planning/bin/obs.txt")
