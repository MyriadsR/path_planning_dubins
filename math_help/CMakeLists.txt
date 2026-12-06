cmake_minimum_required(VERSION 3.16)
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    project(math_help LANGUAGES C)
    include(../cmake/Project.cmake)
endif()

add_library(math_help STATIC
    src/math_help.c)
target_include_directories(math_help PUBLIC include)
if(UNIX)
    target_link_libraries(math_help PUBLIC m)
endif()
example(test_math src/test.c math_help)
