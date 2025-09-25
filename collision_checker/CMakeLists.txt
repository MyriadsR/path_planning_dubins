cmake_minimum_required(VERSION 3.10)   # 指定最低 CMake 版本

project(collision_checker VERSION 1.0)          # 定义项目名称和版本

# 设置可执行文件输出路径
set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)

# 添加头文件搜索路径
include_directories(${PROJECT_SOURCE_DIR}/include  ../math_help/include ../dubins_curve/include)

# 添加源文件
add_library(chk_line_exp_collision STATIC ${PROJECT_SOURCE_DIR}/src/chk_line_exp_collision.c 
                                        ../math_help/src/math_help.c)   
                                        
# 添加源文件
add_library(chk_arc_poly_collision STATIC ${PROJECT_SOURCE_DIR}/src/chk_arc_poly_collision.c 
                                        ../math_help/src/math_help.c)

# 添加源文件
add_library(chk_dubins_collision STATIC ${PROJECT_SOURCE_DIR}/src/chk_dubins_collision.c 
                                        ../math_help/src/math_help.c
                                        ../dubins_curve/src/dubins_curve.c)

add_library(chk_cross_collision STATIC ${PROJECT_SOURCE_DIR}/src/chk_cross_collision.c 
                                        ../math_help/src/math_help.c
                                        ../dubins_curve/src/dubins_curve.c)

add_library(gen_obs STATIC ${PROJECT_SOURCE_DIR}/src/gen_obs.c)
                                        
# 添加可执行文件
add_executable(test_chk src/test.c)  # 创建一个可执行文件目标 test
add_executable(test_cross src/test_cross.c)  # 创建一个可执行文件目标 test

# 链接库到可执行文件
target_link_libraries(test_chk chk_line_exp_collision
                                chk_arc_poly_collision
                                chk_dubins_collision
                                gen_obs)

target_link_libraries(test_cross chk_line_exp_collision
                                chk_arc_poly_collision
                                chk_dubins_collision
                                chk_cross_collision)