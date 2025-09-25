cmake_minimum_required(VERSION 3.10)   # 指定最低 CMake 版本

project(collaboration VERSION 1.0)          # 定义项目名称和版本

# 设置可执行文件输出路径
set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)

# 添加头文件搜索路径
include_directories(${PROJECT_SOURCE_DIR}/include ../math_help/include ../collision_checker/include ../dubins_curve/include
                    ../sample_planning/include)

# 查找当前目录下的所有源文件
# 并将名称保存到 DIR_LIB_COLLI 变量
aux_source_directory(../collision_checker/src DIR_LIB_COLLI)
aux_source_directory(../sample_planning/src DIR_LIB_SAMP)

# 添加源文件
add_library(my_lib 
./src/elongation_strategy.c
../math_help/src/math_help.c
../dubins_curve/src/dubins_curve.c
../sample_planning/src/rrt_star_geo.c
../sample_planning/src/rrt_planner.c
${DIR_LIB_COLLI}
${DTR_LIB_SAMP})     

add_executable(test_collaboration_dubins src/test_elongation.c)  # 创建一个可执行文件目标 
add_executable(test_xietong src/test_xietong.c)  # 创建一个可执行文件目标 
add_executable(test_rrt_elongation src/test_rrt_dubins_elongation.c)  # 创建一个可执行文件目标 
add_executable(main src/main.c)  # 创建一个可执行文件目标 

# 链接库到可执行文件
target_link_libraries(test_collaboration_dubins my_lib)
target_link_libraries(test_xietong my_lib)
target_link_libraries(test_rrt_elongation my_lib)
target_link_libraries(main my_lib)



