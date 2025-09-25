cmake_minimum_required(VERSION 3.10)   # 指定最低 CMake 版本

project(dubins_curve VERSION 1.0)          # 定义项目名称和版本

# 设置可执行文件输出路径
set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)

# 添加头文件搜索路径
include_directories(${PROJECT_SOURCE_DIR}/include ../math_help/include ../collision_checker/include)

# 查找当前目录下的所有源文件
# 并将名称保存到 DIR_LIB_COLLI 变量
aux_source_directory(../collision_checker/src DIR_LIB_COLLI)

# 添加源文件
add_library(my_lib 
../math_help/src/math_help.c
${PROJECT_SOURCE_DIR}/src/dubins_curve.c
${DIR_LIB_COLLI})     

add_executable(test_dubins src/test.c)  # 创建一个可执行文件目标 test
add_executable(test_rrt_dubins src/test_rrt_dubins.c)  

# 链接库到可执行文件
target_link_libraries(test_dubins my_lib)
target_link_libraries(test_rrt_dubins my_lib)


