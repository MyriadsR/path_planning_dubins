cmake_minimum_required(VERSION 3.10)   # 指定最低 CMake 版本

project(math_help VERSION 1.0)          # 定义项目名称和版本

# 设置可执行文件输出路径
set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)

# 添加头文件搜索路径
include_directories(${PROJECT_SOURCE_DIR}/include)

# 添加源文件
add_library(math_help STATIC ${PROJECT_SOURCE_DIR}/src/math_help.c)     

# 添加可执行文件
add_executable(test_math src/test.c)  # 创建一个可执行文件目标 test
# 链接库到可执行文件
target_link_libraries(test_math math_help)


