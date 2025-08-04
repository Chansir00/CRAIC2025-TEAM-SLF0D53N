# 设置CMake的最低版本要求
cmake_minimum_required(VERSION 3.5)

# 包含交叉编译工具链（放在项目定义前）
include(cross.cmake)

# 定义项目名称和版本，并指定使用C和C++语言
project(smartcar_demo
    VERSION 0.1.0
    LANGUAGES C CXX
    DESCRIPTION "Smart Car Demo Project"
)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 查找线程库
find_package(Threads REQUIRED)

# 全局编译选项
add_compile_options(
    "$<$<COMPILE_LANGUAGE:CXX>:-Wall;-O3;-pthread>"
    "$<$<COMPILE_LANGUAGE:C>:-Wall;-O3>"
)

# 设置OpenCV的安装路径
set(OpenCV_DIR "/home/wxn/Desktop/opencv-4.10.0/install/lib/cmake/opencv4")

# 查找OpenCV库
find_package(OpenCV REQUIRED)
message(STATUS "OpenCV Include Directories: ${OpenCV_INCLUDE_DIRS}")

# 创建公共库目标
add_library(common_lib STATIC)
target_include_directories(common_lib 
    PUBLIC 
        lib
        ${OpenCV_INCLUDE_DIRS}
)
# set(CMAKE_PREFIX_PATH "/home/wxn/Desktop/opencv-4.10.0/build") 

# # 查找OpenCV库，确保安装了所需的依赖
# find_package(OpenCV REQUIRED)

# # 包含OpenCV的头文件路径
# include_directories(${OpenCV_INCLUDE_DIRS})
# message(STATUS "OpenCV_INCLUDE_DIRS: ${OpenCV_INCLUDE_DIRS}")
# message(STATUS "OpenCV_LIBS: ${OpenCV_LIBS}")

# 收集源文件
file(GLOB_RECURSE COMMON_SOURCES "src/*.cpp" "src/*.c")
target_sources(common_lib PRIVATE ${COMMON_SOURCES})

# 添加所有子目录
set(SUBDIRS
    main
    demo1
    framebuffer_demo
    opencv_demo1
    opencv_demo2
    opencv_demo3
    encoder_demo
    jy62_demo
    key_demo
    wonderEcho_demo
    udp_receive
    image_test
)

foreach(subdir ${SUBDIRS})
    add_subdirectory(${subdir})
endforeach()