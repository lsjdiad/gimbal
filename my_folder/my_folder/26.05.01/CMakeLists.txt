cmake_minimum_required(VERSION 3.11)
project(show)

set(CMAKE_CXX_STANDARD 11)
add_executable(${PROJECT_NAME} Auto_aiming.cpp camera.cpp circle.cpp serial.cpp)

# OpenCV
find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

# 海康 MVS SDK（Jetson ARM）
include_directories(/opt/MVS/include)

# 直接链接 .so 文件（绝对路径）
target_link_libraries(${PROJECT_NAME}
    ${OpenCV_LIBS}
    /opt/MVS/lib/aarch64/libMvCameraControl.so   # 直接用 .so 文件
    pthread
    dl
    yaml-cpp
)

# 让可执行文件在运行时自动搜索海康库（避免设置 LD_LIBRARY_PATH）
set_target_properties(${PROJECT_NAME} PROPERTIES
    BUILD_RPATH "/opt/MVS/lib/aarch64"
    INSTALL_RPATH "/opt/MVS/lib/aarch64"
)