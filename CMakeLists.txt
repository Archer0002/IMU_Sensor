#指定CMake最低版本
cmake_minimum_required (VERSION 3.8)

#指定项目名称
project("Imu_Sensor")

#指定c++标准
set(CMAKE_CXX_STANDARD 11)

#指定头文件路径
set(CMAKE_INCLUDE_CURRENT_DIR ON)
include_directories(INCLUDE_DIRS "Include")

#搜索源文件
set(SRC
    "Src/DeviceModel.cpp"
    "Src/TcpService.cpp"
    "Src/UdpService.cpp"
    "Src/Linear_Mapping.cpp"
)

# 添加可执行文件
add_executable (${PROJECT_NAME} IMU_Sensor.cpp ${SRC})

# 链接Winsock库
target_link_libraries(Imu_Sensor ws2_32)
