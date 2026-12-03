cmake_minimum_required(VERSION 3.10)
project(orbbec_circle_detection)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找OpenCV
find_package(OpenCV REQUIRED)
if(OpenCV_FOUND)
    message(STATUS "OpenCV found: ${OpenCV_VERSION}")
    include_directories(${OpenCV_INCLUDE_DIRS})
else()
    message(FATAL_ERROR "OpenCV not found!")
endif()

# 查找Orbbec SDK
# 检查系统是否安装了Orbbec SDK
find_path(ORBBEC_INCLUDE_DIR libobsensor/ObSensor.hpp
    PATHS /usr/local/include
    REQUIRED
)

find_library(ORBBEC_LIBRARY OrbbecSDK
    PATHS /usr/local/lib
    REQUIRED
)

if(ORBBEC_INCLUDE_DIR AND ORBBEC_LIBRARY)
    message(STATUS "OrbbecSDK found: ${ORBBEC_LIBRARY}")
    include_directories(${ORBBEC_INCLUDE_DIR})
else()
    message(FATAL_ERROR "OrbbecSDK not found!")
endif()

# 包含头文件
include_directories(${PROJECT_SOURCE_DIR})

# 源文件
set(SOURCE_FILES
    main.cpp
    orbbec_initializer.cpp
    data_collector.cpp
    image_processor.cpp
    result_output.cpp
)

# 头文件
set(HEADER_FILES
    orbbec_initializer.h
    data_collector.h
    image_processor.h
    result_output.h
)

# 创建可执行文件
add_executable(orbbec_circle_detection ${SOURCE_FILES} ${HEADER_FILES})

# 链接库
target_link_libraries(orbbec_circle_detection 
    ${OpenCV_LIBS}
    ${ORBBEC_LIBRARY}
)

# 安装
install(TARGETS orbbec_circle_detection DESTINATION bin)
