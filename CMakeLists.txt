cmake_minimum_required(VERSION 3.16)
project(ATK153-edgeOS CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ---------------------------------------------------------------------------
# 顶层开关
#   EDGE_ENABLE_YOLO   : 视觉检测库 libyolo.a（ncnn / mnn / dnn 三后端）
#   EDGE_ENABLE_DEVICE : RS485 传感器 / 继电器库 libdevice.a（无外部依赖）
#   EDGE_BUILD_TESTS   : 测试程序 yolo_test / device_test / relay_test
#   EDGE_BUILD_APP     : 业务入口 edge_app（需两个库都启用）
# ---------------------------------------------------------------------------
option(EDGE_ENABLE_YOLO   "Build YOLO detection library (libyolo.a)" ON)
option(EDGE_ENABLE_DEVICE "Build RS485 device & relay library (libdevice.a)" ON)
option(EDGE_BUILD_TESTS   "Build test programs (yolo_test / device_test / relay_test)" ON)
option(EDGE_BUILD_APP     "Build main application (edge_app)" ON)

# ===========================================================================
# 模块 1: RS485 传感器 / 继电器库 libdevice.a
#   依赖: 无第三方库（POSIX termios / Windows COM）
# ===========================================================================
if(EDGE_ENABLE_DEVICE)
    add_library(device STATIC
        src/serial_port.cpp
        src/modbus_rtu.cpp
        src/device_ws.cpp
        src/device_gz.cpp
        src/device_soil.cpp
        src/relay_module.cpp
    )
    target_include_directories(device
        PUBLIC  ${CMAKE_CURRENT_SOURCE_DIR}/include
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
    if(NOT WIN32)
        find_package(Threads REQUIRED)
        target_link_libraries(device PUBLIC Threads::Threads)
    endif()
endif()

# ===========================================================================
# 模块 2: YOLO 检测库 libyolo.a
#   公共依赖 OpenCV (core / imgproc / imgcodecs)，dnn 后端额外用 opencv_dnn
# ===========================================================================
if(EDGE_ENABLE_YOLO)
    option(YOLO_ENABLE_NCNN "Build ncnn backend" ON)
    option(YOLO_ENABLE_MNN  "Build mnn backend"  ON)
    option(YOLO_ENABLE_DNN  "Build dnn backend (OpenCV DNN)" ON)

    set(YOLO_NCNN_ROOT  "" CACHE PATH "ncnn root: contains src/net.h and build/src/libncnn.a")
    set(YOLO_MNN_ROOT   "" CACHE PATH "MNN root: contains include/MNN and build/libMNN.a")
    set(YOLO_OPENCV_DIR "" CACHE PATH "OpenCV build dir that contains OpenCVConfig.cmake")

    if(YOLO_OPENCV_DIR)
        set(OpenCV_DIR ${YOLO_OPENCV_DIR})
    endif()
    if(YOLO_ENABLE_DNN)
        find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs dnn)
    else()
        find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
    endif()
    message(STATUS "ATK153-edgeOS: OpenCV ${OpenCV_VERSION} at ${OpenCV_DIR}")

    add_library(yolo STATIC
        src/yolo.cpp
        src/yolo_ops.cpp
        src/yolo_draw.cpp
    )
    target_include_directories(yolo
        PUBLIC  ${CMAKE_CURRENT_SOURCE_DIR}/include
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
    target_link_libraries(yolo PUBLIC ${OpenCV_LIBS})

    # ---- ncnn 后端 ----
    if(YOLO_ENABLE_NCNN)
        if(NOT YOLO_NCNN_ROOT)
            message(FATAL_ERROR "Set -DYOLO_NCNN_ROOT=/path/to/ncnn (or -DYOLO_ENABLE_NCNN=OFF)")
        endif()
        target_compile_definitions(yolo PRIVATE YOLO_ENABLE_NCNN)
        target_include_directories(yolo PRIVATE
            ${YOLO_NCNN_ROOT}/src
            ${YOLO_NCNN_ROOT}/build/src
            ${YOLO_NCNN_ROOT}/build-arm/src
        )
        find_library(NCNN_LIB NAMES ncnn
            PATHS ${YOLO_NCNN_ROOT}/build/src ${YOLO_NCNN_ROOT}/build/lib
                  ${YOLO_NCNN_ROOT}/lib ${YOLO_NCNN_ROOT}/build-arm/src
            NO_DEFAULT_PATH)
        if(NOT NCNN_LIB)
            message(FATAL_ERROR "libncnn.a not found under ${YOLO_NCNN_ROOT}")
        endif()
        target_sources(yolo PRIVATE src/yolo_ncnn.cpp)
        target_link_libraries(yolo PUBLIC ${NCNN_LIB} pthread)
        find_package(OpenMP)
        if(OpenMP_CXX_FOUND)
            target_link_libraries(yolo PUBLIC OpenMP::OpenMP_CXX)
        endif()
    endif()

    # ---- mnn 后端 ----
    if(YOLO_ENABLE_MNN)
        if(NOT YOLO_MNN_ROOT)
            message(FATAL_ERROR "Set -DYOLO_MNN_ROOT=/path/to/MNN (or -DYOLO_ENABLE_MNN=OFF)")
        endif()
        target_compile_definitions(yolo PRIVATE YOLO_ENABLE_MNN)
        target_include_directories(yolo PRIVATE ${YOLO_MNN_ROOT}/include)
        find_library(MNN_LIB NAMES MNN
            PATHS ${YOLO_MNN_ROOT}/build ${YOLO_MNN_ROOT}/build-arm
                  ${YOLO_MNN_ROOT}/lib ${YOLO_MNN_ROOT}/build/lib
            NO_DEFAULT_PATH)
        if(NOT MNN_LIB)
            message(FATAL_ERROR "libMNN.a not found under ${YOLO_MNN_ROOT}")
        endif()
        target_sources(yolo PRIVATE src/yolo_mnn.cpp)
        target_link_libraries(yolo PUBLIC ${MNN_LIB} dl pthread)
    endif()

    # ---- dnn 后端（OpenCV DNN） ----
    if(YOLO_ENABLE_DNN)
        target_compile_definitions(yolo PRIVATE YOLO_ENABLE_DNN)
        target_sources(yolo PRIVATE src/yolo_dnn.cpp)
    endif()
endif()

# ===========================================================================
# 业务入口: edge_app（main.cpp）
# ===========================================================================
if(EDGE_BUILD_APP AND EDGE_ENABLE_YOLO AND EDGE_ENABLE_DEVICE)
    add_executable(edge_app main.cpp)
    target_link_libraries(edge_app PRIVATE device yolo)
endif()

# ===========================================================================
# 测试程序: test/
#   yolo_test   - YOLOv8n / YOLO11n / YOLO26n × ncnn / mnn / dnn 全矩阵测试
#   device_test - 三路 RS485 传感器测试（原 device_demo）
#   relay_test  - Modbus 继电器模块测试（8 路继电器 + 8 路光耦，前 4 路可用）
# ===========================================================================
if(EDGE_BUILD_TESTS)
    if(EDGE_ENABLE_YOLO)
        add_executable(yolo_test test/yolo_test.cpp)
        target_link_libraries(yolo_test PRIVATE yolo)
    endif()
    if(EDGE_ENABLE_DEVICE)
        add_executable(device_test test/device_test.cpp)
        target_link_libraries(device_test PRIVATE device)
        add_executable(relay_test test/relay_test.cpp)
        target_link_libraries(relay_test PRIVATE device)
    endif()
endif()
