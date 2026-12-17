# 交叉编译工具链: ARMv7 hard-float (全志 T153 / ATK-DLT153S)
#
# 用法:
#   cmake -B build-arm -S . -DCMAKE_TOOLCHAIN_FILE=cmake/arm-linux-gnueabihf.cmake \
#         -DYOLO_NCNN_ROOT=... -DYOLO_MNN_ROOT=... -DYOLO_OPENCV_DIR=...
#
# 工具链路径优先级:
#   1. 命令行 -DARM_TOOLCHAIN_DIR=/path/to/bin
#   2. 环境变量 ARM_TOOLCHAIN_DIR=/path/to/bin
#   3. 默认 $HOME/ATK-DLT153S-SDK/out/toolchain/gcc-linaro-11.3.1-2022.06-x86_64_arm-linux-gnueabihf/bin
# 工具链来自正点原子 ATK-DLT153S 出厂 SDK（Buildroot 交叉工具链）。

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR arm)

if(NOT ARM_TOOLCHAIN_DIR)
    if(DEFINED ENV{ARM_TOOLCHAIN_DIR} AND NOT "$ENV{ARM_TOOLCHAIN_DIR}" STREQUAL "")
        set(ARM_TOOLCHAIN_DIR "$ENV{ARM_TOOLCHAIN_DIR}")
    elseif(DEFINED ENV{HOME})
        set(ARM_TOOLCHAIN_DIR "$ENV{HOME}/ATK-DLT153S-SDK/out/toolchain/gcc-linaro-11.3.1-2022.06-x86_64_arm-linux-gnueabihf/bin")
    else()
        set(ARM_TOOLCHAIN_DIR "")
    endif()
endif()

if(NOT ARM_TOOLCHAIN_DIR OR NOT EXISTS "${ARM_TOOLCHAIN_DIR}/arm-linux-gnueabihf-gcc")
    message(FATAL_ERROR
        "ARM cross toolchain not found.\n"
        "  Pass -DARM_TOOLCHAIN_DIR=/path/to/gcc-linaro-11.3.1-.../bin\n"
        "  or export ARM_TOOLCHAIN_DIR=...\n"
        "  current: '${ARM_TOOLCHAIN_DIR}'")
endif()

set(CMAKE_C_COMPILER   ${ARM_TOOLCHAIN_DIR}/arm-linux-gnueabihf-gcc)
set(CMAKE_CXX_COMPILER ${ARM_TOOLCHAIN_DIR}/arm-linux-gnueabihf-g++)
set(CMAKE_CXX_FLAGS_INIT "-O2 -march=armv7-a -mfloat-abi=hard -mfpu=neon")
set(CMAKE_C_FLAGS_INIT   "-O2 -march=armv7-a -mfloat-abi=hard -mfpu=neon")
