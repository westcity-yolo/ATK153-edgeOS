#!/usr/bin/env bash
# ARM 交叉编译 ATK153-edgeOS（T153 / ATK-DLT153S）
#
# 用法:
#   ./scripts/build_arm.sh                # 默认依赖目录 $HOME/project
#   DEPS_ROOT=/opt/edge_deps ./scripts/build_arm.sh
#   ARM_TOOLCHAIN_DIR=/path/to/bin ./scripts/build_arm.sh
#
# 依赖目录布局（DEPS_ROOT 下）:
#   ncnn/                              包含 src/net.h 与 build-arm/src/libncnn.a（或 build/src）
#   MNN/                               包含 include/MNN 与 build-arm/libMNN.a（或 build/）
#   opencv_build/opencv-4.7.0/build/   包含 OpenCVConfig.cmake

set -euo pipefail
cd "$(dirname "$0")/.."

ROOT_DIR="$PWD"
DEPS_ROOT="${DEPS_ROOT:-$HOME/project}"
BUILD_DIR="${BUILD_DIR:-build-arm}"

: "${ARM_TOOLCHAIN_DIR:=$HOME/ATK-DLT153S-SDK/out/toolchain/gcc-linaro-11.3.1-2022.06-x86_64_arm-linux-gnueabihf/bin}"
export ARM_TOOLCHAIN_DIR

echo "[ATK153-edgeOS] toolchain : $ARM_TOOLCHAIN_DIR"
echo "[ATK153-edgeOS] deps root : $DEPS_ROOT"
echo "[ATK153-edgeOS] build dir : $ROOT_DIR/$BUILD_DIR"

cmake -B "$BUILD_DIR" -S "$ROOT_DIR" \
    -DCMAKE_TOOLCHAIN_FILE="$ROOT_DIR/cmake/arm-linux-gnueabihf.cmake" \
    -DYOLO_NCNN_ROOT="$DEPS_ROOT/ncnn" \
    -DYOLO_MNN_ROOT="$DEPS_ROOT/MNN" \
    -DYOLO_OPENCV_DIR="$DEPS_ROOT/opencv_build/opencv-4.7.0/build"

cmake --build "$BUILD_DIR" -j"$(nproc)"
echo
echo "[ATK153-edgeOS] done. outputs:"
ls -la "$BUILD_DIR"/libdevice.a "$BUILD_DIR"/libyolo.a \
       "$BUILD_DIR"/edge_app "$BUILD_DIR"/yolo_test "$BUILD_DIR"/device_test \
       "$BUILD_DIR"/relay_test 2>/dev/null || true
