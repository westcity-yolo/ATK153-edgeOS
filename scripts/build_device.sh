#!/usr/bin/env bash
# 主机端编译传感器/继电器库 + device_test + relay_test（不需要 OpenCV / 交叉工具链）
set -euo pipefail
cd "$(dirname "$0")/.."

cmake -B build-device -S . -DEDGE_ENABLE_YOLO=OFF -DEDGE_BUILD_APP=OFF
cmake --build build-device -j"$(nproc)"
ls -la build-device/libdevice.a build-device/device_test build-device/relay_test
