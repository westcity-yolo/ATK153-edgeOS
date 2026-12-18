#!/usr/bin/env bash
# 主机端编译传感器/继电器库 + sensor_test + relay_test（不需要 OpenCV / 交叉工具链）
set -euo pipefail
cd "$(dirname "$0")/.."

cmake -B build-sensor -S . -DEDGE_ENABLE_YOLO=OFF -DEDGE_BUILD_APP=OFF
cmake --build build-sensor -j"$(nproc)"
ls -la build-sensor/libsensor.a build-sensor/sensor_test build-sensor/relay_test
