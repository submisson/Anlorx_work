#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
bin=$(mktemp)
trap 'rm -f "$bin"' EXIT
"${CXX:-g++}" -std=c++17 -Wall -Wextra -Wno-deprecated-declarations -I src -I 3rdparty tests/test_multi_lidar_output.cpp -o "$bin"
"$bin" config/MID360_multi_output.json config/MID360_multi_config.json
