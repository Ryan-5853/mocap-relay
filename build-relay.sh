#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

build_dir="${MOCAP_BUILD_DIR:-.build}"
cmake -S . -B "$build_dir" -DCMAKE_BUILD_TYPE=Release "$@"
cmake --build "$build_dir" --target mocap-relay --parallel "${MOCAP_BUILD_JOBS:-4}"
