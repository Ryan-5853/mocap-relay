#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

if [[ ! -d .vrpn-source ]]; then
    git -c advice.detachedHead=false clone --depth 1 --branch v07.36 \
        https://github.com/vrpn/vrpn.git .vrpn-source
fi
if [[ "$(git -C .vrpn-source rev-parse HEAD)" != 79deb000cc0b47ae49a80c92c78167c02d8a04d8 ]]; then
    echo "Expected the VRPN 07.36 release in .vrpn-source" >&2
    exit 1
fi
cmake -S .vrpn-source -B .vrpn-build -DCMAKE_BUILD_TYPE=Release \
    -DVRPN_BUILD_CLIENT_LIBRARY=ON -DVRPN_BUILD_SERVER_LIBRARY=OFF \
    -DVRPN_BUILD_CLIENTS=OFF -DVRPN_BUILD_SERVERS=OFF
cmake --build .vrpn-build --parallel 4 --target vrpn
g++ -std=c++17 -O2 -Wall -Wextra -I.vrpn-build -I.vrpn-source -I.vrpn-source/quat \
    vrpn_reader.cpp .vrpn-build/libvrpn.a .vrpn-build/quat/libquat.a -pthread -o .vrpn-build/vrpn-reader
mv -f .vrpn-build/vrpn-reader vrpn-reader
