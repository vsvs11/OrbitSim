#!/bin/sh
set -e
SCRIPT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
echo "[OrbitSim] Wiping old build artifacts and rebuilding from scratch..."
rm -rf "$SCRIPT_DIR/build"
cmake -S "$SCRIPT_DIR" -B "$SCRIPT_DIR/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$SCRIPT_DIR/build" -j"$(nproc 2>/dev/null || echo 4)"
echo "[OrbitSim] Build complete: $SCRIPT_DIR/build/orbitsim"
