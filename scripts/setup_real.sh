#!/usr/bin/env bash
# User-local C++ build dependency for openarm-can 1.4.1; no CAN operations.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
SDK_ROOT="$PWD"
BUILD_ROOT="$SDK_ROOT/.build-deps"
CLI11_COMMIT=cbd58a3696887b34c70949aef21a71735a0c2ad5
mkdir -p "$BUILD_ROOT"
if [[ ! -d "$BUILD_ROOT/CLI11/.git" ]]; then
    git clone --depth 1 --branch v2.7.2 https://github.com/CLIUtils/CLI11.git "$BUILD_ROOT/CLI11"
fi
test "$(git -C "$BUILD_ROOT/CLI11" rev-parse HEAD)" = "$CLI11_COMMIT"
cmake -S "$BUILD_ROOT/CLI11" -B "$BUILD_ROOT/CLI11-build" \
    -DCLI11_BUILD_TESTS=OFF -DCLI11_BUILD_EXAMPLES=OFF -DCLI11_BUILD_DOCS=OFF \
    -DCMAKE_INSTALL_PREFIX="$BUILD_ROOT/install"
cmake --install "$BUILD_ROOT/CLI11-build"
export CMAKE_PREFIX_PATH="$BUILD_ROOT/install${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export UV_NO_PROGRESS=1
UV_BIN="${UV_BIN:-$HOME/.local/bin/uv}"
"$UV_BIN" sync --frozen --extra real
"$UV_BIN" run --frozen --extra real python -c \
    'import openarm_driver, openarm_can; print("Real backend dependencies import successfully; no hardware accessed.")'
