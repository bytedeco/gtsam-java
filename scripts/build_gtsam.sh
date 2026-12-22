#!/bin/sh
# ★ Build the GTSAM native library ★
#
# The library is built with CMake, out of the pristine source tree, and
# the result is staged where the JavaCPP JNI shim can link against it.
#
# The JavaCPP Parser needs a *patched* copy of the headers, and the
# patches rewrite the headers in place, so the library must not be
# built from a patched tree -- that would change the ABI of the
# library the shim links against.  The parse tree is therefore
# prepared separately, by scripts/prepare_parse_tree.sh.
#
# Usage: scripts/build_gtsam.sh [gtsam-home] [boost-home] [eigen-home]
set -e

GTSAM_HOME="${1:-${HOME}/Documents/javacpp-mini-torch/build/deps-src/gtsam-4.2.0}"
BOOST_HOME="${2:-${HOME}/Documents/javacpp-mini-torch/build/deps-src/boost-1.92.0-linux}"
EIGEN_HOME="${3:-${HOME}/Documents/javacpp-mini-torch/build/deps-src/eigen-install}"
BUILD_DIR="$GTSAM_HOME/build-gtsam-linux"

if [ ! -f "$GTSAM_HOME/CMakeLists.txt" ]; then
    echo "build_gtsam.sh: no source tree at $GTSAM_HOME" >&2
    exit 1
fi

mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"

# GTSAM 4.2.0 declares cmake_minimum_required(VERSION 3.0), which
# CMake 4 refuses, so the policy version is pinned down.
#
# The bundled Eigen 3.3 does not compile with GCC 15 (a preprocessor
# #if on EIGEN_GNUC_AT_LEAST fails to expand), so the Eigen 3.4 the rest
# of the project already uses is configured in instead.
cmake .. \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_STANDARD=17 \
  -DGTSAM_BUILD_TESTS=OFF \
  -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
  -DGTSAM_BUILD_UNSTABLE=OFF \
  -DGTSAM_WITH_TBB=OFF \
  -DGTSAM_BUILD_PYTHON=OFF \
  -DBOOST_ROOT="$BOOST_HOME" \
  -DBoost_NO_SYSTEM_PATHS=ON \
  -DBoost_USE_STATIC_LIBS=OFF \
  -DGTSAM_USE_SYSTEM_EIGEN=ON \
  -DEIGEN_INCLUDE_DIR="$EIGEN_HOME/include/eigen3" \
  -DEIGEN_INCLUDE_DIRS="$EIGEN_HOME/include/eigen3"

cmake --build . -j"$(nproc)" --target gtsam

echo "build_gtsam.sh: built $BUILD_DIR/gtsam/libgtsam.so"
