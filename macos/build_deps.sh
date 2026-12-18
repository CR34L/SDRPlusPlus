#!/bin/bash
# Build the libraries SDR++ (this fork's module set) needs from source into one prefix,
# for the CPU of this Mac and a minimum macOS of $MACOSX_DEPLOYMENT_TARGET (default 13.0).
#
# Why not Homebrew: its bottles are built for the OS they run on (on a macOS 15 CI runner
# the app would need macOS 15), and Homebrew 7 dropped Intel Macs altogether.
#
# Usage: ./macos/build_deps.sh <prefix>        e.g. ./macos/build_deps.sh ~/sdrpp-deps
# Needs: Xcode command line tools, cmake, pkg-config, python3, curl, git.
set -euo pipefail

PREFIX=${1:?usage: build_deps.sh <prefix>}
mkdir -p "$PREFIX"
PREFIX=$(cd "$PREFIX" && pwd)
export MACOSX_DEPLOYMENT_TARGET=${MACOSX_DEPLOYMENT_TARGET:-13.0}
# only our own libraries: no Homebrew or /usr/local ones (they need a newer macOS)
export PKG_CONFIG_PATH="$PREFIX/lib/pkgconfig"
export PKG_CONFIG_LIBDIR="$PREFIX/lib/pkgconfig"
ARCH=$(uname -m)
JOBS=$(sysctl -n hw.ncpu)
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

CMAKE_ARGS=(
    -DCMAKE_BUILD_TYPE=Release
    -DCMAKE_INSTALL_PREFIX="$PREFIX"
    -DCMAKE_INSTALL_NAME_DIR="$PREFIX/lib"   # absolute install names: the bundle script finds them
    -DCMAKE_PREFIX_PATH="$PREFIX"
    -DCMAKE_OSX_DEPLOYMENT_TARGET="$MACOSX_DEPLOYMENT_TARGET"
    -DCMAKE_OSX_ARCHITECTURES="$ARCH"
    -DBUILD_SHARED_LIBS=ON
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5
    -DCMAKE_IGNORE_PREFIX_PATH="/opt/homebrew;/usr/local"
    -DCMAKE_FIND_FRAMEWORK=LAST
    -DCMAKE_SHARED_LINKER_FLAGS="-Wl,-headerpad_max_install_names"
)
AUTOTOOLS_FLAGS="-mmacosx-version-min=$MACOSX_DEPLOYMENT_TARGET -arch $ARCH"
# room in the Mach-O header, so make_macos_bundle.sh can rewrite install names and rpaths
HEADERPAD="-Wl,-headerpad_max_install_names"

fetch() {  # fetch <url> <dir>: download a tarball and unpack it into $WORK/<dir>
    mkdir -p "$WORK/$2"
    curl -fsSL "$1" | tar -xz --strip-components 1 -C "$WORK/$2" 2>/dev/null ||
        curl -fsSL "$1" | tar -xj --strip-components 1 -C "$WORK/$2"
}
clone() {  # clone <url> <tag> <dir>
    git clone -q --depth 1 --branch "$2" --recursive --shallow-submodules "$1" "$WORK/$3"
}
cmake_build() {  # cmake_build <source dir> [extra cmake args...]
    local src=$1; shift
    cmake -S "$src" -B "$src/_build" "${CMAKE_ARGS[@]}" "$@" > "$src/_cmake.log"
    cmake --build "$src/_build" -j"$JOBS" > "$src/_build.log"
    cmake --install "$src/_build" > /dev/null
}
step() { echo "==> $*"; }

step "libusb 1.0.27"
fetch https://github.com/libusb/libusb/releases/download/v1.0.27/libusb-1.0.27.tar.bz2 libusb
(cd "$WORK/libusb" && CFLAGS="$AUTOTOOLS_FLAGS" LDFLAGS="$AUTOTOOLS_FLAGS $HEADERPAD" ./configure -q --prefix="$PREFIX" --disable-static &&
    make -s -j"$JOBS" && make -s install) > /dev/null

step "rtl-sdr 2.0.2"
clone https://github.com/osmocom/rtl-sdr v2.0.2 rtlsdr
cmake_build "$WORK/rtlsdr" -DINSTALL_UDEV_RULES=OFF -DDETACH_KERNEL_DRIVER=OFF

step "fftw 3.3.10 (single precision, no MPI/OpenMP)"
fetch https://fftw.org/fftw-3.3.10.tar.gz fftw
SIMD="--enable-neon"
[ "$ARCH" = "x86_64" ] && SIMD="--enable-sse2 --enable-avx --enable-avx2"
(cd "$WORK/fftw" && CFLAGS="-O3 $AUTOTOOLS_FLAGS" LDFLAGS="$AUTOTOOLS_FLAGS $HEADERPAD" ./configure -q --prefix="$PREFIX" \
    --enable-single --enable-shared --disable-static --enable-threads --disable-fortran $SIMD &&
    make -s -j"$JOBS" && make -s install) > /dev/null

step "glfw 3.4"
clone https://github.com/glfw/glfw 3.4 glfw
cmake_build "$WORK/glfw" -DGLFW_BUILD_EXAMPLES=OFF -DGLFW_BUILD_TESTS=OFF -DGLFW_BUILD_DOCS=OFF

step "zstd 1.5.6"
clone https://github.com/facebook/zstd v1.5.6 zstd
cmake_build "$WORK/zstd/build/cmake" -DZSTD_BUILD_PROGRAMS=OFF -DZSTD_BUILD_STATIC=OFF -DZSTD_BUILD_SHARED=ON -DZSTD_BUILD_TESTS=OFF

step "portaudio 19.7.0"
clone https://github.com/PortAudio/portaudio v19.7.0 portaudio
cmake_build "$WORK/portaudio" -DPA_BUILD_SHARED=ON -DPA_BUILD_STATIC=OFF

step "codec2 1.2.0"
clone https://github.com/drowe67/codec2 1.2.0 codec2
cmake_build "$WORK/codec2" -DUNITTEST=OFF -DLPCNET=OFF

step "mbelib 1.3.0"
clone https://github.com/szechyjs/mbelib v1.3.0 mbelib
cmake_build "$WORK/mbelib" -DDISABLE_TEST=ON

step "volk 3.1.2"
python3 -m venv "$WORK/venv" && "$WORK/venv/bin/pip" install -q mako
clone https://github.com/gnuradio/volk v3.1.2 volk
cmake_build "$WORK/volk" -DENABLE_TESTING=OFF -DENABLE_MODTOOL=OFF -DENABLE_ORC=OFF -DENABLE_STATIC_LIBS=OFF \
    -DPYTHON_EXECUTABLE="$WORK/venv/bin/python3" -DCMAKE_DISABLE_FIND_PACKAGE_CpuFeatures=ON

# every library must use only our own ones or the system's
LEAK=0
for f in "$PREFIX"/lib/*.dylib; do
    [ -L "$f" ] && continue
    if otool -L "$f" | tail -n +2 | awk '{print $1}' | grep -qE '^/(opt/homebrew|usr/local)'; then
        echo "ERROR: $(basename "$f") links outside $PREFIX:"; otool -L "$f" | grep -E '/(opt/homebrew|usr/local)'; LEAK=1
    fi
done
[ $LEAK = 0 ] || exit 1

echo
echo "Dependencies in $PREFIX (arch $ARCH, macOS $MACOSX_DEPLOYMENT_TARGET+):"
ls "$PREFIX/lib"/*.dylib | xargs -n1 basename | tr '\n' ' '
echo
