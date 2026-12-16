#!/bin/sh
# Build SDR++ on macOS (Apple Silicon) with Homebrew dependencies:
#   brew install cmake pkgconf fftw glfw volk zstd portaudio librtlsdr libusb
# Hardware without installed libraries (Airspy, HackRF, PlutoSDR, BladeRF, ...)
# is switched off, as are SpyServer, RFspace and Hermes (not wanted here); RTL-SDR
# and the other network sources (rtl_tcp, SDR++ server, ...) stay on.
#
#   ./build-mac.sh          configure + build into build/
#   ./build-mac.sh bundle   also create SDR++.app
set -eu

ROOT=$(cd "$(dirname "$0")" && pwd)
JOBS=$(sysctl -n hw.ncpu)

cmake -S "$ROOT" -B "$ROOT/build" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="$(brew --prefix)" \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
    -DUSE_BUNDLE_DEFAULTS=ON \
    -DOPT_BUILD_AUDIO_SOURCE=OFF \
    -DOPT_BUILD_AUDIO_SINK=OFF \
    -DOPT_BUILD_PORTAUDIO_SINK=ON \
    -DOPT_BUILD_NEW_PORTAUDIO_SINK=ON \
    -DOPT_BUILD_AIRSPY_SOURCE=OFF \
    -DOPT_BUILD_AIRSPYHF_SOURCE=OFF \
    -DOPT_BUILD_HACKRF_SOURCE=OFF \
    -DOPT_BUILD_PLUTOSDR_SOURCE=OFF \
    -DOPT_BUILD_SOAPY_SOURCE=OFF \
    -DOPT_BUILD_SPYSERVER_SOURCE=OFF \
    -DOPT_BUILD_RFSPACE_SOURCE=OFF \
    -DOPT_BUILD_HERMES_SOURCE=OFF \
    -DOPT_BUILD_RTL_SDR_SOURCE=ON

cmake --build "$ROOT/build" -j "$JOBS"

# modules switched off above may still lie in build/ from an earlier build, and
# make_macos_bundle.sh copies every module it finds there
for m in spyserver_source rfspace_source hermes_source; do
    rm -rf "$ROOT/build/source_modules/$m"
done

if [ "${1-}" = bundle ]; then
    rm -rf "$ROOT/SDR++.app"
    sh "$ROOT/make_macos_bundle.sh" "$ROOT/build" "$ROOT/SDR++.app"
    echo "=== done: $ROOT/SDR++.app"
fi
