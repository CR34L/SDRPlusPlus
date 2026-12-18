#!/bin/bash
# Build SDR++ (this fork) natively on an Intel Mac running macOS 13 Ventura.
# Run from the repository root: ./macos/build_intel_ventura.sh
set -euo pipefail

cd "$(dirname "$0")/.."

# Toolchain and dependencies come from ./macos/setup_ventura_buildhost.sh (run it once first).
if ! xcode-select -p >/dev/null 2>&1 || ! [ -x /usr/local/bin/brew ]; then
    echo "Build host not set up - run ./macos/setup_ventura_buildhost.sh first." >&2
    exit 1
fi
eval "$(/usr/local/bin/brew shellenv)"
export HOMEBREW_NO_AUTO_UPDATE=1 HOMEBREW_NO_INSTALL_FROM_API=1

# 1. Configure with the same module set as the Apple Silicon build
cmake -S . -B build-intel \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_OSX_DEPLOYMENT_TARGET=13.0 \
    -DCMAKE_OSX_ARCHITECTURES=x86_64 \
    -DUSE_BUNDLE_DEFAULTS=ON \
    -DOPT_BUILD_AUDIO_SINK=OFF \
    -DOPT_BUILD_PORTAUDIO_SINK=ON \
    -DOPT_BUILD_NEW_PORTAUDIO_SINK=ON \
    -DOPT_BUILD_AIRSPY_SOURCE=OFF -DOPT_BUILD_AIRSPYHF_SOURCE=OFF \
    -DOPT_BUILD_BLADERF_SOURCE=OFF -DOPT_BUILD_HACKRF_SOURCE=OFF \
    -DOPT_BUILD_LIMESDR_SOURCE=OFF -DOPT_BUILD_PLUTOSDR_SOURCE=OFF \
    -DOPT_BUILD_SOAPY_SOURCE=OFF -DOPT_BUILD_AUDIO_SOURCE=OFF \
    -DOPT_BUILD_HERMES_SOURCE=OFF -DOPT_BUILD_RFSPACE_SOURCE=OFF -DOPT_BUILD_SPYSERVER_SOURCE=OFF \
    -DOPT_BUILD_ACARS_DECODER=ON -DOPT_BUILD_ADSB_DECODER=ON -DOPT_BUILD_AIS_DECODER=ON \
    -DOPT_BUILD_APRS_DECODER=ON -DOPT_BUILD_CW_DECODER=ON -DOPT_BUILD_DAB_DECODER=ON \
    -DOPT_BUILD_DIGITAL_VOICE_DECODER=ON -DOPT_BUILD_KG_SSTV_DECODER=ON \
    -DOPT_BUILD_M17_DECODER=ON -DOPT_BUILD_PAGER_DECODER=ON -DOPT_BUILD_ISM_DECODER=ON \
    -DOPT_BUILD_TETRA_DEMODULATOR=ON -DOPT_BUILD_TONE_DECODER=ON \
    -DOPT_BUILD_WEATHER_SAT_DECODER=ON -DOPT_BUILD_SIGNAL_ANALYSIS=ON \
    -DOPT_BUILD_SAT_IMAGERY=ON -DOPT_BUILD_SAT_PREDICT=ON -DOPT_BUILD_SCANNER=ON

# 2. Build and bundle
cmake --build build-intel -j"$(sysctl -n hw.ncpu)"
bash ./make_macos_bundle.sh build-intel ./SDR++.app

echo
echo "Done: $(pwd)/SDR++.app"
lipo -archs SDR++.app/Contents/MacOS/sdrpp
otool -l SDR++.app/Contents/MacOS/sdrpp | awk '/minos/{print "minos", $2; exit}'
