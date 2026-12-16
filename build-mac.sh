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

# The TETRA decoder needs the ETSI TETRA speech codec (reference C code). It may not be
# redistributed here, so it is downloaded from etsi.org, checked and patched once.
TETRA="$ROOT/decoder_modules/tetra_demodulator/src/decoder"
if [ ! -f "$TETRA/codec/c-code/cdec_tet.c" ]; then
    ZIP="$TETRA/etsi_codec-patches/en_30039502v010301p0.zip"
    URL=https://www.etsi.org/deliver/etsi_en/300300_300399/30039502/01.03.01_60/en_30039502v010301p0.zip
    [ -f "$ZIP" ] || curl -fLsS -A "Mozilla/5.0" "$URL" -o "$ZIP"
    [ "$(md5 -q "$ZIP")" = a8115fe68ef8f8cc466f4192572a1e3e ] || { echo "ETSI codec: checksum mismatch" >&2; rm -f "$ZIP"; exit 1; }
    rm -rf "$TETRA/codec" && mkdir -p "$TETRA/codec"
    (cd "$TETRA/codec" && unzip -qL "$ZIP")
    (cd "$TETRA/codec/c-code" && for f in *; do n=$(echo "$f" | tr I i); [ "$f" = "$n" ] || mv -- "$f" "$n"; done)
    for p in $(cat "$TETRA/etsi_codec-patches/series"); do
        patch -s -p1 -d "$TETRA/codec" < "$TETRA/etsi_codec-patches/$p"
    done
fi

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
    -DOPT_BUILD_RTL_SDR_SOURCE=ON \
    -DOPT_BUILD_TETRA_DEMODULATOR=ON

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
