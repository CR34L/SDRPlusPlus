#!/bin/bash
# One-time setup of a fresh Intel Mac (macOS 13 Ventura) as a build host:
# Xcode 15.2 (the last Xcode that runs on Ventura), Command Line Tools, Homebrew
# and the SDR++ build dependencies.
#
# Usage (interactive, needs the admin password; over SSH use `ssh -t`):
#   ./macos/setup_ventura_buildhost.sh [path/to/Xcode_15.2.xip]
# Without a .xip, xcodes downloads Xcode itself and asks for an Apple ID.
set -euo pipefail

XCODE_VERSION=15.2
XIP=${1:-}

sudo -n true 2>/dev/null || sudo -v  # ask for the admin password once, up front

# 1. Command Line Tools (needed by Homebrew; installed headless via softwareupdate)
if ! xcode-select -p >/dev/null 2>&1; then
    touch /tmp/.com.apple.dt.CommandLineTools.installondemand.in-progress
    CLT=$(softwareupdate -l 2>/dev/null | sed -n 's/^\* Label: \(Command Line Tools.*\)$/\1/p' | sort -V | tail -1)
    sudo softwareupdate -i "$CLT" --verbose
    rm -f /tmp/.com.apple.dt.CommandLineTools.installondemand.in-progress
fi

# 2. Homebrew, pinned. Homebrew 7.0.0 (2026-09-13) dropped Intel macOS and the official
#    installer refuses x86_64, so install 6.0.22 (last Intel release) by hand into /usr/local
#    with homebrew-core frozen at its last commit before 7.0.0. Auto-update and the formula
#    API stay off, otherwise brew would move to a version that no longer runs here.
BREW_TAG=6.0.22
CORE_SHA=287620b492691a365ab2a32131a16eb759a5de4d   # homebrew-core, 2026-09-12
if ! [ -x /usr/local/bin/brew ]; then
    (cd /usr/local && for d in bin etc include lib sbin share var opt share/zsh/site-functions \
            var/homebrew/linked Cellar Caskroom Frameworks Homebrew/Library/Taps/homebrew/homebrew-core; do
        sudo mkdir -p "$d"; done
     sudo chown -R "$USER:admin" bin etc include lib sbin share var opt Cellar Caskroom Frameworks Homebrew
     sudo chmod -R g+rwx bin etc include lib sbin share var opt Cellar Caskroom Frameworks Homebrew)
    git -C /usr/local/Homebrew init -q
    git -C /usr/local/Homebrew remote add origin https://github.com/Homebrew/brew
    git -C /usr/local/Homebrew fetch -q --depth 1 origin tag "$BREW_TAG"
    git -C /usr/local/Homebrew checkout -q -f "$BREW_TAG"
    ln -sf /usr/local/Homebrew/bin/brew /usr/local/bin/brew
    CORE=/usr/local/Homebrew/Library/Taps/homebrew/homebrew-core
    git -C "$CORE" init -q
    git -C "$CORE" remote add origin https://github.com/Homebrew/homebrew-core
    git -C "$CORE" fetch -q --depth 1 origin "$CORE_SHA"
    git -C "$CORE" checkout -q -f FETCH_HEAD
fi
if ! grep -q 'brew shellenv' ~/.zprofile 2>/dev/null; then
    cat >> ~/.zprofile <<'P'
eval "$(/usr/local/bin/brew shellenv)"
export HOMEBREW_NO_AUTO_UPDATE=1 HOMEBREW_NO_INSTALL_FROM_API=1 HOMEBREW_NO_ANALYTICS=1 HOMEBREW_NO_INSTALL_UPGRADE=1
P
fi
eval "$(/usr/local/bin/brew shellenv)"
export HOMEBREW_NO_AUTO_UPDATE=1 HOMEBREW_NO_INSTALL_FROM_API=1 HOMEBREW_NO_ANALYTICS=1 HOMEBREW_NO_INSTALL_UPGRADE=1

# 3. Full Xcode via xcodes
if ! ls -d /Applications/Xcode*.app >/dev/null 2>&1 && [ -z "$XIP" ]; then
    brew install xcodesorg/made/xcodes aria2
fi
if ! ls -d /Applications/Xcode*.app >/dev/null 2>&1; then
    if [ -n "$XIP" ]; then
        xcodes install "$XCODE_VERSION" --path "$XIP" --experimental-unxip
    elif [ -t 0 ]; then
        xcodes install "$XCODE_VERSION" --experimental-unxip  # asks for an Apple ID
    else
        echo "NOTE: no Xcode .xip and no terminal for an Apple ID - skipping Xcode, rerun later."
    fi
fi
if XCODE_APP=$(ls -d /Applications/Xcode*.app 2>/dev/null | head -1) && [ -n "$XCODE_APP" ]; then
    sudo xcode-select -s "$XCODE_APP/Contents/Developer"
    sudo xcodebuild -license accept
    sudo xcodebuild -runFirstLaunch
fi

# 4. Build tools and SDR++ dependencies. Nothing is bottled for Ventura/Intel, so all of
#    this builds from source. fftw is patched to build without MPI: its open-mpi build
#    dependency needs pmix 6.1.0, whose tarball is gone (404), and SDR++ does not use MPI.
FFTW_RB=/usr/local/Homebrew/Library/Taps/homebrew/homebrew-core/Formula/f/fftw.rb
if grep -q 'open-mpi' "$FFTW_RB"; then
    sed -i '' -e '/depends_on "open-mpi" => :build/d' -e '/--enable-mpi/d' "$FFTW_RB"
    git -C "$(dirname "$FFTW_RB")/../.." -c user.name=local -c user.email=local@localhost \
        commit -qam "fftw: build without MPI (pmix 6.1.0 tarball is gone)"
fi
brew install cmake ninja pkg-config autoconf automake libtool \
    libusb fftw glfw volk portaudio librtlsdr codec2 zstd mbelib

echo
xcodebuild -version 2>/dev/null || echo "Xcode: not installed (Command Line Tools only)"
clang --version | head -1
brew --version | head -1
echo "Build host ready."
