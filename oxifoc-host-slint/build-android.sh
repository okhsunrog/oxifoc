#!/usr/bin/env bash
# Run in the repository Nix development shell with Android SDK/NDK installed.
set -euo pipefail
cd "$(dirname "$0")/.."
# Skia's prebuilt Android binaries need the libc++ of a recent NDK: linked
# against NDK 28 the library fails to load (undefined
# std::__ndk1::__hash_memory). Use the newest installed NDK unless one is set.
if [[ -z "${OXIFOC_ANDROID_NDK:-}" && -d "${ANDROID_HOME:-}/ndk" ]]; then
    OXIFOC_ANDROID_NDK="$(ls -d "$ANDROID_HOME"/ndk/*/ | sort -V | tail -n1)"
fi
if [[ -n "${OXIFOC_ANDROID_NDK:-}" ]]; then
    export ANDROID_NDK_HOME="${OXIFOC_ANDROID_NDK%/}" ANDROID_NDK_ROOT="${OXIFOC_ANDROID_NDK%/}" NDK_HOME="${OXIFOC_ANDROID_NDK%/}"
fi
# cargo-rapk expects this conventional directory even when Cargo uses build.build-dir.
mkdir -p target/aarch64-linux-android/{debug,release}/build
cargo rapk build -p oxifoc-host-slint --lib --no-default-features --features android --target aarch64-linux-android "$@"
profile=debug
if [[ " $* " == *" --release "* ]]; then profile=release; fi
manifest="$(<"target/$profile/apk/AndroidManifest.xml")"
if [[ "$manifest" != *'android:usesPermissionFlags="neverForLocation"'* ]]; then
    echo "cargo-rapk dropped BLE scan flags; install the pinned fork from oxifoc-host-slint/README.md." >&2
    exit 1
fi
