#!/usr/bin/env bash
# Verify native video toolchain prerequisites (zero GStreamer runtime required).
set -euo pipefail

command -v cargo >/dev/null 2>&1 || {
  echo "ERROR: Rust cargo toolchain is required to build lingtu_whep and lingtu_zenoh_bus." >&2
  exit 2
}
command -v rustc >/dev/null 2>&1 || {
  echo "ERROR: Rust compiler (rustc) is required to build native video binaries." >&2
  exit 2
}
if ! command -v c++ >/dev/null 2>&1 && ! command -v g++ >/dev/null 2>&1 && ! command -v clang++ >/dev/null 2>&1; then
  echo "ERROR: a C++ compiler (c++/g++/clang++) is required by camera_rt/build.rs (cc crate)." >&2
  exit 2
fi

if [[ -f /usr/hobot/include/hb_media_codec.h ]] && [[ -e /usr/hobot/lib/libmultimedia.so ]]; then
  echo "Detected RDK S100P Hobot MediaCodec hardware H.264 headers/libs (/usr/hobot)."
elif command -v pkg-config >/dev/null 2>&1 && pkg-config --exists x264; then
  echo "Detected libx264 development library via pkg-config ($(pkg-config --modversion x264))."
elif [[ -f /usr/include/x264.h ]] || [[ -f /usr/local/include/x264.h ]]; then
  echo "Detected x264.h header for software H.264 fallback."
else
  echo "WARNING: Neither /usr/hobot MediaCodec nor libx264-dev detected; lingtu_video_enc will check V4L2 M2M at runtime." >&2
fi

echo "Native zero-GStreamer camera video prerequisites verified."
