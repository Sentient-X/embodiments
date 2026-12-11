#!/bin/bash
# Build and test this example on Ubuntu 24.04 or 22.04 (arm64 or amd64) against the RealSense
# apt repository's librealsense2, in a throwaway container. From this directory:
#   docker run --rm --platform linux/arm64 -v "$PWD":/src:ro ubuntu:24.04 bash /src/check-linux.sh
# Add -e RS_VERSION=<version> to pin librealsense2 (apt-cache madison librealsense2-dev lists them).
# It opens no device: it builds, runs the clock test and checks argument refusal.
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive
apt-get update -qq >/dev/null
apt-get install -y -qq curl ca-certificates gnupg >/dev/null
mkdir -p /etc/apt/keyrings
# The repository signs with this key ("RealSense Debian Archive Automatic Signing Key",
# security@realsenseai.com); the repo's own librealsense.pgp is the older Intel key and fails.
curl -sSfL 'https://keyserver.ubuntu.com/pks/lookup?op=get&search=0x5381411D24E659FB18195FA5FB0B24895113F120' \
  | gpg --dearmor > /etc/apt/keyrings/realsense.gpg
echo "deb [signed-by=/etc/apt/keyrings/realsense.gpg] https://librealsense.realsenseai.com/Debian/apt-repo $(. /etc/os-release; echo $VERSION_CODENAME) main" \
  > /etc/apt/sources.list.d/realsense.list
apt-get update -qq >/dev/null
# RS_VERSION pins an exact package version (apt-cache madison librealsense2-dev lists them).
packages=(librealsense2-dev librealsense2)
if [[ -n "${RS_VERSION:-}" ]]; then packages=("librealsense2-dev=$RS_VERSION" "librealsense2=$RS_VERSION"); fi
apt-get install -y -qq --no-install-recommends "${packages[@]}" libzstd-dev g++ pkg-config >/dev/null
echo "os: $(. /etc/os-release; echo "$PRETTY_NAME") $(uname -m)"
echo "gcc: $(g++ --version | head -1)"
echo "librealsense2: $(dpkg-query -W -f='${Version}' librealsense2-dev) (pkg-config $(pkg-config --modversion realsense2))"
echo "zstd: $(dpkg-query -W -f='${Version}' libzstd-dev)"
cp -r /src /build
cd /build
g++ -O2 -std=c++17 -Wall -Wextra -Werror native60.cpp -lrealsense2 -lzstd -pthread -o native60
echo "native60: built $(stat -c %s native60) bytes"
g++ -O2 -std=c++17 -Wall -Wextra -Werror test_capture_clock.cpp -o test_capture_clock
./test_capture_clock && echo "test_capture_clock: passed"
g++ -O0 -g -std=c++17 -fsanitize=address,undefined test_capture_clock.cpp -o test_capture_clock_san
./test_capture_clock_san && echo "test_capture_clock (ASan/UBSan): passed"
if g++ -std=c++17 -DNDEBUG test_capture_clock.cpp -o /dev/null 2>/dev/null; then
  echo "NDEBUG guard: MISSING"; exit 1
fi
echo "NDEBUG guard: refuses"
# No arguments: refuses before any device is enumerated.
set +e
./native60 </dev/null; echo "native60 without arguments: exit $?"
mkdir -p /tmp/out
./native60 /tmp/out cam1 1 59 61 cam2 2 59 61 cam1 3 59 61 </dev/null; echo "native60 with a duplicate name: exit $?"
