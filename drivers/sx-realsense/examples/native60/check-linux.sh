#!/bin/bash
# Build and test this example on Ubuntu 24.04 (arm64 or amd64) against the librealsense2 that
# sx-realsense's host-packages.txt pins (the version every robot host runs), in a throwaway
# container. From drivers/ (the script reads the declaration and its installer there):
#   docker run --rm --platform linux/arm64 -v "$PWD":/drivers:ro ubuntu:24.04 \
#     bash /drivers/sx-realsense/examples/native60/check-linux.sh
# A release the declaration has no pin for is refused: nothing untested is installed. To try
# another librealsense2, change host-packages.txt and run this on each architecture.
# It opens no device: it builds, runs the clock test and checks argument refusal.
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive
here=$(cd "$(dirname "$0")" && pwd)
drivers=$(cd "$here/../../.." && pwd)
# The pinned runtime, udev rules and headers from RealSense's repository, key checked, held.
bash "$drivers/sx-embodiment-drivers/install-host-packages.sh" "$drivers/sx-realsense/host-packages.txt" build
apt-get install -y -qq --no-install-recommends libzstd-dev g++ pkg-config >/dev/null
echo "os: $(. /etc/os-release; echo "$PRETTY_NAME") $(uname -m)"
echo "gcc: $(g++ --version | head -1)"
echo "librealsense2: $(dpkg-query -W -f='${Version}' librealsense2-dev) (pkg-config $(pkg-config --modversion realsense2))"
echo "zstd: $(dpkg-query -W -f='${Version}' libzstd-dev)"
cp -r "$here" /build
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
