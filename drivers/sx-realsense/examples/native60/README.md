# Native 60 fps RealSense capture

This example records unresampled RGB, depth and two infrared tracks from three RealSense cameras. Each camera supplies 640 × 480 YUYV, Z16 and two Y8 profiles at 60 fps. The B601 trial used an overhead D435 and two wrist D405s. Camera names, serial numbers and cadence bounds come from the caller.

Each imager has its own queue and journal. An invalid SDK global timestamp resets that stream's warm-up. The recorder acknowledges readiness after all 12 streams have 61 continuous valid exposures within their configured frame-rate bounds. A global timestamp is valid when it leads the host wall clock by no more than `MAX_GLOBAL_TIME_LEAD_NS` (10 ms, the Rust driver’s `MAX_GLOBAL_TIME_LEAD`; `tests/native60_clock.rs` holds them equal) and is no older than a full 32-frame queue plus 100 ms of transport (`MAX_EXPOSURE_AGE_NS`). An invalid global clock after readiness fails the capture. Sequence numbers, the SDK exposure timestamp and the mapping to the Linux monotonic clock remain in each journal.

## Build and test

Run from this directory with the librealsense2 and Zstandard development libraries installed. Nothing in the Cargo build compiles it. It also builds on macOS against Homebrew’s librealsense (add `-isystem /opt/homebrew/include -L/opt/homebrew/lib`). Build the test without `NDEBUG`.

```bash
g++ -O2 -std=c++17 -Wall -Wextra native60.cpp -lrealsense2 -lzstd -pthread -o native60
g++ -O2 -std=c++17 -Wall -Wextra test_capture_clock.cpp -o test_capture_clock
./test_capture_clock
```

The companion takes an empty output directory followed by three groups of camera name, SDK serial, minimum measured frame rate and maximum measured frame rate. Read one binary byte from stdout for readiness. Its value is 12. Signal stop through stdin (any byte, end of file or a closed stdin) and wait for the process before reading the closed journals. A stop before readiness exits 1: nothing was recorded. Set `SX_REALSENSE_PREVIEW_DIR` to an existing directory to publish reduced RGB previews.

Each image track writes calibration JSON and a frame journal. The journal has six little-endian unsigned 64-bit fields per record. They contain the device sequence, monotonic exposure time, SDK global exposure time, monotonic host sample time, clock-read bracket and compressed payload size. All timestamps and intervals use nanoseconds. Zstandard-compressed native image bytes follow the header. At stop the recorder writes `gaps.json` beside the journals (`sx.native60-gaps/v1`). It records each track’s record count, its sequence breaks after readiness and the frames they skipped, and its SDK callback discontinuities, and reports any break on stderr. A break does not fail the capture. The station consumer checks frame continuity and seals the journals with the recorded joint timeline.
