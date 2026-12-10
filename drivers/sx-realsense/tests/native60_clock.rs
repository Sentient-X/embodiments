//! The native 60 fps recorder (`examples/native60`) is C++ beside this driver, so it cannot
//! import the driver's clock rule. This holds its copy equal to the one in `clock.rs`.

use sx_realsense::clock::MAX_GLOBAL_TIME_LEAD;

const HEADER: &str = include_str!("../examples/native60/capture_clock.hpp");

#[test]
fn the_native60_recorder_allows_the_same_global_time_lead() {
    let declared: u128 = HEADER
        .lines()
        .find_map(|line| {
            line.trim()
                .strip_prefix("constexpr uint64_t MAX_GLOBAL_TIME_LEAD_NS=")?
                .strip_suffix("ULL;")?
                .parse()
                .ok()
        })
        .expect("capture_clock.hpp declares MAX_GLOBAL_TIME_LEAD_NS");
    assert_eq!(declared, MAX_GLOBAL_TIME_LEAD.as_nanos());
}
