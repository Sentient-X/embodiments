//! Never skip a layer: a bench tool reaches a robot through the embodiment layer
//! (`sx_embodiment_bodies` to open or observe a body, the governor to move it), never by a
//! vendor's protocol, transport or serial port. Three such tools broke on 2026-10-26 the moment
//! the registry changed. This check reads every bench binary's source, including the modules
//! a binary keeps in its own `src/bin/<name>/` directory, and refuses one that names a
//! vendor crate, a CAN or serial port, or a USB stack.
//!
//! A tool that still does is listed in [`NOT_YET`] with why, and the list only shrinks: a
//! listed tool that no longer names a vendor fails the check until its entry is removed.

use std::path::{Path, PathBuf};

/// What a bench binary must not name: the vendor crates, the raw ports and the USB stacks.
const VENDOR: &[&str] = &[
    "sx_damiao_can",
    "sx_feetech_serial",
    "sx_dynamixel_serial",
    "sx_zlg_usbcanfd",
    "sx_socketcan",
    "sx_embodiment_drivers::can",
    "sx_embodiment_drivers::serial",
    "serialport",
    "nusb",
];

/// Bench binaries still to move onto the layer, and why they have not.
const NOT_YET: &[(&str, &str)] = &[(
    "sx-identify.rs",
    "opens DamiaoChain on the bus --bus names (through SystemPorts, on any transport) and \
     reads registers with the Damiao scan; to move onto open_with and observe, its torso and \
     wrist skips onto out_of_service",
)];

/// Every Rust source under `dir`, descending into a binary's module directories.
fn sources(dir: &Path, found: &mut Vec<PathBuf>) {
    for entry in std::fs::read_dir(dir).expect("a source directory") {
        let path = entry.expect("an entry").path();
        if path.is_dir() {
            sources(&path, found);
        } else if path.extension().is_some_and(|ext| ext == "rs") {
            found.push(path);
        }
    }
}

#[test]
fn bench_tools_go_through_the_embodiment_layer() {
    let bins = Path::new(env!("CARGO_MANIFEST_DIR")).join("src/bin");
    let mut files = Vec::new();
    sources(&bins, &mut files);
    // A binary's own module is checked too, so a layer skip cannot hide one directory down.
    assert!(
        files
            .iter()
            .any(|path| path.parent() != Some(bins.as_path())),
        "expected sx-teach's modules under src/bin/sx-teach/"
    );
    let mut refused = Vec::new();
    let mut stale = Vec::new();
    for path in files {
        // Named relative to src/bin: `sx-identify.rs`, `sx-teach/camera.rs`.
        let name = path
            .strip_prefix(&bins)
            .expect("under src/bin")
            .to_str()
            .expect("a UTF-8 path")
            .to_owned();
        let source = std::fs::read_to_string(&path).expect("source");
        let named: Vec<&str> = VENDOR
            .iter()
            .copied()
            .filter(|vendor| source.contains(vendor))
            .collect();
        let listed = NOT_YET.iter().any(|(bin, _)| *bin == name);
        match (named.is_empty(), listed) {
            (false, false) => refused.push(format!("{name} names {}", named.join(", "))),
            (true, true) => stale.push(name),
            _ => {}
        }
    }
    assert!(
        refused.is_empty(),
        "bench tools skipping the embodiment layer (open or observe the body through \
         sx_embodiment_bodies instead): {refused:?}"
    );
    assert!(
        stale.is_empty(),
        "these tools go through the layer now; remove them from NOT_YET: {stale:?}"
    );
}
