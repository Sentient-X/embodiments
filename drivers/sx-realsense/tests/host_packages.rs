//! The librealsense2 every host runs and every build links is one tested version.

use sx_embodiment_drivers::{PackageSource, PackageUse};

#[test]
fn every_noble_host_runs_and_builds_one_librealsense() {
    let packages = sx_realsense::host_packages();
    let source = &packages.sources[0];
    assert_eq!(
        source.fingerprint,
        "5381411D24E659FB18195FA5FB0B24895113F120"
    );
    for arch in ["arm64", "amd64"] {
        let build = packages.for_host("noble", arch, true);
        let names: Vec<&str> = build.iter().map(|pin| pin.package.as_str()).collect();
        assert_eq!(
            names,
            [
                "librealsense2",
                "librealsense2-udev-rules",
                "librealsense2-dev"
            ],
            "{arch}"
        );
        // The runtime, its udev rules and its headers are one release, from RealSense's repo.
        assert!(
            build.iter().all(|pin| pin.version == build[0].version),
            "{arch}"
        );
        assert!(build[0].version.starts_with("2.59.2-"), "{arch}");
        assert!(
            build
                .iter()
                .all(|pin| pin.source == PackageSource::Vendor("realsense".to_owned()))
        );
        let run = packages.for_host("noble", arch, false);
        assert!(run.iter().all(|pin| pin.usage == PackageUse::Run));
        assert_eq!(run.len(), 2);
    }
    assert_eq!(
        packages.run_packages(),
        ["librealsense2", "librealsense2-udev-rules"]
    );
}
