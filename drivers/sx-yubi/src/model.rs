//! The wrist camera models a YUBI rig may carry, one row each. Every layer that once knew
//! the Sonix camera by name (the USB filter, the classifier, the identity reader, the mode,
//! the alternate budget, the arm-time rate floor) reads its row here instead, so a second
//! model is a row and the first keeps its behaviour byte for byte.
//!
//! A rig carries a **pair of one model**: the runtime refuses two wrist cameras of different
//! models. Both models record the same stream (640×480 MJPEG selected onto the 30 Hz grid),
//! so nothing downstream of the recorder tells them apart except the origin facts.

use crate::identity::{FlashReader, SONIX_XU_GUID, SUNPLUSIT_XU_GUID};

/// The negotiated 640×480 MJPEG mode: the nearest interval the camera offers wins.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SourceMode {
    pub width: u16,
    pub height: u16,
    /// The requested frame interval in 100 ns units.
    pub interval_100ns: u32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WristCameraModel {
    /// USB vendor and product id; both supported models share the vendor, so the key is
    /// always the pair.
    pub usb: (u16, u16),
    /// How the model reads in a report (`vendor:product`).
    pub name: &'static str,
    /// The vendor extension unit whose presence confirms the model (another product under
    /// the same ids is somebody else's camera) and which carries its flash reader.
    pub extension_unit: [u8; 16],
    pub flash: FlashReader,
    pub source: SourceMode,
    /// The slowest source the recorder arms on, measured after negotiation. The 30 Hz grid
    /// selects without repeats from anything faster than 30 Hz; the floor is the margin
    /// under what the model really runs at.
    pub min_source_fps: f64,
    /// Bytes per microframe to reserve on the isochronous endpoint: the smallest alternate
    /// carrying this many is chosen, never more than the camera committed. `None` reserves
    /// what the camera asked for (`dwMaxPayloadTransferSize`).
    pub payload_per_interval: Option<u32>,
}

/// The Sonix wrist camera (32e4:9230): ~120 Hz nominal and 99.2 fps real at 640×480, flash
/// UID through its register-access extension unit, streaming on what it asks for (3 × 1024 B,
/// alternate 6) until a smaller reservation is verified on a rig (sx#7289).
pub const SONIX_9230: WristCameraModel = WristCameraModel {
    usb: (0x32e4, 0x9230),
    name: "32e4:9230",
    extension_unit: SONIX_XU_GUID,
    flash: FlashReader::Sonix,
    source: SourceMode {
        width: 640,
        height: 480,
        // 513/61612 s: the camera's ~120.1 Hz.
        interval_100ns: 83_263,
    },
    min_source_fps: 90.0,
    payload_per_interval: None,
};

/// The SunplusIT global-shutter wrist camera (32e4:0234, "Global Shutter Camera"): offers
/// 90 fps at 640×480 and runs 88.2 fps real (11.33 ms, steady to 0.03 ms on the bench,
/// 2026-12-19). It asks for 3060 B per microframe in every mode and ignores a smaller
/// PROBE proposal; two of them behind one high-speed hub then over-book USB 2.0's periodic
/// budget and the second start is refused intermittently (`ENOSPC`). At 1280 B per
/// microframe (about 3× the mean 640×480 payload at 88 fps, 40 of 40 simultaneous pair
/// starts admitted, 3 minutes whole at 720p and 1200p) both stream. Its flash UID comes
/// through its second extension unit.
pub const SUNPLUSIT_0234: WristCameraModel = WristCameraModel {
    usb: (0x32e4, 0x0234),
    name: "32e4:0234",
    extension_unit: SUNPLUSIT_XU_GUID,
    flash: FlashReader::SunplusIt,
    source: SourceMode {
        width: 640,
        height: 480,
        // 1/90 s.
        interval_100ns: 111_111,
    },
    min_source_fps: 85.0,
    payload_per_interval: Some(1280),
};

pub const MODELS: [WristCameraModel; 2] = [SONIX_9230, SUNPLUSIT_0234];

/// The model with these USB ids, if the rig supports it.
pub fn wrist_camera_model(vendor: u16, product: u16) -> Option<&'static WristCameraModel> {
    MODELS.iter().find(|model| model.usb == (vendor, product))
}

/// The model named `vendor:product` (a device entry's `usb.vendor_id`/`product_id`, lower
/// hex), if the rig supports it.
pub fn wrist_camera_model_named(name: &str) -> Option<&'static WristCameraModel> {
    MODELS.iter().find(|model| model.name == name)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn models_are_keyed_by_vendor_and_product() {
        assert_eq!(
            wrist_camera_model(0x32e4, 0x9230).map(|m| m.name),
            Some("32e4:9230")
        );
        assert_eq!(
            wrist_camera_model(0x32e4, 0x0234).map(|m| m.name),
            Some("32e4:0234")
        );
        assert_eq!(wrist_camera_model(0x32e4, 0x1234), None);
        assert_eq!(wrist_camera_model(0x05a3, 0x9230), None);
        assert_eq!(
            wrist_camera_model_named("32e4:0234").map(|m| m.usb),
            Some((0x32e4, 0x0234))
        );
    }

    #[test]
    fn the_sonix_row_is_the_rig_as_deployed() {
        assert_eq!(SONIX_9230.source.interval_100ns, 83_263);
        assert_eq!(SONIX_9230.payload_per_interval, None);
        assert_eq!(SONIX_9230.min_source_fps, 90.0);
    }

    #[test]
    fn every_model_records_the_one_stream_shape() {
        for model in MODELS {
            assert_eq!(
                (model.source.width, model.source.height),
                (640, 480),
                "{}",
                model.name
            );
            // Faster than the 30 Hz grid with the margin the selection law's gap bound assumes.
            assert!(model.min_source_fps >= 60.0, "{}", model.name);
            let nominal_fps = 1e7 / f64::from(model.source.interval_100ns);
            assert!(model.min_source_fps < nominal_fps, "{}", model.name);
        }
    }
}
