//! The production [`Port`]: one usbfs device fd handed over by Kotlin.
//!
//! Attach reads the descriptors the kernel cached (no bus traffic) and classifies the device:
//! a wrist camera is one of the supported models (`sx_yubi::model::MODELS`) *and* carries
//! that model's vendor extension unit, an encoder is 303a:1001 *and* has CDC-ACM interfaces;
//! anything else is listed and never opened. Interfaces are claimed when first used and
//! released when the port is dropped.

use std::sync::{Arc, Mutex};

use serde_json::{Value, json};
use sx_yubi::camera::ExposureConfig;
use sx_yubi::identity::{ENCODER_MODEL, encoder_identity, flash_uid};
use sx_yubi::model::{SONIX_9230, WristCameraModel, wrist_camera_model};

use crate::cdc::{self, AcmInterfaces};
use crate::source::{CameraSource, EncoderSource, ExposureControl, Kind, Port};
use crate::source::{MonotonicClock, SourceFrame};
use crate::usb::Control;
use crate::usb::descriptor::{self, Descriptors};
use crate::usb::usbfs::{Device, disconnected};
use crate::uvc::controls::{self, Entities, ExtensionUnit};
use crate::uvc::descriptors::{FormatKind, StreamingAlt, UvcCamera};
use crate::uvc::probe;
use crate::uvc::stream::{Admission, Engine};

const SOURCE_INTERVAL_100NS: u32 = SONIX_9230.source.interval_100ns;

// Additional qualification for the Sonix only.
// Populate from a full-rig qualification, never from another camera's alternate number.
struct WristBandwidth {
    capacities: &'static [u32],
    committed_payload_bytes: u32,
    peak_jpeg_bytes: u32,
    max_header_bytes: u8,
    selected_bytes: u32,
}

const QUALIFIED_WRIST: Option<WristBandwidth> = None;
const USB_SPEED_HIGH: i32 = 3;

// Screen candidates using whole high-speed service slots per source frame.
// Budget 25% above a measured peak and a header in every slot. A passing
// estimate alone cannot qualify a setting against bursts or controller limits.
fn required_payload(peak: u32, header: u8, interval_100ns: u32) -> Option<u32> {
    let slots = u64::from(interval_100ns) / 1_250;
    if peak == 0 || header < 2 || slots == 0 {
        return None;
    }
    let bytes = (u64::from(peak) * 5).div_ceil(4 * slots) + u64::from(header);
    u32::try_from(bytes).ok()
}

fn wrist_payload(
    model: &WristCameraModel,
    camera: &UvcCamera,
    probe: &probe::Probe,
    speed: i32,
    qualified: Option<&WristBandwidth>,
) -> u32 {
    let committed = probe.max_payload_transfer_size;
    if let Some(budget) = model.payload_per_interval {
        return budget.min(committed);
    }
    if model.usb == SONIX_9230.usb
        && let Some(alt) = wrist_alt(camera, probe, speed, qualified)
    {
        return alt.endpoint.bytes_per_interval();
    }
    committed
}

fn wrist_alt<'a>(
    camera: &'a UvcCamera,
    probe: &probe::Probe,
    speed: i32,
    qualified: Option<&WristBandwidth>,
) -> Option<&'a StreamingAlt> {
    let profile = qualified?;
    camera.alt_for(probe.max_payload_transfer_size)?;
    if speed != USB_SPEED_HIGH
        || probe.frame_interval != SOURCE_INTERVAL_100NS
        || camera.mode(FormatKind::Mjpeg, SONIX_9230.source.width, SONIX_9230.source.height, SOURCE_INTERVAL_100NS)
            != Some((probe.format_index, probe.frame_index, probe.frame_interval))
        || profile.committed_payload_bytes != probe.max_payload_transfer_size
        || profile.selected_bytes >= 3_000 // Two identical reservations must total below 6,000.
        || profile.selected_bytes >= probe.max_payload_transfer_size
        || camera.iso_alts.iter().any(|alt| alt.endpoint.interval != 1)
        || !camera
            .iso_alts
            .iter()
            .map(|alt| alt.endpoint.bytes_per_interval())
            .eq(profile.capacities.iter().copied())
    {
        return None;
    }
    let minimum = required_payload(
        profile.peak_jpeg_bytes,
        profile.max_header_bytes,
        probe.frame_interval,
    )?;
    // A smaller arithmetic fit may have failed the full-rig burst test.
    if profile.selected_bytes < minimum {
        return None;
    }
    camera
        .alt_for(profile.selected_bytes)
        .filter(|alt| alt.endpoint.bytes_per_interval() == profile.selected_bytes)
}

pub struct UsbfsPort {
    device: Device,
    clock: MonotonicClock,
    descriptors: Descriptors,
    kind: Kind,
    camera: Option<(UvcCamera, Entities, &'static WristCameraModel)>,
    acm: Option<AcmInterfaces>,
    /// An encoder's serial link: configured once, its bulk IN read by one reader for as long
    /// as the device is attached.
    link: Option<cdc::CdcLink>,
    claimed: Mutex<Vec<u8>>,
}

impl UsbfsPort {
    /// Classify the device on `fd`; `vendor_id`/`product_id` are what Android reported and
    /// must match the descriptors on the fd.
    pub fn attach(
        fd: i32,
        vendor_id: u16,
        product_id: u16,
        clock: MonotonicClock,
    ) -> Result<Self, String> {
        let device = Device::borrow(fd);
        let bytes = device
            .descriptors()
            .map_err(|e| format!("reading descriptors: {e}"))?;
        let descriptors = descriptor::parse(&bytes).map_err(|e| e.to_string())?;
        let model = (descriptors.device.vendor_id, descriptors.device.product_id);
        if model != (vendor_id, product_id) {
            return Err(format!(
                "fd is {:04x}:{:04x}, not the {vendor_id:04x}:{product_id:04x} it was attached as",
                model.0, model.1
            ));
        }
        descriptors.active().map_err(|e| e.to_string())?;
        let mut port = Self {
            device,
            clock,
            descriptors: descriptors.clone(),
            kind: Kind::Other,
            camera: None,
            acm: None,
            link: None,
            claimed: Mutex::new(Vec::new()),
        };
        match classify(&descriptors)? {
            Classified::Camera(camera, entities, model) => {
                port.camera = Some((camera, entities, model));
                port.kind = Kind::Camera;
            }
            Classified::Encoder(acm) => {
                port.acm = Some(acm);
                port.link = Some(cdc::CdcLink::default());
                port.kind = Kind::Encoder;
            }
            Classified::Other => {}
        }
        Ok(port)
    }

    fn claim(&self, interface: u8) -> Result<(), String> {
        let mut claimed = self
            .claimed
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if claimed.contains(&interface) {
            return Ok(());
        }
        self.device
            .claim(interface)
            .map_err(|e| format!("claiming interface {interface}: {e}"))?;
        claimed.push(interface);
        Ok(())
    }
}

/// What a device is to the rig, from its descriptors alone.
pub enum Classified {
    Camera(UvcCamera, Entities, &'static WristCameraModel),
    Encoder(AcmInterfaces),
    Other,
}

/// Classify a device: a supported wrist camera model carrying its vendor extension unit
/// (`sx_yubi::model::MODELS`) and the YUBI encoder (303a:1001 with CDC-ACM), nothing else.
pub fn classify(descriptors: &Descriptors) -> Result<Classified, String> {
    let model = (descriptors.device.vendor_id, descriptors.device.product_id);
    let configuration = descriptors.active().map_err(|e| e.to_string())?;
    if let Some(wrist) = wrist_camera_model(model.0, model.1)
        && let Ok(camera) = UvcCamera::parse(configuration)
        && let Some(extension_unit) = camera.extension_unit(&wrist.extension_unit)
    {
        let entities = Entities {
            interface: camera.control_interface,
            camera_terminal: camera
                .camera_terminal
                .ok_or("camera has no camera terminal")?,
            processing_unit: camera
                .processing_unit
                .ok_or("camera has no processing unit")?,
            extension_unit,
        };
        return Ok(Classified::Camera(camera, entities, wrist));
    }
    if model == ENCODER_MODEL
        && let Ok(acm) = AcmInterfaces::find(configuration)
    {
        return Ok(Classified::Encoder(acm));
    }
    Ok(Classified::Other)
}

impl Drop for UsbfsPort {
    fn drop(&mut self) {
        // The link's reader stops (and its last read returns) before the interfaces go.
        drop(self.link.take());
        for interface in self
            .claimed
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .drain(..)
        {
            let _ = self.device.release(interface);
        }
    }
}

fn source_error(error: std::io::Error) -> crate::source::SourceError {
    if disconnected(&error) {
        crate::source::SourceError::Disconnected(error.to_string())
    } else {
        crate::source::SourceError::Failed(error.to_string())
    }
}

fn io_detail(error: std::io::Error) -> String {
    if disconnected(&error) {
        format!("device disconnected ({error})")
    } else {
        error.to_string()
    }
}

impl Port for UsbfsPort {
    fn kind(&self) -> Kind {
        self.kind
    }

    fn describe(&self) -> Value {
        let device = &self.descriptors.device;
        let interfaces: Vec<Value> = self
            .descriptors
            .configurations
            .first()
            .map(|c| {
                c.alt_settings
                    .iter()
                    .filter(|a| a.alternate == 0)
                    .map(|a| json!({"number": a.number, "class": a.class, "subclass": a.subclass}))
                    .collect()
            })
            .unwrap_or_default();
        json!({
            "vendor_id": format!("{:04x}", device.vendor_id),
            "product_id": format!("{:04x}", device.product_id),
            "usb_version": format!("{:x}.{:02x}", device.usb_version >> 8, device.usb_version & 0xff),
            "class": device.class,
            "interfaces": interfaces,
            "model": self.camera.as_ref().map(|(_, _, model)| model.name),
            "uvc": self.camera.as_ref().map(|(c, _, _)| json!({
                "version": format!("{:x}.{:02x}", c.uvc_version >> 8, c.uvc_version & 0xff),
                "clock_frequency_hz": c.clock_frequency_hz,
                "iso_alternates": c.iso_alts.len(),
            })),
        })
    }

    fn identify(&self) -> Result<String, String> {
        match self.kind {
            Kind::Camera => {
                let (_, entities, model) = self.camera.as_ref().ok_or("not a camera")?;
                self.claim(entities.interface)?;
                let unit = ExtensionUnit {
                    control: &self.device,
                    entities: *entities,
                };
                flash_uid(model.flash, &unit).map_err(|e| e.0)
            }
            Kind::Encoder => {
                let serial = self
                    .device
                    .string_descriptor(self.descriptors.device.serial_index)
                    .map_err(io_detail)?;
                encoder_identity(&serial).map_err(|e| e.0)
            }
            Kind::Other => Err("not a rig component".to_owned()),
        }
    }

    fn port_path(&self) -> Result<String, String> {
        self.device.port_path().map_err(|error| {
            if error.raw_os_error() == Some(libc::ENOTTY) {
                "this kernel lacks USBDEVFS_CONNINFO_EX (Linux 5.5+)".to_owned()
            } else {
                io_detail(error)
            }
        })
    }

    fn open_camera(&self, config: ExposureConfig) -> Result<Box<dyn CameraSource>, String> {
        self.open_camera_observed(config, &mut Admission::default())
    }

    fn open_camera_observed(
        &self,
        config: ExposureConfig,
        admission: &mut Admission,
    ) -> Result<Box<dyn CameraSource>, String> {
        *admission = Admission::default();
        let (camera, entities, model) = self.camera.as_ref().ok_or("not a camera")?;
        self.claim(camera.control_interface)?;
        self.claim(camera.streaming_interface)?;
        let source = model.source;
        let (format, frame, interval) = camera
            .mode(
                FormatKind::Mjpeg,
                source.width,
                source.height,
                source.interval_100ns,
            )
            .ok_or_else(|| {
                format!(
                    "camera offers no {}x{} MJPEG mode",
                    source.width, source.height
                )
            })?;
        let committed = probe::negotiate(
            &self.device,
            camera.streaming_interface,
            camera.uvc_version,
            format,
            frame,
            interval,
        )
        .map_err(|e| format!("probe/commit: {}", io_detail(e)))?;
        admission.committed_payload_bytes = Some(committed.max_payload_transfer_size);
        // Turn the firmware's auto white balance on once before streaming, start the bounded
        // manual exposure the rig's controller steers, and write the one fleet colour set.
        // Nothing locks white balance or exposure: a camera fixed to one room's exposure and
        // white balance records wrong colour under any other light (locked colour presets
        // were removed on 2026-11-27).
        let controls::CaptureControls {
            exposure: held,
            auto_white_balance,
            colour,
        } = controls::apply_capture_controls(&self.device, entities, config)?;
        if held != config.start {
            return Err(format!(
                "camera holds exposure/gain {}/{} after requesting the start setting",
                held.exposure_100us, held.gain
            ));
        }
        let speed = self.device.speed().map_err(io_detail)?;
        let high_speed = speed >= USB_SPEED_HIGH;
        let payload = wrist_payload(model, camera, &committed, speed, QUALIFIED_WRIST.as_ref());
        let engine = Engine::start_observed(
            self.device,
            camera,
            &committed,
            high_speed,
            self.clock,
            payload,
            admission,
        )
        .map_err(|e| format!("streaming: {}", io_detail(e)))?;
        let device = self.device;
        let entities = *entities;
        Ok(Box::new(UsbfsCamera {
            engine: Some(engine),
            exposure: Arc::new(move |setting, manual| {
                controls::apply_exposure(&device, &entities, config, setting, manual)
            }),
            negotiated: json!({
                "model": model.name,
                "format_index": format,
                "frame_index": frame,
                "frame_interval_100ns": committed.frame_interval,
                "min_source_fps": model.min_source_fps,
                "max_video_frame_size": committed.max_video_frame_size,
                "max_payload_transfer_size": committed.max_payload_transfer_size,
                "payload_per_interval": payload,
                "high_speed": high_speed,
            }),
            auto_white_balance,
            colour,
        }))
    }

    fn open_encoder(&self) -> Result<Box<dyn EncoderSource>, String> {
        let acm = self.acm.ok_or("not an encoder")?;
        let link = self.link.as_ref().ok_or("not an encoder")?;
        self.claim(acm.communication)?;
        self.claim(acm.data)?;
        let bulk = Arc::new(DeviceBulk {
            device: self.device,
            endpoint: acm.bulk_in,
        });
        let source = link.open(&self.device, &acm, bulk).map_err(io_detail)?;
        Ok(Box::new(UsbfsEncoder {
            source,
            device: self.device,
            acm,
        }))
    }

    fn release(&self) {
        if let (Some(link), Some(acm)) = (&self.link, &self.acm) {
            link.release(&self.device, acm);
        }
    }
}

struct UsbfsCamera {
    engine: Option<Engine>,
    exposure: ExposureControl,
    negotiated: Value,
    /// Whether the camera read auto white balance back as on after the open's last write.
    auto_white_balance: Result<(), String>,
    /// Whether the camera read [`controls::FLEET_COLOUR`] back after the open's last write.
    colour: Result<(), String>,
}

impl CameraSource for UsbfsCamera {
    fn next(&mut self, out: &mut Vec<SourceFrame>) -> Result<(), crate::source::SourceError> {
        let engine = self
            .engine
            .as_mut()
            .ok_or_else(|| crate::source::SourceError::Failed("camera closed".to_owned()))?;
        engine.pump(100, out).map_err(source_error)
    }

    fn exposure(&self) -> ExposureControl {
        Arc::clone(&self.exposure)
    }

    fn report(&self) -> Value {
        let mut report = match &self.engine {
            Some(engine) => json!({
                "negotiated": self.negotiated,
                "transfers": engine.decoder.stats,
                "bandwidth": engine.bandwidth,
                // The ring this stream ran under and the pump thread's priority, so a
                // status after a stall says what held the bus and who was draining it.
                "in_flight": engine.in_flight,
                "pump": engine.priority,
                "clock": engine.decoder.clock_quality(),
            }),
            None => json!({"negotiated": self.negotiated}),
        };
        report["auto_white_balance_at_open"] = match &self.auto_white_balance {
            Ok(()) => json!({"state": "enabled"}),
            Err(detail) => json!({"state": "unverified", "detail": detail}),
        };
        let fleet: serde_json::Map<String, Value> = controls::FLEET_COLOUR
            .iter()
            .map(|&(name, _, value)| (name.to_owned(), json!(value)))
            .collect();
        report["colour_at_open"] = match &self.colour {
            Ok(()) => json!({"state": "held", "controls": fleet}),
            Err(detail) => json!({"state": "unverified", "controls": fleet, "detail": detail}),
        };
        report
    }

    fn close(self: Box<Self>) {
        drop(self);
    }
}

// A sink or worker can fail to start after USB admission, before anyone calls close.
impl Drop for UsbfsCamera {
    fn drop(&mut self) {
        if let Some(engine) = self.engine.take()
            && let Err(error) = engine.stop()
        {
            // Drop cannot return an error or replace the failure that brought us here.
            use std::io::Write;
            let _ = writeln!(std::io::stderr(), "USB camera release failed: {error}");
        }
    }
}

/// An encoder's bulk IN endpoint on its usbfs fd.
struct DeviceBulk {
    device: Device,
    endpoint: u8,
}

impl cdc::BulkIn for DeviceBulk {
    fn read(&self, buffer: &mut [u8], timeout_ms: u32) -> std::io::Result<usize> {
        match self.device.bulk(self.endpoint, buffer, timeout_ms) {
            Ok(count) => Ok(count),
            Err(error) if error.kind() == std::io::ErrorKind::TimedOut => Ok(0),
            Err(error) => Err(error),
        }
    }

    fn clear_halt(&self) -> std::io::Result<()> {
        self.device.clear_halt(self.endpoint)
    }
}

struct UsbfsEncoder {
    source: cdc::LinkSource,
    device: Device,
    acm: AcmInterfaces,
}

impl EncoderSource for UsbfsEncoder {
    fn read(&mut self, buffer: &mut [u8]) -> Result<usize, crate::source::SourceError> {
        self.source.read(buffer).map_err(source_error)
    }

    fn diagnostics(&self) -> Option<String> {
        Some(self.source.diagnostics())
    }

    fn reopen(&mut self) -> Result<bool, String> {
        cdc::reopen_lines(&self.device, &self.acm).map_err(io_detail)?;
        Ok(true)
    }

    fn close(self: Box<Self>) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wrist_stream_uses_the_smallest_sufficient_advertised_capacity() {
        let parsed = descriptor::parse(&crate::usb::fixtures::yubi_camera()).unwrap();
        let camera = UvcCamera::parse(parsed.active().unwrap()).unwrap();
        for (payload, expected) in [
            (128, 128),
            (129, 1024),
            (1024, 1024),
            (1025, 3072),
            (3072, 3072),
        ] {
            let alt = camera.alt_for(payload).unwrap();
            assert_eq!(alt.endpoint.bytes_per_interval(), expected);
        }
    }

    #[test]
    fn wrist_stream_cannot_exceed_the_largest_advertised_capacity() {
        let parsed = descriptor::parse(&crate::usb::fixtures::yubi_camera()).unwrap();
        let camera = UvcCamera::parse(parsed.active().unwrap()).unwrap();
        assert!(camera.alt_for(3073).is_none());
    }

    #[test]
    fn sunplusit_preserves_the_model_budget_and_commit_ceiling() {
        use sx_yubi::model::SUNPLUSIT_0234;
        let d = descriptor::parse(&crate::usb::fixtures::gs_camera()).unwrap();
        let camera = UvcCamera::parse(d.active().unwrap()).unwrap();
        for (request, expected) in [(3060, 1280), (1280, 1280), (640, 640)] {
            let probe = probe::Probe {
                max_payload_transfer_size: request,
                ..Default::default()
            };
            let payload = wrist_payload(&SUNPLUSIT_0234, &camera, &probe, USB_SPEED_HIGH, None);
            assert_eq!(payload, expected);
            assert_eq!(
                camera
                    .alt_for(payload)
                    .unwrap()
                    .endpoint
                    .bytes_per_interval(),
                expected
            );
        }
    }

    fn sonix_fixture() -> (UvcCamera, probe::Probe, WristBandwidth) {
        let parsed = descriptor::parse(&crate::usb::fixtures::yubi_camera()).unwrap();
        let camera = UvcCamera::parse(parsed.active().unwrap()).unwrap();
        let probe = probe::Probe {
            format_index: 1,
            frame_index: 1,
            frame_interval: SOURCE_INTERVAL_100NS,
            max_payload_transfer_size: 3072,
            ..Default::default()
        };
        let profile = WristBandwidth {
            capacities: &[128, 1024, 3072],
            committed_payload_bytes: 3072,
            peak_jpeg_bytes: 40_000,
            max_header_bytes: 12,
            selected_bytes: 1024,
        };
        (camera, probe, profile)
    }

    #[test]
    fn only_the_qualified_wrist_mode_can_use_a_smaller_setting() {
        let (mut camera, mut probe, mut profile) = sonix_fixture();
        let bytes = |camera: &UvcCamera,
                     probe: &probe::Probe,
                     speed,
                     qualification: Option<&WristBandwidth>| {
            camera
                .alt_for(wrist_payload(
                    &SONIX_9230,
                    camera,
                    probe,
                    speed,
                    qualification,
                ))
                .map(|alt| alt.endpoint.bytes_per_interval())
        };
        assert_eq!(bytes(&camera, &probe, 3, None), Some(3072));
        assert_eq!(bytes(&camera, &probe, 3, Some(&profile)), Some(1024));
        assert_eq!(bytes(&camera, &probe, 2, Some(&profile)), Some(3072));
        assert_eq!(bytes(&camera, &probe, 5, Some(&profile)), Some(3072));
        // 66 complete slots, 1,012 bytes of JPEG per slot after headers.
        profile.peak_jpeg_bytes = 53_433;
        assert_eq!(bytes(&camera, &probe, 3, Some(&profile)), Some(1024));
        profile.peak_jpeg_bytes += 1;
        assert_eq!(bytes(&camera, &probe, 3, Some(&profile)), Some(3072));
        profile.peak_jpeg_bytes = 40_000;
        probe.frame_index = 2;
        assert_eq!(bytes(&camera, &probe, 3, Some(&profile)), Some(3072));
        probe.frame_index = 1;
        probe.format_index = 2;
        assert_eq!(bytes(&camera, &probe, 3, Some(&profile)), Some(3072));
        probe.format_index = 1;
        profile.selected_bytes = 900;
        assert_eq!(bytes(&camera, &probe, 3, Some(&profile)), Some(3072));
        profile.selected_bytes = 1024;
        probe.max_payload_transfer_size = 128;
        assert_eq!(bytes(&camera, &probe, 3, Some(&profile)), Some(128));
        probe.max_payload_transfer_size = 3073;
        assert_eq!(bytes(&camera, &probe, 3, Some(&profile)), None);
        probe.max_payload_transfer_size = 3072;
        probe.frame_interval = 333_333;
        assert_eq!(bytes(&camera, &probe, 3, Some(&profile)), Some(3072));
        probe.frame_interval = SOURCE_INTERVAL_100NS;
        camera.iso_alts[1].endpoint.interval = 2;
        assert_eq!(bytes(&camera, &probe, 3, Some(&profile)), Some(3072));
        camera.iso_alts.remove(1);
        assert_eq!(bytes(&camera, &probe, 3, Some(&profile)), Some(3072));
    }

    #[test]
    fn wrist_override_requires_an_exact_capacity_strictly_below_the_request() {
        let (mut camera, mut probe, mut profile) = sonix_fixture();
        // The capacity, not the alternate number, is the qualification.
        camera.iso_alts[1].alternate = 7;
        for requested in (0..=3073).chain([u32::MAX]) {
            probe.max_payload_transfer_size = requested;
            let chosen = wrist_alt(&camera, &probe, USB_SPEED_HIGH, Some(&profile));
            assert_eq!(
                chosen.map(|alt| alt.alternate),
                (requested == 3072).then_some(7),
                "requested {requested}"
            );
        }
        for requested in [0, 1023, 1024, 1025, 3073, u32::MAX] {
            profile.committed_payload_bytes = requested;
            probe.max_payload_transfer_size = requested;
            assert_eq!(
                wrist_alt(&camera, &probe, USB_SPEED_HIGH, Some(&profile)).is_some(),
                requested == 1025
            );
        }
        profile.committed_payload_bytes = 3072;
        probe.max_payload_transfer_size = 3072;
        for capacity in [0, 127, 129, 1023, 1025, 3071, 3072, 3073, u32::MAX] {
            profile.selected_bytes = capacity;
            assert!(wrist_alt(&camera, &probe, USB_SPEED_HIGH, Some(&profile)).is_none());
        }
        profile.selected_bytes = 1024;
        camera.iso_alts.remove(0); // Still offers 1024, but its descriptor set changed.
        assert!(wrist_alt(&camera, &probe, USB_SPEED_HIGH, Some(&profile)).is_none());
        camera.iso_alts.clear();
        assert!(wrist_alt(&camera, &probe, USB_SPEED_HIGH, Some(&profile)).is_none());
    }

    #[test]
    fn payload_budget_uses_whole_slots_and_rounds_up() {
        for (peak, header, interval) in [
            (0, 12, 83_263),
            (1, 1, 83_263),
            (1, 12, 1249),
            (u32::MAX, 12, 1250),
        ] {
            assert_eq!(required_payload(peak, header, interval), None);
        }
        assert_eq!(required_payload(1, 12, 1250), Some(14));
        // Approximate peaks from the 0234 laptop runs, not a wrist qualification.
        let capacities = [640, 1280, 1984, 3060];
        for (peak, expected) in [(125_000, 640), (316_000, 1984)] {
            let need = required_payload(peak, 12, 333_333).unwrap();
            assert_eq!(capacities.into_iter().find(|&n| n >= need), Some(expected));
        }
    }

    fn kind_of(bytes: &[u8]) -> &'static str {
        match classify(&descriptor::parse(bytes).unwrap()).unwrap() {
            Classified::Camera(..) => "camera",
            Classified::Encoder(_) => "encoder",
            Classified::Other => "other",
        }
    }

    fn fixture(name: &str) -> Vec<u8> {
        std::fs::read(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("tests/fixtures/descriptors")
                .join(name),
        )
        .unwrap()
    }

    /// Both wrist camera models and the YUBI encoder (the real ESP32-C6's descriptors) are
    /// parts; the same encoder under another Espressif product id is not.
    #[test]
    fn only_yubi_parts_attach() {
        assert_eq!(kind_of(&crate::usb::fixtures::yubi_camera()), "camera");
        assert_eq!(kind_of(&crate::usb::fixtures::gs_camera()), "camera");
        let Classified::Camera(_, entities, model) =
            classify(&descriptor::parse(&crate::usb::fixtures::gs_camera()).unwrap()).unwrap()
        else {
            panic!("the SunplusIT camera classifies as a camera");
        };
        // Its flash reader sits on its second extension unit, not the first.
        assert_eq!((entities.extension_unit, model.name), (4, "32e4:0234"));
        let encoder = fixture("esp32c6_303a_1001.bin");
        assert_eq!(kind_of(&encoder), "encoder");
        let mut other = encoder.clone();
        // idProduct, little-endian at bytes 10..12 of the device descriptor.
        other[10] ^= 0x01;
        assert_eq!(kind_of(&other), "other");
    }

    #[test]
    fn bench_approved_capacity_can_exceed_minimum() {
        let (mut camera, probe, mut profile) = sonix_fixture();
        let mut middle = camera.iso_alts[1].clone();
        middle.alternate = 5;
        middle.endpoint.max_packet_size = 1024 | (1 << 11);
        assert_eq!(middle.endpoint.bytes_per_interval(), 2048);
        camera.iso_alts.insert(2, middle);
        profile.capacities = &[128, 1024, 2048, 3072];
        profile.selected_bytes = 2048;
        let choose = |q: Option<&WristBandwidth>| {
            camera
                .alt_for(wrist_payload(
                    &SONIX_9230,
                    &camera,
                    &probe,
                    USB_SPEED_HIGH,
                    q,
                ))
                .unwrap()
                .endpoint
                .bytes_per_interval()
        };
        assert_eq!(choose(None), 3072);
        assert_eq!(
            required_payload(40_000, 12, SOURCE_INTERVAL_100NS),
            Some(770)
        );
        assert_eq!(choose(Some(&profile)), 2048, "only 2048 was qualified");
        profile.selected_bytes = 1024;
        assert_eq!(choose(Some(&profile)), 1024);
        profile.selected_bytes = 128;
        assert_eq!(choose(Some(&profile)), 3072);
        profile.selected_bytes = 1536;
        assert_eq!(choose(Some(&profile)), 3072);
        profile.selected_bytes = 2048;
        profile.peak_jpeg_bytes = 110_000;
        assert_eq!(choose(Some(&profile)), 3072);
    }
}
