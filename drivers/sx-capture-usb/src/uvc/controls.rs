//! UVC controls the rig drives: manual exposure (camera terminal), gain (processing unit),
//! and the Sonix extension unit the flash UID is read through. Each request is a class
//! request to an entity: `wValue = selector << 8`, `wIndex = entity << 8 | interface`.
//!
//! V4L2's `auto_exposure = 1 (Manual Mode)` is UVC `CT_AE_MODE_CONTROL = 0x01`,
//! `exposure_time_absolute` is `CT_EXPOSURE_TIME_ABSOLUTE_CONTROL` (100 µs units), and
//! `gain` is `PU_GAIN_CONTROL` — so the laptop pod's settings and these are the same numbers.
//!
//! On every open the driver enables firmware auto white balance once, writes the one fleet
//! colour set ([`FLEET_COLOUR`]) and reads both back; exposure and gain stay within the
//! caller's bounds for the rig's exposure controller. Nothing locks white balance or exposure
//! to one environment: the per-camera colour presets that did were removed on 2026-11-27
//! (blue, dark wrists under any light but the one they were measured in).

use std::io;

use sx_yubi::camera::{ExposureConfig, Setting};
use sx_yubi::identity::{Refused, VendorControl};

use crate::usb::{CLASS_INTERFACE_IN, CLASS_INTERFACE_OUT, Control};

pub const SET_CUR: u8 = 0x01;
pub const GET_CUR: u8 = 0x81;
pub const CT_AE_MODE_CONTROL: u8 = 0x02;
pub const CT_EXPOSURE_TIME_ABSOLUTE_CONTROL: u8 = 0x04;
pub const PU_GAIN_CONTROL: u8 = 0x04;
pub const AE_MODE_MANUAL: u8 = 0x01;
pub const PU_BACKLIGHT_COMPENSATION_CONTROL: u8 = 0x01;
pub const PU_BRIGHTNESS_CONTROL: u8 = 0x02;
pub const PU_CONTRAST_CONTROL: u8 = 0x03;
pub const PU_POWER_LINE_FREQUENCY_CONTROL: u8 = 0x05;
pub const PU_HUE_CONTROL: u8 = 0x06;
pub const PU_SATURATION_CONTROL: u8 = 0x07;
pub const PU_SHARPNESS_CONTROL: u8 = 0x08;
pub const PU_GAMMA_CONTROL: u8 = 0x09;
pub const PU_WHITE_BALANCE_TEMPERATURE_CONTROL: u8 = 0x0a;
pub const PU_WHITE_BALANCE_TEMPERATURE_AUTO_CONTROL: u8 = 0x0b;

pub const CT_AE_PRIORITY_CONTROL: u8 = 0x03;

/// The one colour set every wrist camera records with: the camera's factory processing-unit
/// values except contrast 32 → 28 and saturation 60 → 76. Chosen on the suprajs bench on
/// 2026-11-30 against a SpyderCHECKR 24 beside a Quest 3S (headset-device skill,
/// `references/wrist-colour.md`): colour ΔE00 against the printed chart 4.6/5.3 → 3.4/3.6
/// and grey-ramp tone 4.2 → 3.4/3.7, left/right. It holds no exposure, gain or white balance,
/// so it stays valid under any light; the exposure controller still sets brightness.
/// (name, selector, value); every one is a 2-byte processing-unit control.
pub const FLEET_COLOUR: [(&str, u8, i16); 6] = [
    ("brightness", PU_BRIGHTNESS_CONTROL, 0),
    ("contrast", PU_CONTRAST_CONTROL, 28),
    ("saturation", PU_SATURATION_CONTROL, 76),
    ("hue", PU_HUE_CONTROL, 0),
    ("gamma", PU_GAMMA_CONTROL, 100),
    ("sharpness", PU_SHARPNESS_CONTROL, 2),
];

/// What the camera held after the open's last write. White balance and colour refusals are
/// reported without stopping capture; exposure is required.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CaptureControls {
    pub exposure: Setting,
    pub auto_white_balance: Result<(), String>,
    /// [`FLEET_COLOUR`] held, or each control that was refused or read back otherwise.
    pub colour: Result<(), String>,
}

/// Where the rig's controls live on one camera.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Entities {
    pub interface: u8,
    pub camera_terminal: u8,
    pub processing_unit: u8,
    pub extension_unit: u8,
}

fn index(entity: u8, interface: u8) -> u16 {
    (u16::from(entity) << 8) | u16::from(interface)
}

fn set(
    control: &impl Control,
    entities: &Entities,
    entity: u8,
    selector: u8,
    bytes: &[u8],
) -> io::Result<()> {
    control.control_out(
        CLASS_INTERFACE_OUT,
        SET_CUR,
        u16::from(selector) << 8,
        index(entity, entities.interface),
        bytes,
    )
}

fn get<const N: usize>(
    control: &impl Control,
    entities: &Entities,
    entity: u8,
    selector: u8,
) -> io::Result<[u8; N]> {
    let mut bytes = [0; N];
    let read = control.control_in(
        CLASS_INTERFACE_IN,
        GET_CUR,
        u16::from(selector) << 8,
        index(entity, entities.interface),
        &mut bytes,
    )?;
    if read != N {
        return Err(io::Error::new(
            io::ErrorKind::UnexpectedEof,
            format!("control answered {read} of {N} bytes"),
        ));
    }
    Ok(bytes)
}

/// Write exposure and gain, entering manual exposure first when asked, and prove the camera
/// holds what was asked: the laptop pod's `apply_exposure`, over usbfs.
pub fn apply_exposure(
    control: &impl Control,
    entities: &Entities,
    config: ExposureConfig,
    setting: Setting,
    enter_manual: bool,
) -> Result<Setting, String> {
    check_exposure(config, setting)?;
    write_exposure(control, entities, setting, enter_manual)
}

fn check_exposure(config: ExposureConfig, setting: Setting) -> Result<(), String> {
    if !(config.min.exposure_100us..=config.max.exposure_100us).contains(&setting.exposure_100us)
        || !(config.min.gain..=config.max.gain).contains(&setting.gain)
    {
        return Err("camera exposure request is outside the accepted range".to_owned());
    }
    Ok(())
}

fn write_exposure(
    control: &impl Control,
    entities: &Entities,
    setting: Setting,
    enter_manual: bool,
) -> Result<Setting, String> {
    let failed = |error: io::Error| format!("camera exposure control: {error}");
    if enter_manual {
        set(
            control,
            entities,
            entities.camera_terminal,
            CT_AE_MODE_CONTROL,
            &[AE_MODE_MANUAL],
        )
        .map_err(failed)?;
    }
    set(
        control,
        entities,
        entities.camera_terminal,
        CT_EXPOSURE_TIME_ABSOLUTE_CONTROL,
        &(setting.exposure_100us as u32).to_le_bytes(),
    )
    .map_err(failed)?;
    set(
        control,
        entities,
        entities.processing_unit,
        PU_GAIN_CONTROL,
        &(setting.gain as u16).to_le_bytes(),
    )
    .map_err(failed)?;
    let [mode] = get::<1>(
        control,
        entities,
        entities.camera_terminal,
        CT_AE_MODE_CONTROL,
    )
    .map_err(failed)?;
    if mode != AE_MODE_MANUAL {
        return Err("camera did not hold manual exposure mode".to_owned());
    }
    let exposure = get::<4>(
        control,
        entities,
        entities.camera_terminal,
        CT_EXPOSURE_TIME_ABSOLUTE_CONTROL,
    )
    .map_err(failed)?;
    let gain =
        get::<2>(control, entities, entities.processing_unit, PU_GAIN_CONTROL).map_err(failed)?;
    Ok(Setting {
        exposure_100us: u32::from_le_bytes(exposure) as i32,
        gain: i32::from(u16::from_le_bytes(gain)),
    })
}

/// Enable firmware white balance, establish bounded manual exposure, write [`FLEET_COLOUR`],
/// then verify white balance and colour after the last write (a later write may move an
/// earlier control).
pub fn apply_capture_controls(
    control: &impl Control,
    entities: &Entities,
    config: ExposureConfig,
) -> Result<CaptureControls, String> {
    check_exposure(config, config.start)?;
    let unit = entities.processing_unit;
    let selector = PU_WHITE_BALANCE_TEMPERATURE_AUTO_CONTROL;
    let requested = set(control, entities, unit, selector, &[1]);
    let exposure = write_exposure(control, entities, config.start, true)?;
    let colour_writes: Vec<io::Result<()>> = FLEET_COLOUR
        .iter()
        .map(|&(_, sel, value)| set(control, entities, unit, sel, &value.to_le_bytes()))
        .collect();
    let auto_white_balance = requested
        .map_err(|error| format!("SET_CUR: {error}"))
        .and_then(|()| {
            let [enabled] = get::<1>(control, entities, unit, selector)
                .map_err(|error| format!("GET_CUR: {error}"))?;
            if enabled == 1 {
                Ok(())
            } else {
                Err(format!(
                    "expected auto white balance 1, read back {enabled}"
                ))
            }
        });
    let problems: Vec<String> = FLEET_COLOUR
        .iter()
        .zip(colour_writes)
        .filter_map(|(&(name, sel, value), write)| {
            let problem = match write {
                Err(error) => format!("{name} SET_CUR: {error}"),
                Ok(()) => match get::<2>(control, entities, unit, sel) {
                    Err(error) => format!("{name} GET_CUR: {error}"),
                    Ok(bytes) if i16::from_le_bytes(bytes) == value => return None,
                    Ok(bytes) => format!(
                        "{name} expected {value}, read back {}",
                        i16::from_le_bytes(bytes)
                    ),
                },
            };
            Some(problem)
        })
        .collect();
    let colour = if problems.is_empty() {
        Ok(())
    } else {
        Err(problems.join("; "))
    };
    Ok(CaptureControls {
        exposure,
        auto_white_balance,
        colour,
    })
}

/// The Sonix register-access extension control over a usbfs control pipe, so the pod's one
/// flash-UID procedure (`sx_yubi::identity::flash_uid`) runs unchanged.
pub struct ExtensionUnit<'a, C: Control> {
    pub control: &'a C,
    pub entities: Entities,
}

#[derive(Debug)]
pub struct XuError(pub String);

impl From<Refused> for XuError {
    fn from(refused: Refused) -> Self {
        Self(refused.0)
    }
}

impl std::fmt::Display for XuError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl<C: Control> VendorControl for ExtensionUnit<'_, C> {
    type Error = XuError;

    fn query(&self, selector: u8, request: u8, data: &mut [u8]) -> Result<(), XuError> {
        let failed = |error: io::Error| XuError(format!("extension unit: {error}"));
        let unit = self.entities.extension_unit;
        if request == SET_CUR {
            set(self.control, &self.entities, unit, selector, data).map_err(failed)
        } else {
            let read = self
                .control
                .control_in(
                    CLASS_INTERFACE_IN,
                    GET_CUR,
                    u16::from(selector) << 8,
                    index(unit, self.entities.interface),
                    data,
                )
                .map_err(failed)?;
            if read != data.len() {
                return Err(XuError(format!(
                    "extension unit answered {read} of {} bytes",
                    data.len()
                )));
            }
            Ok(())
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::collections::BTreeMap;

    /// (bmRequestType, bRequest, wValue, wIndex, data out).
    pub(crate) type Request = (u8, u8, u16, u16, Vec<u8>);

    /// A camera's control endpoint: SET_CUR stores, GET_CUR answers what was stored.
    #[derive(Default)]
    pub(crate) struct Controls {
        pub(crate) state: RefCell<BTreeMap<(u16, u16), Vec<u8>>>,
        pub(crate) log: RefCell<Vec<Request>>,
        pub(crate) hold_auto: bool,
        hold_white_balance_off: bool,
        hold_saturation: Option<i16>,
    }

    impl Control for Controls {
        fn control_in(
            &self,
            request_type: u8,
            request: u8,
            value: u16,
            index: u16,
            data: &mut [u8],
        ) -> io::Result<usize> {
            self.log
                .borrow_mut()
                .push((request_type, request, value, index, Vec::new()));
            let state = self.state.borrow();
            let stored = state
                .get(&(value, index))
                .ok_or_else(|| io::Error::from(io::ErrorKind::BrokenPipe))?;
            let mut stored = stored.clone();
            if self.hold_auto && value == u16::from(CT_AE_MODE_CONTROL) << 8 {
                stored = vec![0x08];
            }
            if self.hold_white_balance_off
                && value == u16::from(PU_WHITE_BALANCE_TEMPERATURE_AUTO_CONTROL) << 8
            {
                stored = vec![0];
            }
            if let Some(saturation) = self.hold_saturation
                && value == u16::from(PU_SATURATION_CONTROL) << 8
            {
                stored = saturation.to_le_bytes().to_vec();
            }
            data[..stored.len()].copy_from_slice(&stored);
            Ok(stored.len())
        }

        fn control_out(
            &self,
            request_type: u8,
            request: u8,
            value: u16,
            index: u16,
            data: &[u8],
        ) -> io::Result<()> {
            self.log
                .borrow_mut()
                .push((request_type, request, value, index, data.to_vec()));
            self.state
                .borrow_mut()
                .insert((value, index), data.to_vec());
            Ok(())
        }
    }

    const CONTROLS: ExposureConfig = ExposureConfig {
        start: Setting {
            exposure_100us: 70,
            gain: 0,
        },
        min: Setting {
            exposure_100us: 10,
            gain: 0,
        },
        max: Setting {
            exposure_100us: 70,
            gain: 100,
        },
    };

    const ENTITIES: Entities = Entities {
        interface: 0,
        camera_terminal: 1,
        processing_unit: 2,
        extension_unit: 3,
    };

    #[test]
    fn exposure_requests_address_the_spec_entities_and_are_read_back() {
        let controls = Controls::default();
        let held = apply_exposure(&controls, &ENTITIES, CONTROLS, CONTROLS.start, true).unwrap();
        assert_eq!(held, CONTROLS.start);
        let log = controls.log.borrow();
        assert_eq!(log[0], (0x21, 0x01, 0x0200, 0x0100, vec![0x01]));
        assert_eq!(log[1], (0x21, 0x01, 0x0400, 0x0100, vec![70, 0, 0, 0]));
        assert_eq!(log[2], (0x21, 0x01, 0x0400, 0x0200, vec![0, 0]));
        assert!(
            log[3..]
                .iter()
                .all(|entry| entry.0 == 0xa1 && entry.1 == 0x81)
        );
    }

    #[test]
    fn firmware_white_balance_readback_follows_the_manual_exposure_setup() {
        let controls = Controls::default();
        let held = apply_capture_controls(&controls, &ENTITIES, CONTROLS).unwrap();
        assert_eq!(held.exposure, CONTROLS.start);
        assert_eq!(held.auto_white_balance, Ok(()));
        assert_eq!(held.colour, Ok(()));
        let log = controls.log.borrow();
        assert_eq!(log.len(), 8 + 2 * FLEET_COLOUR.len());
        assert_eq!(log[0], (0x21, SET_CUR, 0x0b00, 0x0200, vec![1]));
        assert_eq!(log[1], (0x21, SET_CUR, 0x0200, 0x0100, vec![1]));
        // The colour set follows exposure, each a 2-byte little-endian processing-unit write.
        assert_eq!(log[7], (0x21, SET_CUR, 0x0200, 0x0200, vec![0, 0]));
        assert_eq!(log[8], (0x21, SET_CUR, 0x0300, 0x0200, vec![28, 0]));
        assert_eq!(log[9], (0x21, SET_CUR, 0x0700, 0x0200, vec![76, 0]));
        assert_eq!(log[11], (0x21, SET_CUR, 0x0900, 0x0200, vec![100, 0]));
        // Every read-back comes after the last write.
        let last_write = log.iter().rposition(|entry| entry.1 == SET_CUR).unwrap();
        assert_eq!(log[last_write + 1], (0xa1, GET_CUR, 0x0b00, 0x0200, vec![]));
        assert!(log[last_write + 1..].iter().all(|entry| entry.1 == GET_CUR));
    }

    #[test]
    fn firmware_white_balance_requires_enabled_readback() {
        let controls = Controls {
            hold_white_balance_off: true,
            ..Controls::default()
        };
        let held = apply_capture_controls(&controls, &ENTITIES, CONTROLS).unwrap();
        assert_eq!(held.exposure, CONTROLS.start);
        assert_eq!(
            held.auto_white_balance,
            Err("expected auto white balance 1, read back 0".to_owned())
        );
        assert_eq!(held.colour, Ok(()));
    }

    #[test]
    fn a_colour_control_the_camera_does_not_hold_is_named_without_stopping_capture() {
        let controls = Controls {
            hold_saturation: Some(60),
            ..Controls::default()
        };
        let held = apply_capture_controls(&controls, &ENTITIES, CONTROLS).unwrap();
        assert_eq!(held.exposure, CONTROLS.start);
        assert_eq!(held.auto_white_balance, Ok(()));
        assert_eq!(
            held.colour,
            Err("saturation expected 76, read back 60".to_owned())
        );
    }

    #[test]
    fn out_of_contract_settings_and_a_camera_left_in_auto_are_refused() {
        let controls = Controls::default();
        for setting in [
            Setting {
                exposure_100us: 71,
                gain: 0,
            },
            Setting {
                exposure_100us: 70,
                gain: 101,
            },
        ] {
            assert!(apply_exposure(&controls, &ENTITIES, CONTROLS, setting, true).is_err());
            let invalid_start = ExposureConfig {
                start: setting,
                ..CONTROLS
            };
            assert!(apply_capture_controls(&controls, &ENTITIES, invalid_start).is_err());
        }
        assert!(
            controls.log.borrow().is_empty(),
            "nothing reaches the camera"
        );
        let stubborn = Controls {
            hold_auto: true,
            ..Controls::default()
        };
        let error =
            apply_exposure(&stubborn, &ENTITIES, CONTROLS, CONTROLS.start, true).unwrap_err();
        assert!(error.contains("manual"), "{error}");
    }

    #[test]
    fn caller_supplied_limits_are_checked_before_device_io() {
        let controls = Controls::default();
        let bounded = ExposureConfig {
            min: Setting {
                exposure_100us: 20,
                gain: 10,
            },
            max: Setting {
                exposure_100us: 30,
                gain: 20,
            },
            start: Setting {
                exposure_100us: 25,
                gain: 15,
            },
        };
        for setting in [
            Setting {
                exposure_100us: 19,
                gain: 15,
            },
            Setting {
                exposure_100us: 31,
                gain: 15,
            },
            Setting {
                exposure_100us: 25,
                gain: 9,
            },
            Setting {
                exposure_100us: 25,
                gain: 21,
            },
        ] {
            assert!(apply_exposure(&controls, &ENTITIES, bounded, setting, true).is_err());
        }
        assert!(controls.log.borrow().is_empty());
        assert_eq!(
            apply_exposure(&controls, &ENTITIES, bounded, bounded.start, true).unwrap(),
            bounded.start
        );
    }

    #[test]
    fn extension_unit_queries_reach_unit_3_selector_1() {
        let controls = Controls::default();
        let xu = ExtensionUnit {
            control: &controls,
            entities: ENTITIES,
        };
        let mut bytes = [0x1f, 0x10, 0, 0xff];
        xu.query(1, SET_CUR, &mut bytes).unwrap();
        let mut read = [0; 4];
        xu.query(1, GET_CUR, &mut read).unwrap();
        assert_eq!(read, [0x1f, 0x10, 0, 0xff]);
        assert_eq!(
            controls.log.borrow()[0],
            (0x21, 0x01, 0x0100, 0x0300, bytes.to_vec())
        );
        // A SunplusIT reader's two-byte address select and one-byte data move reach the
        // same unit under their own selectors.
        let mut address = 0x2c24_u16.to_le_bytes();
        xu.query(2, SET_CUR, &mut address).unwrap();
        xu.query(3, SET_CUR, &mut [0x5a]).unwrap();
        let mut byte = [0];
        xu.query(3, GET_CUR, &mut byte).unwrap();
        assert_eq!(byte, [0x5a]);
        assert_eq!(
            controls.log.borrow()[2],
            (0x21, 0x01, 0x0200, 0x0300, address.to_vec())
        );
        assert_eq!(
            controls.log.borrow()[3],
            (0x21, 0x01, 0x0300, 0x0300, vec![0x5a])
        );
    }
}
