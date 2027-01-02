//! A planned RealSense track captured from recorded framesets, no hardware.

use std::time::{Duration, Instant, UNIX_EPOCH};

use sx_embodiment_drivers::{CaptureError, FrameSource, MediaPlan, Track};
use sx_realsense::clock::HostSample;
use sx_realsense::recorded::RecordedDevice;
use sx_realsense::{
    CaptureRequest, Emitter, Pixels, RawFrame, RealSenseSource, RequestError, Stream,
    TimestampDomain,
};

const PLANS: &str = include_str!("fixtures/media-plans.json");
const NOMINAL: &str = include_str!("../../sx-embodiment-drivers/tests/fixtures/media-plans.json");
const EPOCH_MS: f64 = 1_760_000_000_000.0;

fn document(fixtures: &str, key: &str) -> serde_json::Value {
    let all: serde_json::Value = serde_json::from_str(fixtures).expect("fixtures");
    all[key].clone()
}

fn track(value: &serde_json::Value) -> Track {
    let text = value.to_string();
    let instance = value["instance"].as_str().expect("instance").to_owned();
    MediaPlan::parse(&text, &instance).expect("plan").tracks[0].clone()
}

fn frame(stream: Stream, number: u64, at_ms: f64, (width, height): (u32, u32)) -> RawFrame {
    let pixels = if stream.is_infrared() {
        Pixels::Y8 {
            stride: width as usize,
            data: vec![200; width as usize * height as usize],
        }
    } else {
        Pixels::Rgb8 {
            stride: width as usize * 3,
            data: vec![255; width as usize * height as usize * 3],
        }
    };
    RawFrame {
        stream,
        number,
        timestamp_ms: at_ms,
        domain: TimestampDomain::GlobalTime,
        emitter_lit: stream.is_infrared().then_some(false),
        width,
        height,
        pixels,
    }
}

/// A host clock that reads 30 ms after each exposure the replay holds.
fn clock(start: Instant) -> Box<dyn FnMut() -> HostSample + Send> {
    let mut n = 0_u32;
    Box::new(move || {
        n += 1;
        HostSample {
            monotonic: start + Duration::from_millis(1_000 + 40 * u64::from(n)),
            wall: UNIX_EPOCH
                + Duration::from_secs_f64((EPOCH_MS + 40.0 * f64::from(n) + 30.0) / 1e3),
        }
    })
}

#[test]
fn the_head_colour_stream_is_one_device_imager_at_its_planned_raster() {
    let request = CaptureRequest::for_track(
        &track(&document(PLANS, "humanoid-head-color")),
        Emitter::Off,
    )
    .expect("request");
    assert_eq!(request.serial, "923322071108");
    assert_eq!((request.fps, request.device_fps), (30, 30));
    assert_eq!(request.views.len(), 1);
    assert_eq!(request.views[0].stream, Stream::Color);
    assert_eq!(
        (request.views[0].width, request.views[0].height),
        (1280, 720)
    );

    let raster = (1280, 720);
    let start = Instant::now();
    let device = RecordedDevice::new([
        vec![frame(Stream::Color, 7, EPOCH_MS + 40.0, raster)],
        // The same frame again is not a new exposure.
        vec![frame(Stream::Color, 7, EPOCH_MS + 40.0, raster)],
        vec![frame(Stream::Color, 8, EPOCH_MS + 120.0, raster)],
    ]);
    let mut source = RealSenseSource::with_clock(device, request, clock(start));
    let first = source.next().expect("first");
    assert_eq!(first.views.len(), 1);
    assert!(first.views[0].is_well_formed());
    assert_eq!(first.views[0].y[0], 235);
    // Sampled 30 ms after the exposure, at monotonic start + 1040 ms.
    let age = (start + Duration::from_millis(1_040)) - first.captured.monotonic;
    assert!(age.abs_diff(Duration::from_millis(30)) < Duration::from_micros(1));
    let second = source.next().expect("second");
    assert!(second.captured.monotonic > first.captured.monotonic);
    assert_eq!(source.next(), Err(CaptureError::Ended));
}

#[test]
fn a_cell_with_a_d415_and_two_d405s_is_three_devices_each_at_its_planned_raster() {
    let plan = document(PLANS, "bimanual-piperx");
    let instance = plan["instance"].as_str().expect("instance");
    let tracks = MediaPlan::parse(&plan.to_string(), instance)
        .expect("plan")
        .tracks;
    let opened: Vec<_> = tracks
        .iter()
        .map(|track| {
            let request = CaptureRequest::for_track(track, Emitter::Off).expect("request");
            assert_eq!((request.fps, request.device_fps), (15, 15));
            assert_eq!(request.views.len(), 1);
            assert_eq!(request.views[0].stream, Stream::Color);
            assert_eq!(
                (request.views[0].width, request.views[0].height),
                (1280, 720)
            );
            (
                track.track.as_str(),
                track.views[0].model.as_str(),
                request.serial,
            )
        })
        .collect();
    assert_eq!(
        opened,
        [
            (
                "overhead_camera_color",
                "realsense_d415",
                "349222064651".to_owned()
            ),
            (
                "left_wrist_camera_color",
                "realsense_d405",
                "352122273326".to_owned()
            ),
            (
                "right_wrist_camera_color",
                "realsense_d405",
                "352122273137".to_owned()
            ),
        ]
    );
}

#[test]
fn the_infrared_pair_is_one_exposure_and_interleaving_publishes_the_dark_frames() {
    let plan = document(PLANS, "humanoid-head-infrared");
    let request = CaptureRequest::for_track(&track(&plan), Emitter::Interleaved).expect("pair");
    assert_eq!(
        request
            .views
            .iter()
            .map(|view| view.stream)
            .collect::<Vec<_>>(),
        [Stream::Infrared1, Stream::Infrared2]
    );
    assert_eq!((request.fps, request.device_fps), (60, 120));

    let raster = (848, 480);
    let pair = |number, at, lit: bool| {
        [Stream::Infrared1, Stream::Infrared2]
            .map(|stream| RawFrame {
                emitter_lit: Some(lit),
                ..frame(stream, number, at, raster)
            })
            .to_vec()
    };
    let device = RecordedDevice::new([
        pair(1, EPOCH_MS + 40.0, true),
        pair(2, EPOCH_MS + 48.0, false),
        pair(3, EPOCH_MS + 56.0, true),
    ]);
    let mut source = RealSenseSource::with_clock(device, request.clone(), clock(Instant::now()));
    let exposure = source.next().expect("the dark pair");
    assert_eq!(exposure.views.len(), 2);
    assert!(exposure.views.iter().all(|view| view.y[0] == 188));
    assert_eq!(source.next(), Err(CaptureError::Ended));

    // Two imagers of different instants are not a pair.
    let mut torn = pair(4, EPOCH_MS + 40.0, false);
    torn[1].number = 5;
    let mut source = RealSenseSource::with_clock(
        RecordedDevice::new([torn]),
        request.clone(),
        clock(Instant::now()),
    );
    assert!(matches!(source.next(), Err(CaptureError::Device(_))));

    // Imagers that disagree on the projector are not one dark exposure.
    let mut mixed = pair(7, EPOCH_MS + 40.0, false);
    mixed[1].emitter_lit = Some(true);
    let mut source = RealSenseSource::with_clock(
        RecordedDevice::new([mixed]),
        request.clone(),
        clock(Instant::now()),
    );
    assert!(matches!(source.next(), Err(CaptureError::Device(_))));

    // Interleaving without the emitter metadata cannot tell lit from dark.
    let mut blind = pair(6, EPOCH_MS + 40.0, false);
    for frame in &mut blind {
        frame.emitter_lit = None;
    }
    let mut half_blind = pair(8, EPOCH_MS + 40.0, false);
    half_blind[1].emitter_lit = None;
    for frameset in [blind, half_blind] {
        let mut source = RealSenseSource::with_clock(
            RecordedDevice::new([frameset]),
            request.clone(),
            clock(Instant::now()),
        );
        assert!(matches!(source.next(), Err(CaptureError::Device(_))));
    }
}

#[test]
fn a_frame_not_in_global_time_or_at_another_raster_is_refused() {
    let request =
        CaptureRequest::for_track(&track(&document(PLANS, "humanoid-head-color")), Emitter::On)
            .expect("request");
    // A frame number seen before, at another time, is not the same frame again.
    let mut source = RealSenseSource::with_clock(
        RecordedDevice::new([
            vec![frame(Stream::Color, 7, EPOCH_MS + 40.0, (1280, 720))],
            vec![frame(Stream::Color, 7, EPOCH_MS + 40.0005, (1280, 720))],
        ]),
        request.clone(),
        clock(Instant::now()),
    );
    source.next().expect("first");
    assert!(matches!(source.next(), Err(CaptureError::Device(_))));
    for bad in [
        RawFrame {
            domain: TimestampDomain::SystemTime,
            ..frame(Stream::Color, 1, EPOCH_MS + 40.0, (1280, 720))
        },
        frame(Stream::Color, 1, EPOCH_MS + 40.0, (640, 480)),
        frame(Stream::Infrared1, 1, EPOCH_MS + 40.0, (1280, 720)),
    ] {
        let mut source = RealSenseSource::with_clock(
            RecordedDevice::new([vec![bad]]),
            request.clone(),
            clock(Instant::now()),
        );
        assert!(matches!(source.next(), Err(CaptureError::Device(_))));
    }
}

#[test]
fn transient_clock_lead_discards_only_the_bad_frame() {
    let request = CaptureRequest::for_track(
        &track(&document(PLANS, "humanoid-head-color")),
        Emitter::Off,
    )
    .unwrap();
    let raster = (1280, 720);
    let start = Instant::now();
    let mut source = RealSenseSource::with_clock(
        RecordedDevice::new([
            vec![frame(Stream::Color, 1, EPOCH_MS + 90.0, raster)],
            vec![frame(Stream::Color, 2, EPOCH_MS + 100.0, raster)],
        ]),
        request.clone(),
        clock(start),
    );
    let good = source.next().unwrap();
    assert!(
        (good
            .captured
            .wall
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_secs_f64()
            * 1000.0
            - EPOCH_MS
            - 100.0)
            .abs()
            < 0.001
    );
    let mut elapsed = 0;
    let mut source = RealSenseSource::with_clock(
        RecordedDevice::new([
            vec![frame(Stream::Color, 1, EPOCH_MS + 100.0, raster)],
            vec![frame(Stream::Color, 2, EPOCH_MS + 5100.0, raster)],
        ]),
        request,
        Box::new(move || {
            let time = Duration::from_secs(elapsed);
            elapsed += 5;
            HostSample {
                monotonic: start + time,
                wall: UNIX_EPOCH + Duration::from_secs_f64(EPOCH_MS / 1000.0) + time,
            }
        }),
    );
    assert!(matches!(source.next(), Err(CaptureError::Device(_))));
}

#[test]
fn a_clock_lead_after_the_first_exposure_is_refused_not_discarded() {
    let request = CaptureRequest::for_track(
        &track(&document(PLANS, "humanoid-head-color")),
        Emitter::Off,
    )
    .unwrap();
    let raster = (1280, 720);
    let mut source = RealSenseSource::with_clock(
        RecordedDevice::new([
            vec![frame(Stream::Color, 1, EPOCH_MS + 40.0, raster)],
            // 50 ms past the next host sample: past the regression's uncertainty.
            vec![frame(Stream::Color, 2, EPOCH_MS + 160.0, raster)],
            vec![frame(Stream::Color, 3, EPOCH_MS + 120.0, raster)],
        ]),
        request,
        clock(Instant::now()),
    );
    source.next().expect("the settled first exposure");
    let Err(CaptureError::Device(reason)) = source.next() else {
        panic!("a lead mid-capture must stop the track");
    };
    assert!(reason.contains("leads the host clock"), "{reason}");
}

#[test]
fn a_track_that_is_not_one_realsense_exposure_is_refused() {
    // The nominal plan places no unit, so no device can be chosen.
    let nominal = track(&document(NOMINAL, "sentient-humanoid-upper-body"));
    assert!(matches!(
        CaptureRequest::for_track(&nominal, Emitter::Off),
        Err(RequestError::Unplaced { .. })
    ));
    let quest = track(&document(NOMINAL, "quest-ego-stereo"));
    assert!(matches!(
        CaptureRequest::for_track(&quest, Emitter::Off),
        Err(RequestError::NotARealSense { .. })
    ));

    let colour = document(PLANS, "humanoid-head-color");
    let edited = |path: &[&str], value: serde_json::Value| {
        let mut plan = colour.clone();
        let mut at = &mut plan["tracks"][0]["views"][0];
        for key in path {
            at = &mut at[*key];
        }
        *at = value;
        track(&plan)
    };
    for (path, value) in [
        (&["unit"][..], serde_json::json!("923322071108/infrared_1")),
        (&["unit"][..], serde_json::json!("923322071108")),
    ] {
        assert!(CaptureRequest::for_track(&edited(path, value), Emitter::Off).is_err());
    }
    assert!(matches!(
        CaptureRequest::for_track(&track(&colour), Emitter::Interleaved),
        Err(RequestError::InterleavedWithoutInfrared { .. })
    ));

    let mut swapped = document(PLANS, "humanoid-head-infrared");
    let views = swapped["tracks"][0]["views"].as_array_mut().expect("views");
    let left = views[0]["unit"].clone();
    views[0]["unit"] = views[1]["unit"].clone();
    views[1]["unit"] = left;
    assert!(matches!(
        CaptureRequest::for_track(&track(&swapped), Emitter::Off),
        Err(RequestError::NotOneExposure { .. })
    ));
}
