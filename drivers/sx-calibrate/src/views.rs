//! A capture on disk: the views a session took, each with the joint angles the body reported
//! and one image per camera, beside the cameras' lenses.
//!
//! ```text
//! <capture>/cameras.json                 {"<camera>": {width, height, fx, fy, cx, cy, coeffs}}
//! <capture>/<NNN>.json                   {"position": {"<joint>": rad, ...}, ...}
//! <capture>/<NNN>.<camera>.png           8-bit grey or colour
//! ```

use std::collections::BTreeMap;
use std::fs::File;
use std::path::{Path, PathBuf};

use serde::Deserialize;
use sx_jaw::lens::Lens;

use crate::board::Grey;

#[derive(Deserialize)]
struct CameraRecord {
    width: u32,
    height: u32,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    coeffs: Vec<f64>,
}

#[derive(Deserialize)]
struct ViewRecord {
    position: BTreeMap<String, f64>,
}

/// One view: where the joints were and which cameras have an image of it.
#[derive(Clone, Debug)]
pub struct View {
    pub index: usize,
    pub position: BTreeMap<String, f64>,
    pub images: BTreeMap<String, PathBuf>,
}

/// A capture directory, read.
#[derive(Clone, Debug)]
pub struct Capture {
    pub lenses: BTreeMap<String, Lens>,
    pub views: Vec<View>,
}

fn read(path: &Path) -> Result<String, String> {
    std::fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))
}

impl Capture {
    /// Read `directory`.
    ///
    /// # Errors
    ///
    /// A missing or malformed `cameras.json` or view record, and a lens the layer refuses.
    pub fn open(directory: &Path) -> Result<Self, String> {
        let records: BTreeMap<String, CameraRecord> =
            serde_json::from_str(&read(&directory.join("cameras.json"))?)
                .map_err(|error| format!("cameras.json: {error}"))?;
        let mut lenses = BTreeMap::new();
        for (name, record) in records {
            // A RealSense colour stream's five coefficients, read as OpenCV reads them.
            let lens = Lens::new(
                record.width,
                record.height,
                [
                    record.fx, 0.0, record.cx, 0.0, record.fy, record.cy, 0.0, 0.0, 1.0,
                ],
                "plumb_bob",
                &record.coeffs,
            )
            .map_err(|error| format!("{name}: {error}"))?;
            lenses.insert(name, lens);
        }
        let mut views = Vec::new();
        for index in 0.. {
            let record = directory.join(format!("{index:03}.json"));
            if !record.exists() {
                break;
            }
            let view: ViewRecord = serde_json::from_str(&read(&record)?)
                .map_err(|error| format!("{}: {error}", record.display()))?;
            let images = lenses
                .keys()
                .map(|camera| {
                    (
                        camera.clone(),
                        directory.join(format!("{index:03}.{camera}.png")),
                    )
                })
                .filter(|(_, path)| path.exists())
                .collect();
            views.push(View {
                index,
                position: view.position,
                images,
            });
        }
        if views.is_empty() {
            return Err(format!("{} holds no view", directory.display()));
        }
        Ok(Self { lenses, views })
    }
}

/// A PNG as grey, colour weighted as OpenCV weights it.
///
/// # Errors
///
/// A file that is not an 8-bit grey, grey-alpha, RGB or RGBA PNG.
pub fn grey(path: &Path) -> Result<Grey, String> {
    let named = |error: &dyn std::fmt::Display| format!("{}: {error}", path.display());
    let file = File::open(path).map_err(|error| named(&error))?;
    let mut decoder = png::Decoder::new(std::io::BufReader::new(file));
    decoder.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut reader = decoder.read_info().map_err(|error| named(&error))?;
    let size = reader
        .output_buffer_size()
        .ok_or_else(|| named(&"too large"))?;
    let mut buffer = vec![0; size];
    let info = reader
        .next_frame(&mut buffer)
        .map_err(|error| named(&error))?;
    let (width, height) = (info.width as usize, info.height as usize);
    let channels = info.color_type.samples();
    let pixels = buffer[..info.buffer_size()].chunks_exact(channels);
    let data: Vec<u8> = match channels {
        1 | 2 => pixels.map(|p| p[0]).collect(),
        3 | 4 => pixels
            .map(|p| {
                (0.299 * f64::from(p[0]) + 0.587 * f64::from(p[1]) + 0.114 * f64::from(p[2]))
                    .round() as u8
            })
            .collect(),
        _ => return Err(named(&"an unsupported pixel layout")),
    };
    if data.len() != width * height {
        return Err(named(&"a short image"));
    }
    Ok(Grey {
        width,
        height,
        data,
    })
}
