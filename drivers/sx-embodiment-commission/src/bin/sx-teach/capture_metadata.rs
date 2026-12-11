//! Capture provenance and the operator's disposition of completed video takes.

use std::fs::{self, File, OpenOptions};
use std::io::{self, Read as _, Write as _};
use std::path::{Path, PathBuf};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use serde_json::Value;
use sha2::{Digest as _, Sha256};

pub(super) struct Collection {
    pub context: Context,
    pub review_before_upload: bool,
}

#[derive(Clone, Copy)]
pub(super) enum Review {
    Inspect,
    Accept,
    Reject,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Context {
    schema: String,
    project_id: String,
    task_id: String,
    instruction: String,
    operator_id: String,
    operator_name: String,
    station_id: String,
    station_name: String,
    embodiment_id: String,
    description_sha256: String,
}

impl Context {
    pub fn load(path: &Path, robot_description: &str) -> Result<Self, String> {
        let mut bytes = Vec::new();
        File::open(path)
            .and_then(|file| file.take(16_385).read_to_end(&mut bytes))
            .map_err(|error| format!("{}: {error}", path.display()))?;
        if bytes.len() > 16_384 {
            return Err("Teach capture context exceeds 16 KiB".into());
        }
        let context: Self = serde_json::from_slice(&bytes)
            .map_err(|error| format!("{}: {error}", path.display()))?;
        let fields = [
            (&context.project_id, 36),
            (&context.task_id, 36),
            (&context.instruction, 4_000),
            (&context.operator_id, 256),
            (&context.operator_name, 256),
            (&context.station_id, 128),
            (&context.station_name, 256),
            (&context.embodiment_id, 64),
        ];
        if context.schema != "sx.teach-capture-context/v1"
            || !is_identity(&context.project_id)
            || !is_identity(&context.task_id)
            || context.embodiment_id.len() != 64
            || !context.embodiment_id.bytes().all(is_hex)
            || fields.iter().any(|(value, limit)| {
                value.is_empty() || value.trim() != *value || value.chars().count() > *limit
            })
        {
            return Err(
                "Invalid Teach capture context. Create it with teach_collection context.".into(),
            );
        }
        if context.description_sha256 != robot_description {
            return Err("Teach capture context names a different robot description".into());
        }
        Ok(context)
    }
}

fn is_hex(byte: u8) -> bool {
    matches!(byte, b'0'..=b'9' | b'a'..=b'f')
}

fn is_identity(value: &str) -> bool {
    value.len() == 36
        && value.bytes().enumerate().all(|(index, byte)| {
            if matches!(index, 8 | 13 | 18 | 23) {
                byte == b'-'
            } else {
                is_hex(byte)
            }
        })
}

/// Wall time estimated at the first measured host sample, separate from monotonic replay.
pub(super) fn started_at_ns(sample: Instant) -> Option<u64> {
    let wall = SystemTime::now().checked_sub(Instant::now().saturating_duration_since(sample))?;
    u64::try_from(wall.duration_since(UNIX_EPOCH).ok()?.as_nanos()).ok()
}

fn take_digest(take: &Path) -> io::Result<String> {
    let mut hash = Sha256::new();
    io::copy(&mut File::open(take)?, &mut hash)?;
    Ok(format!("{:x}", hash.finalize()))
}

pub(super) fn save(
    take: &Path,
    collection: &Collection,
    configuration_sha256: &str,
    started_at_unix_ns: u64,
) -> Result<PathBuf, String> {
    let publish = || -> Result<PathBuf, Box<dyn std::error::Error>> {
        if take
            .canonicalize()?
            .components()
            .any(|part| part.as_os_str() == "raw")
        {
            return Err("store Teach queue metadata outside raw custody".into());
        }
        let source_sha256 = take_digest(take)?;
        let mut document = serde_json::json!({
            "schema": "sx.teach-capture/v1",
            "context": collection.context,
            "configuration_sha256": configuration_sha256,
            "source_sha256": source_sha256,
            "started_at_unix_ns": started_at_unix_ns,
        });
        if collection.review_before_upload {
            document["media_sha256"] = media_digest(take, configuration_sha256)?.into();
        }
        let destination = take.with_extension(if collection.review_before_upload {
            "review.json"
        } else {
            "capture.json"
        });
        let partial = take.with_extension("capture.partial");
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&partial)?;
        let written = (|| -> Result<(), Box<dyn std::error::Error>> {
            serde_json::to_writer(&mut file, &document)?;
            file.write_all(b"\n")?;
            file.sync_all()?;
            fs::hard_link(&partial, &destination)?;
            Ok(())
        })();
        fs::remove_file(&partial)?;
        written?;
        File::open(destination.parent().unwrap_or_else(|| Path::new(".")))?.sync_all()?;
        Ok(destination)
    };
    publish().map_err(|error| error.to_string())
}

fn read_document(path: &Path) -> Result<Value, Box<dyn std::error::Error>> {
    if !fs::symlink_metadata(path)?.is_file() {
        return Err(format!("expected a regular review document at {}", path.display()).into());
    }
    let mut bytes = Vec::new();
    File::open(path)?.take(65_537).read_to_end(&mut bytes)?;
    if bytes.len() > 65_536 {
        return Err(format!("oversized review document at {}", path.display()).into());
    }
    Ok(serde_json::from_slice(&bytes)?)
}

fn media_digest(take: &Path, configuration: &str) -> Result<String, Box<dyn std::error::Error>> {
    let media = take.with_extension("media");
    if !fs::symlink_metadata(&media)?.is_dir() || media.join("aborted").try_exists()? {
        return Err("take has no completed camera recording".into());
    }
    let window = read_document(&media.join("teach-window.json"))?;
    let manifest = read_document(&media.join("manifest.json"))?;
    if window["schema"] != "sx.teach-camera-window/v1"
        || window["configuration_sha256"] != configuration
        || manifest["schema"] != "sx.station-session-media/v1"
        || manifest["closed"] != true
    {
        return Err("take has no matching camera seal".into());
    }
    let cameras = manifest["cameras"]
        .as_array()
        .filter(|rows| !rows.is_empty())
        .ok_or("camera seal has no recorded views")?;
    let mut hash = Sha256::new();
    // The offline exporter verifies this same ordered list of raw file digests.
    hash.update(take_digest(&media.join("teach-window.json"))?);
    hash.update(take_digest(&media.join("manifest.json"))?);
    for camera in cameras {
        let name = camera["camera"]
            .as_str()
            .filter(|name| !name.is_empty() && !name.contains(['/', '\\']))
            .ok_or("invalid camera name in seal")?;
        if camera["frames_encoded"].as_u64().unwrap_or_default() < 2 || !camera["error"].is_null() {
            return Err(format!("camera {name} did not complete").into());
        }
        for suffix in ["camera_info", "compressed"] {
            let path = media.join(format!("{name}.{suffix}.mcap"));
            let stat = fs::symlink_metadata(&path)?;
            if !stat.is_file() || stat.len() == 0 {
                return Err(format!("missing camera journal {}", path.display()).into());
            }
            hash.update(take_digest(&path)?);
        }
    }
    Ok(format!("{:x}", hash.finalize()))
}

/// The existing sync scans only `*.capture.json`. Move the same provenance
/// document exactly once, after a decision, so there is never a partial upload marker.
pub(super) fn review(take: &Path, decision: Review) -> Result<String, String> {
    let apply = || -> Result<String, Box<dyn std::error::Error>> {
        if take.extension().and_then(|ext| ext.to_str()) != Some("jsonl")
            || !fs::symlink_metadata(take)?.is_file()
        {
            return Err("supply the saved .jsonl take".into());
        }
        let take = take.canonicalize()?;
        if take.components().any(|part| part.as_os_str() == "raw") {
            return Err("review takes outside raw custody".into());
        }
        let parent = File::open(take.parent().ok_or("take has no parent directory")?)?;
        parent.lock()?;
        let pending = take.with_extension("review.json");
        let accepted = take.with_extension("capture.json");
        let rejected = take.with_extension("rejected.json");
        if accepted.try_exists()? {
            parent.sync_all()?;
            return match decision {
                Review::Reject => Err("this take is already accepted".into()),
                _ => Ok(format!("Accepted for upload. {}", take.display())),
            };
        }
        if rejected.try_exists()? {
            parent.sync_all()?;
            return match decision {
                Review::Accept => Err("this take was rejected".into()),
                _ => Ok(format!(
                    "Rejected. Local files retained. {}",
                    take.display()
                )),
            };
        }
        let document = read_document(&pending).map_err(|error| {
            format!(
                "no completed take awaiting review at {} ({error})",
                take.display()
            )
        })?;
        match decision {
            Review::Inspect => Ok(format!(
                "Awaiting review. {}\nTask {}\nOperator {}\nStation {}",
                take.display(),
                document["context"]["task_id"],
                document["context"]["operator_name"],
                document["context"]["station_name"],
            )),
            Review::Accept => {
                let configuration = document["configuration_sha256"]
                    .as_str()
                    .ok_or("review has no configuration digest")?;
                if document["schema"] != "sx.teach-capture/v1"
                    || document["source_sha256"] != take_digest(&take)?
                    || document["media_sha256"] != media_digest(&take, configuration)?
                {
                    return Err("take or camera seal differs from the saved review".into());
                }
                fs::rename(&pending, &accepted)?;
                parent.sync_all()?;
                Ok(format!("Accepted for upload. {}", take.display()))
            }
            Review::Reject => {
                fs::rename(&pending, &rejected)?;
                parent.sync_all()?;
                Ok(format!(
                    "Rejected. Local files retained. {}",
                    take.display()
                ))
            }
        }
    };
    apply().map_err(|error| error.to_string())
}
