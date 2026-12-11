//! Replay evidence is written off the motor thread. A slow disk can lose
//! diagnostic samples; the footer counts them so the report cannot hide gaps.

use std::fs::{self, File, OpenOptions};
use std::io::{self, BufWriter, Write as _};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
use std::sync::{Arc, OnceLock};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use serde_json::{Value, json};
use sx_embodiment_commission::teach::ReplayFrame;

struct End {
    reason: Option<String>,
    elapsed_s: f64,
    dropped: usize,
}

struct Run {
    take: PathBuf,
    rate: f64,
    nominal_s: f64,
    approach_s: Option<f64>,
    rows: Receiver<ReplayFrame>,
    end: Arc<OnceLock<End>>,
}

struct Active {
    rows: SyncSender<ReplayFrame>,
    end: Arc<OnceLock<End>>,
    began: Instant,
    dropped: usize,
}

pub(super) struct Reporter {
    runs: SyncSender<Run>,
    active: Option<Active>,
}

impl Reporter {
    pub fn spawn(
        out_dir: PathBuf,
        joints: Vec<String>,
        notices: SyncSender<String>,
    ) -> io::Result<Self> {
        let (runs, incoming) = sync_channel::<Run>(1);
        std::thread::Builder::new()
            .name("sx-teach-replay-report".to_owned())
            .spawn(move || {
                while let Ok(run) = incoming.recv() {
                    let result = write_run(&out_dir, &joints, run);
                    let message = match result {
                        Ok(path) => format!("Replay report saved to {}", path.display()),
                        Err(error) => format!("Replay report could not be saved: {error}"),
                    };
                    let _ = notices.try_send(message);
                }
            })?;
        Ok(Self { runs, active: None })
    }

    pub fn begin(
        &mut self,
        take: PathBuf,
        rate: f64,
        nominal_s: f64,
        approach_s: Option<f64>,
    ) -> bool {
        let (rows, incoming) = sync_channel(128);
        let end = Arc::new(OnceLock::new());
        let run = Run {
            take,
            rate,
            nominal_s,
            approach_s,
            rows: incoming,
            end: Arc::clone(&end),
        };
        if self.runs.try_send(run).is_err() {
            return false;
        }
        self.active = Some(Active {
            rows,
            end,
            began: Instant::now(),
            dropped: 0,
        });
        true
    }

    pub fn sample(&mut self, frame: ReplayFrame) {
        if let Some(active) = &mut self.active {
            active.began = frame.started_at;
            if active.rows.try_send(frame).is_err() {
                active.dropped += 1;
            }
        }
    }

    pub fn finish(&mut self, reason: impl FnOnce() -> Option<String>) {
        if let Some(active) = self.active.take() {
            let _ = active.end.set(End {
                reason: reason(),
                elapsed_s: active.began.elapsed().as_secs_f64(),
                dropped: active.dropped,
            });
        }
    }
}

#[derive(Clone, Copy, Default)]
struct ErrorStats {
    count: u32,
    total_squared: f64,
    peak: f64,
}

impl ErrorStats {
    fn add(&mut self, error: f64) {
        if error.is_finite() {
            self.count += 1;
            self.total_squared += error * error;
            self.peak = self.peak.max(error.abs());
        }
    }

    fn summary(self) -> Value {
        json!({
            "samples": self.count,
            "rms_rad": (self.count != 0).then(|| (self.total_squared / f64::from(self.count)).sqrt()),
            "peak_rad": (self.count != 0).then_some(self.peak),
        })
    }
}

fn line(out: &mut impl io::Write, document: &Value) -> io::Result<()> {
    serde_json::to_writer(&mut *out, document)?;
    out.write_all(b"\n")
}

fn write_run(out_dir: &Path, joints: &[String], run: Run) -> io::Result<PathBuf> {
    let id = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(io::Error::other)?
        .as_nanos();
    let take_name = run
        .take
        .file_name()
        .ok_or_else(|| io::Error::other("take name is missing"))?;
    let mut name = take_name.to_os_string();
    name.push(format!(".replay-{id}.jsonl"));
    let path = out_dir.join(name);
    let partial = path.with_extension("partial");
    let mut out = BufWriter::new(
        OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&partial)?,
    );
    line(
        &mut out,
        &json!({
            "type": "header", "schema": "sx.teach-replay-report/v1", "take": take_name.to_string_lossy(),
            "rate": run.rate, "nominal_playback_s": run.nominal_s, "approach_s": run.approach_s,
            "joints": joints,
        }),
    )?;
    let width = joints.len();
    let mut target_error = vec![ErrorStats::default(); width];
    let mut command_error = vec![ErrorStats::default(); width];
    let mut limited = vec![ErrorStats::default(); width];
    let mut final_target_s = None;
    for row in run.rows {
        if final_target_s.is_none() {
            for i in 0..width {
                target_error[i].add(row.measured[i] - row.target[i]);
                command_error[i].add(row.measured[i] - row.commanded[i]);
                limited[i].add(row.commanded[i] - row.target[i]);
            }
        }
        if row.final_target {
            final_target_s.get_or_insert(row.elapsed_s);
        }
        line(
            &mut out,
            &json!({
                "type": "sample", "target_elapsed_s": row.elapsed_s,
                "feedback_elapsed_s": row.feedback_elapsed_s, "final_target": row.final_target,
                "target_rad": &row.target[..width], "commanded_rad": &row.commanded[..width],
                "measured_rad": &row.measured[..width],
            }),
        )?;
    }
    let stats: Vec<_> = joints
        .iter()
        .enumerate()
        .map(|(i, joint)| {
            json!({
                "joint": joint, "tracking_error": target_error[i].summary(),
                "measurement_minus_command": command_error[i].summary(),
                "command_minus_target": limited[i].summary(),
            })
        })
        .collect();
    let end = run.end.get();
    let reason = end.map_or(Some("report interrupted before replay ended"), |end| {
        end.reason.as_deref()
    });
    line(
        &mut out,
        &json!({
            "type": "summary", "stopped_reason": reason, "elapsed_s": end.map(|end| end.elapsed_s),
            "final_target_s": final_target_s,
            "final_settling_s": end.zip(final_target_s).map(|(end, done)| (end.elapsed_s - done).max(0.0)),
            "dropped_samples": end.map(|end| end.dropped), "joints": stats,
        }),
    )?;
    out.flush()?;
    out.get_ref().sync_all()?;
    fs::hard_link(&partial, &path)?;
    fs::remove_file(&partial)?;
    File::open(out_dir)?.sync_all()?;
    Ok(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sx_embodiment_commission::teach_episode::MAX_AXES;

    #[test]
    fn stopped_replay_preserves_targets_commands_feedback_and_reason() {
        let directory =
            std::env::temp_dir().join(format!("sx-replay-report-{}", std::process::id()));
        fs::create_dir(&directory).unwrap();
        let (notices, received) = sync_channel(2);
        let mut reporter =
            Reporter::spawn(directory.clone(), vec!["elbow".to_owned()], notices).unwrap();
        assert!(reporter.begin("take.jsonl".into(), 1.25, 0.8, Some(0.5)));
        reporter.sample(ReplayFrame {
            started_at: Instant::now(),
            elapsed_s: 0.2,
            feedback_elapsed_s: 0.21,
            final_target: false,
            target: [0.4; MAX_AXES],
            commanded: [0.3; MAX_AXES],
            measured: [0.25; MAX_AXES],
        });
        reporter.finish(|| Some("operator Stop".to_owned()));
        let notice = received
            .recv_timeout(std::time::Duration::from_secs(2))
            .unwrap();
        assert!(notice.contains("Replay report saved"), "{notice}");
        let path = fs::read_dir(&directory)
            .unwrap()
            .next()
            .unwrap()
            .unwrap()
            .path();
        let rows: Vec<Value> = fs::read_to_string(path)
            .unwrap()
            .lines()
            .map(|row| serde_json::from_str(row).unwrap())
            .collect();
        assert_eq!(rows.len(), 3);
        assert_eq!(rows[0]["rate"], 1.25);
        assert_eq!(rows[1]["commanded_rad"][0], 0.3);
        assert_eq!(rows[1]["measured_rad"][0], 0.25);
        assert_eq!(rows[2]["stopped_reason"], "operator Stop");
        assert_eq!(rows[2]["dropped_samples"], 0);
        assert!(rows[2]["final_target_s"].is_null());
        let error = rows[2]["joints"][0]["tracking_error"]["rms_rad"]
            .as_f64()
            .unwrap();
        assert!((error - 0.15).abs() < 1e-12);
        fs::remove_dir_all(directory).unwrap();
    }
}
