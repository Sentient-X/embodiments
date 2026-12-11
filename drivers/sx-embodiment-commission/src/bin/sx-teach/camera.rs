//! Offline camera helper lifecycle. Camera work runs outside the control loop.

use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, Sender, SyncSender, TryRecvError, sync_channel};
use std::time::Instant;

#[derive(Clone)]
pub(super) struct Config {
    pub helper: PathBuf,
    pub plan: PathBuf,
    pub instance: String,
    /// Keep Teach alive after torque release until the child group is reaped.
    pub session: Sender<()>,
}

pub(super) struct CameraTake {
    finish: SyncSender<(Instant, Instant)>,
    done: Receiver<Result<(), String>>,
}

impl CameraTake {
    pub fn start(config: Config, episode: &Path, digest: String) -> Result<Self, String> {
        let (ready, startup) = sync_channel(1);
        let (finish, window) = sync_channel(1);
        let (result, done) = sync_channel(1);
        let media = episode.with_extension("media");
        std::thread::Builder::new()
            .name("sx-teach-camera".into())
            .spawn(move || {
                let outcome = run(&config, &media, &digest, &ready, &window);
                let _ = result.send(outcome);
                drop(config.session);
            })
            .map_err(|error| error.to_string())?;
        match startup.recv() {
            Ok(()) => Ok(Self { finish, done }),
            Err(_) => done
                .recv()
                .unwrap_or_else(|_| Err("camera worker exited before ready".into()))
                .and(Err("camera worker did not acknowledge startup".into())),
        }
    }

    pub fn check(&self) -> Result<(), String> {
        match self.done.try_recv() {
            Err(TryRecvError::Empty) => Ok(()),
            Ok(Err(error)) => Err(error),
            Ok(Ok(())) | Err(TryRecvError::Disconnected) => {
                Err("camera recorder ended before the take was saved".into())
            }
        }
    }

    pub fn request_save(&self, first: Instant, last: Instant) -> Result<(), String> {
        self.finish
            .try_send((first, last))
            .map_err(|error| error.to_string())
    }

    /// Wait for the recorder to exit. Without a saved window first, closing the window
    /// channel here tells it the take was abandoned, so it never waits for one.
    pub fn finish(self) -> Result<(), String> {
        let Self { finish, done } = self;
        drop(finish);
        done.recv().map_err(|error| error.to_string())?
    }
}

#[cfg(target_os = "linux")]
fn run(
    config: &Config,
    media: &Path,
    digest: &str,
    ready: &SyncSender<()>,
    window: &Receiver<(Instant, Instant)>,
) -> Result<(), String> {
    use std::io::{Read, Write};
    use std::os::fd::AsFd;
    use std::os::unix::process::CommandExt as _;
    use std::process::{Command, Stdio};
    use std::time::Duration;

    use nix::poll::{PollFd, PollFlags, poll};
    use nix::sys::signal::{Signal, killpg};
    use nix::unistd::Pid;

    let clock = sx_realtime::HostMonotonic::sample().map_err(|error| error.to_string())?;
    let mut child = Command::new(&config.helper)
        .arg(&config.plan)
        .arg(&config.instance)
        .arg(media)
        .arg(digest)
        .process_group(0)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .map_err(|error| error.to_string())?;
    let outcome = (|| {
        let mut stdout = child.stdout.take().ok_or("missing camera stdout")?;
        let mut fds = [PollFd::new(stdout.as_fd(), PollFlags::POLLIN)];
        if poll(&mut fds, 15_000_u16).map_err(|error| error.to_string())? == 0 {
            return Err("camera recorder did not become ready within 15 seconds".to_owned());
        }
        let mut ack = [0];
        stdout
            .read_exact(&mut ack)
            .map_err(|error| error.to_string())?;
        let views = u64::from(ack[0]);
        if views == 0 {
            return Err("invalid camera readiness acknowledgement".to_owned());
        }
        ready.send(()).map_err(|error| error.to_string())?;
        let mut stdin = child.stdin.take().ok_or("missing camera stdin")?;
        loop {
            match window.recv_timeout(Duration::from_millis(20)) {
                Ok((first, last)) => {
                    let first = clock.at(first).ok_or("first joint time overflow")?;
                    let last = clock.at(last).ok_or("last joint time overflow")?;
                    writeln!(stdin, "{first} {last} {}", clock.bracket_ns())
                        .map_err(|error| error.to_string())?;
                    break;
                }
                Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => break,
                Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                    if let Some(status) = child.try_wait().map_err(|error| error.to_string())? {
                        return Err(format!(
                            "camera recorder exited during recording with {status}"
                        ));
                    }
                }
            }
        }
        drop(stdin);
        // The station recorder gives each view 20 seconds to drain. Leave
        // additional time for startup, frame queues and source teardown.
        let deadline = Instant::now() + Duration::from_secs(25 * views + 30);
        loop {
            if let Some(status) = child.try_wait().map_err(|error| error.to_string())? {
                return if status.success() {
                    Ok(())
                } else {
                    Err(format!("camera recorder exited with {status}"))
                };
            }
            if Instant::now() >= deadline {
                return Err("camera recorder exceeded its drain budget".into());
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    })();
    if outcome.is_err() {
        if let Ok(pid) = i32::try_from(child.id()) {
            let _ = killpg(Pid::from_raw(pid), Signal::SIGKILL);
        }
        let _ = child.kill();
        let _ = child.wait();
    }
    outcome
}

#[cfg(not(target_os = "linux"))]
fn run(
    config: &Config,
    _media: &Path,
    _digest: &str,
    _ready: &SyncSender<()>,
    _window: &Receiver<(Instant, Instant)>,
) -> Result<(), String> {
    let _ = (&config.helper, &config.plan, &config.instance);
    Err("Teach camera capture requires Linux".into())
}
