//! The native system packages a driver (or the station) needs on its host, at the exact version
//! per Ubuntu release and architecture, and the apt source that carries them.
//!
//! One declaration per owner, beside the code that links or runs the package:
//! `drivers/sx-realsense/host-packages.txt` (librealsense2, from RealSense's own apt
//! repository) here, `fleet/station/host-packages.txt` (`GStreamer`, from Ubuntu's archive) in
//! sx. Everything that puts the package on a computer reads that file and nothing else: the
//! station's host apply (installs and holds the pins, reports a mismatch as unmet), the
//! station's start report (what each host actually runs, to Fleet), the container builds and
//! tests (`install-host-packages.sh`) and the pin drift check (`tools/check_apt_pins.py`). A
//! version not in a declaration was never tested, so nothing installs it.
//!
//! The format is lines a shell can read without a parser, in apt's own `package=version`
//! spelling (the cloud images' `apt_packages`):
//!
//! ```text
//! # A vendor repository: name, https URI, component, and the signing key's fingerprint. Its key
//! # is `<name>.asc` beside the declaration; its suite is the host's own codename.
//! source realsense https://librealsense.realsenseai.com/Debian/apt-repo main 5381411D24E659FB18195FA5FB0B24895113F120
//! # series arch use source package=version; `ubuntu` is the host's own archive. `run` is what a
//! # host installs; `build` is added for a machine that compiles against it.
//! noble arm64 run realsense librealsense2=2.59.2-0~realsense.9377
//! ```
//!
//! Every token is plain (no shell or apt syntax), so root may pass a pin to `apt-get` as one
//! argument; a declaration is compiled into the signed binary, never read as data from the robot.

use std::fmt;

/// What a pin is for: what a host runs, or also what a build compiles against.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum PackageUse {
    /// Installed on every host that needs the owner's feature.
    Run,
    /// Installed only where the owner's code is compiled (headers, pkg-config files).
    Build,
}

/// The apt source a pin comes from.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PackageSource {
    /// The host's own Ubuntu archive, as its `sources.list` already names it.
    Ubuntu,
    /// A vendor repository the declaration names.
    Vendor(String),
}

/// One package at one exact version for one Ubuntu release and architecture.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PackagePin {
    /// The Ubuntu codename (`noble`).
    pub series: String,
    /// The Debian architecture (`arm64`, `amd64`).
    pub arch: String,
    pub usage: PackageUse,
    pub source: PackageSource,
    pub package: String,
    pub version: String,
}

impl PackagePin {
    /// `package=version`, the one argument `apt-get install` takes for it.
    #[must_use]
    pub fn apt_argument(&self) -> String {
        format!("{}={}", self.package, self.version)
    }
}

/// A vendor apt repository: `deb [signed-by=<key>] <uri> <codename> <component>`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct VendorSource {
    pub name: String,
    pub uri: String,
    pub component: String,
    /// The repository signing key's full fingerprint (40 upper-case hex digits).
    pub fingerprint: String,
    /// The ASCII-armoured public key, compiled in beside the declaration.
    pub key: &'static str,
}

/// One owner's declaration, parsed.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct HostPackages {
    /// Who owns it, as a person would look for it (`sx-realsense`, `fleet/station`).
    pub owner: &'static str,
    pub sources: Vec<VendorSource>,
    pub pins: Vec<PackagePin>,
}

/// A declaration that does not parse; the line it stopped at, 1-based.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DeclarationError {
    pub owner: &'static str,
    pub line: usize,
    pub reason: String,
}

impl fmt::Display for DeclarationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} host-packages.txt line {}: {}",
            self.owner, self.line, self.reason
        )
    }
}

impl std::error::Error for DeclarationError {}

impl HostPackages {
    /// Parse `text`, owned by `owner`, whose vendor sources' keys are `keys` (`(name, armoured)`).
    ///
    /// # Errors
    ///
    /// Refuses a token that is not plain, an unknown use or source, a source without its key
    /// (or a key without its source), a non-https URI, a fingerprint that is not 40 hex digits,
    /// and a package pinned twice for one release and architecture.
    pub fn parse(
        owner: &'static str,
        text: &str,
        keys: &[(&'static str, &'static str)],
    ) -> Result<Self, DeclarationError> {
        let mut packages = Self {
            owner,
            sources: Vec::new(),
            pins: Vec::new(),
        };
        for (index, raw) in text.lines().enumerate() {
            let content = raw.split('#').next().unwrap_or_default().trim();
            if content.is_empty() {
                continue;
            }
            packages
                .parse_line(content, keys)
                .map_err(|reason| DeclarationError {
                    owner,
                    line: index + 1,
                    reason,
                })?;
        }
        if let Some((name, _)) = keys
            .iter()
            .find(|(name, _)| !packages.sources.iter().any(|source| source.name == *name))
        {
            return Err(DeclarationError {
                owner,
                line: 0,
                reason: format!("{name}.asc names no declared source"),
            });
        }
        Ok(packages)
    }

    fn parse_line(
        &mut self,
        content: &str,
        keys: &[(&'static str, &'static str)],
    ) -> Result<(), String> {
        let fields: Vec<&str> = content.split_whitespace().collect();
        if let Some(bad) = fields.iter().find(|field| !plain(field)) {
            return Err(format!("{bad:?} is not a plain token"));
        }
        match fields.as_slice() {
            ["source", name, uri, component, fingerprint] => {
                let source = self.parse_source(name, uri, component, fingerprint, keys)?;
                self.sources.push(source);
            }
            [series, arch, usage, source, pin] => {
                let pin = self.parse_pin(series, arch, usage, source, pin)?;
                self.pins.push(pin);
            }
            _ => {
                return Err(
                    "a line is `source <name> <uri> <component> <fingerprint>` or \
                     `<series> <arch> <run|build> <source> <package>=<version>`"
                        .to_owned(),
                );
            }
        }
        Ok(())
    }

    fn parse_source(
        &self,
        name: &str,
        uri: &str,
        component: &str,
        fingerprint: &str,
        keys: &[(&'static str, &'static str)],
    ) -> Result<VendorSource, String> {
        if name == "ubuntu" || self.sources.iter().any(|source| source.name == name) {
            return Err(format!("source {name} is declared twice"));
        }
        if !uri.starts_with("https://") {
            return Err(format!("source {name} is not https"));
        }
        if fingerprint.len() != 40
            || !fingerprint
                .bytes()
                .all(|byte| byte.is_ascii_digit() || (b'A'..=b'F').contains(&byte))
        {
            return Err(format!(
                "source {name}: a fingerprint is 40 upper-case hex digits"
            ));
        }
        let Some((_, key)) = keys.iter().find(|(key_name, _)| *key_name == name) else {
            return Err(format!("source {name} has no {name}.asc"));
        };
        if !key.contains("-----BEGIN PGP PUBLIC KEY BLOCK-----") {
            return Err(format!("{name}.asc is not an armoured key"));
        }
        Ok(VendorSource {
            name: name.to_owned(),
            uri: uri.to_owned(),
            component: component.to_owned(),
            fingerprint: fingerprint.to_owned(),
            key,
        })
    }

    fn parse_pin(
        &self,
        series: &str,
        arch: &str,
        usage: &str,
        source: &str,
        pin: &str,
    ) -> Result<PackagePin, String> {
        let usage = match usage {
            "run" => PackageUse::Run,
            "build" => PackageUse::Build,
            other => return Err(format!("use {other:?} is not run or build")),
        };
        let source = if source == "ubuntu" {
            PackageSource::Ubuntu
        } else if self.sources.iter().any(|declared| declared.name == source) {
            PackageSource::Vendor(source.to_owned())
        } else {
            return Err(format!("source {source} is not declared above"));
        };
        let Some((package, version)) = pin.split_once('=') else {
            return Err(format!("{pin} is not package=version"));
        };
        if package.is_empty() || version.is_empty() || version.contains('=') {
            return Err(format!("{pin} is not package=version"));
        }
        if self.pins.iter().any(|existing| {
            existing.series == series && existing.arch == arch && existing.package == package
        }) {
            return Err(format!("{package} is pinned twice for {series}/{arch}"));
        }
        Ok(PackagePin {
            series: series.to_owned(),
            arch: arch.to_owned(),
            usage,
            source,
            package: package.to_owned(),
            version: version.to_owned(),
        })
    }

    /// The pins a host of `series`/`arch` installs: what it runs, or with `build` also what a
    /// build compiles against. Empty when the declaration has none for that host.
    #[must_use]
    pub fn for_host(&self, series: &str, arch: &str, build: bool) -> Vec<&PackagePin> {
        self.pins
            .iter()
            .filter(|pin| pin.series == series && pin.arch == arch)
            .filter(|pin| build || pin.usage == PackageUse::Run)
            .collect()
    }

    /// Every package name the declaration pins for a running host, once, in declaration order:
    /// what a host reports it runs.
    #[must_use]
    pub fn run_packages(&self) -> Vec<&str> {
        let mut names: Vec<&str> = Vec::new();
        for pin in &self.pins {
            if pin.usage == PackageUse::Run && !names.contains(&pin.package.as_str()) {
                names.push(&pin.package);
            }
        }
        names
    }

    /// The vendor source a pin names.
    #[must_use]
    pub fn source(&self, pin: &PackagePin) -> Option<&VendorSource> {
        match &pin.source {
            PackageSource::Ubuntu => None,
            PackageSource::Vendor(name) => self.sources.iter().find(|source| &source.name == name),
        }
    }
}

/// A token safe to hand apt or a shell as one argument: letters, digits and `.+~:=_/-`.
fn plain(token: &str) -> bool {
    !token.is_empty()
        && token.len() <= 256
        && token
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || b".+~:=_/-".contains(&byte))
}

#[cfg(test)]
mod tests {
    use super::*;

    const KEY: &str =
        "-----BEGIN PGP PUBLIC KEY BLOCK-----\n\nxx\n-----END PGP PUBLIC KEY BLOCK-----\n";

    fn declaration() -> &'static str {
        "# comment\n\
         source vendor https://example.com/apt main 5381411D24E659FB18195FA5FB0B24895113F120\n\
         noble arm64 run vendor libthing=1.2-0~v.9   # trailing comment\n\
         noble arm64 build vendor libthing-dev=1.2-0~v.9\n\
         noble amd64 run ubuntu gstreamer1.0-tools=1.24.2-1ubuntu0.2\n"
    }

    #[test]
    fn a_declaration_pins_per_release_and_architecture() {
        let packages =
            HostPackages::parse("test", declaration(), &[("vendor", KEY)]).expect("parses");
        let run = packages.for_host("noble", "arm64", false);
        assert_eq!(run.len(), 1);
        assert_eq!(run[0].apt_argument(), "libthing=1.2-0~v.9");
        assert_eq!(
            packages.source(run[0]).expect("vendor").uri,
            "https://example.com/apt"
        );
        assert_eq!(packages.for_host("noble", "arm64", true).len(), 2);
        assert_eq!(
            packages.for_host("noble", "amd64", false)[0].source,
            PackageSource::Ubuntu
        );
        assert!(packages.for_host("jammy", "arm64", true).is_empty());
        assert_eq!(packages.run_packages(), ["libthing", "gstreamer1.0-tools"]);
    }

    #[test]
    fn a_declaration_refuses_what_root_must_not_run() {
        let cases = [
            ("noble arm64 run ubuntu pkg=1;reboot\n", "not a plain token"),
            ("noble arm64 run ubuntu $(id)=1\n", "not a plain token"),
            ("noble arm64 run ubuntu pkg\n", "not package=version"),
            ("noble arm64 sometimes ubuntu pkg=1\n", "not run or build"),
            ("noble arm64 run elsewhere pkg=1\n", "not declared above"),
            (
                "noble arm64 run ubuntu pkg=1\nnoble arm64 run ubuntu pkg=2\n",
                "pinned twice",
            ),
            (
                "source v http://example.com/apt main 5381411D24E659FB18195FA5FB0B24895113F120\n",
                "not https",
            ),
            (
                "source v https://example.com/apt main 5381\n",
                "40 upper-case hex",
            ),
            (
                "source other https://example.com/apt main 5381411D24E659FB18195FA5FB0B24895113F120\n",
                "has no other.asc",
            ),
        ];
        for (text, reason) in cases {
            let error = HostPackages::parse("test", text, &[]).expect_err(text);
            assert!(error.reason.contains(reason), "{text}: {error}");
        }
        let error = HostPackages::parse("test", "", &[("vendor", KEY)]).expect_err("unused key");
        assert!(error.reason.contains("names no declared source"));
    }
}
