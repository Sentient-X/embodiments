//! Factory identities of the rig's USB components, independent of how they are reached:
//! a wrist camera by the factory UID of the SPI flash chip inside it (read through the
//! camera's vendor extension unit; neither model has a unique USB serial), the ESP32-C6
//! encoder by the factory MAC its USB serial string carries. The laptop pod reaches the
//! extension unit through `UVCIOC_CTRL_QUERY`; the headset rig through usbfs control
//! transfers. Ports, node names and bus addresses are locations only, never identities.
//!
//! Two camera controllers, one procedure. Each model's [`FlashReader`] knows how its
//! controller talks to the flash; [`flash_uid`] is what both share: the chip must answer the
//! JEDEC id of the flash that model ships, and three consecutive identical, non-degenerate
//! UID reads out of at most eight make an identity. Only the two identification opcodes
//! (`9F` JEDEC id, `4B` unique id) are ever sent, each reader writes only the few registers
//! its transfer needs, and nothing is written to the controller's firmware update path.

use std::thread;
use std::time::{Duration, Instant};

/// The native ESP32-C6 USB serial/JTAG unit.
pub const ENCODER_MODEL: (u16, u16) = (0x303a, 0x1001);
/// The Sonix camera's register-access extension unit, GUID as it appears in the descriptors
/// (little-endian fields).
pub const SONIX_XU_GUID: [u8; 16] = [
    0x70, 0x33, 0xf0, 0x28, 0x11, 0x63, 0x2e, 0x4a, 0xba, 0x2c, 0x68, 0x90, 0xeb, 0x33, 0x40, 0x16,
];
/// The SunplusIT camera's register-access extension unit, `{63610682-5070-49ab-b8cc-b38558c4c58d}`
/// as it appears in the descriptors.
pub const SUNPLUSIT_XU_GUID: [u8; 16] = [
    0x82, 0x06, 0x61, 0x63, 0x70, 0x50, 0xab, 0x49, 0xb8, 0xcc, 0xb3, 0x85, 0x58, 0xc4, 0xc5, 0x8d,
];
/// UVC request codes used on the extension units.
pub const UVC_SET_CUR: u8 = 0x01;
pub const UVC_GET_CUR: u8 = 0x81;

/// SPI flash identification opcodes, the only two a reader may send.
const JEDEC_ID: u8 = 0x9f;
const UNIQUE_ID: u8 = 0x4b;

#[derive(Debug, PartialEq, Eq)]
pub struct Refused(pub String);

impl std::fmt::Display for Refused {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Refused {}

/// One class request on the camera's vendor extension unit (the model's
/// [`WristCameraModel::extension_unit`](crate::model::WristCameraModel::extension_unit),
/// which the implementor binds): `UVC_SET_CUR` sends `data`, `UVC_GET_CUR` fills it.
pub trait VendorControl {
    type Error: From<Refused>;
    fn query(&self, selector: u8, request: u8, data: &mut [u8]) -> Result<(), Self::Error>;
}

/// How a camera model's controller reaches its SPI flash.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlashReader {
    /// Sonix (32e4:9230): one 4-byte register-access control (selector 1: address low,
    /// address high, value, flag), the SPI moved one byte at a time. Zbit flash `5e6013`.
    Sonix,
    /// SunplusIT SPCA family (32e4:0234): selector 2 (2 bytes) picks a register address,
    /// selector 3 (1 byte) reads or writes it; a FIFO carries a whole command and its
    /// answer. GigaDevice flash `c84013`. The register map came from the camera's firmware
    /// 2.37 and was checked by reading known flash contents back (sx-tooling `camera-probe`).
    SunplusIt,
}

impl FlashReader {
    /// The JEDEC id of the flash this model ships; another chip may need another UID command,
    /// so it stops the read.
    pub fn jedec_id(self) -> [u8; 3] {
        match self {
            Self::Sonix => [0x5e, 0x60, 0x13],
            Self::SunplusIt => [0xc8, 0x40, 0x13],
        }
    }

    fn command<X: VendorControl>(
        self,
        xu: &X,
        opcode: u8,
        answer: usize,
    ) -> Result<Vec<u8>, X::Error> {
        if ![JEDEC_ID, UNIQUE_ID].contains(&opcode) {
            return Err(Refused("only flash identification reads permitted".into()).into());
        }
        match self {
            Self::Sonix => Sonix(xu).spi(opcode, answer),
            Self::SunplusIt => SunplusIt(xu).spi(opcode, answer),
        }
    }
}

/// The camera's SPI flash UID as lowercase hex: three consecutive identical, non-degenerate
/// reads out of at most eight. Only the JEDEC-ID and UID-read opcodes are ever issued, and
/// the controller's SPI state is restored whatever happens.
pub fn flash_uid<X: VendorControl>(reader: FlashReader, xu: &X) -> Result<String, X::Error> {
    let jedec = reader.command(xu, JEDEC_ID, 3)?;
    if jedec != reader.jedec_id() {
        let expected: String = reader
            .jedec_id()
            .iter()
            .map(|b| format!("{b:02x}"))
            .collect();
        let read: String = jedec.iter().map(|b| format!("{b:02x}")).collect();
        return Err(Refused(format!("flash JEDEC is not {expected} (read {read})")).into());
    }
    let mut previous = Vec::new();
    let mut consecutive = 0;
    for _ in 0..8 {
        let current = reader.command(xu, UNIQUE_ID, 16)?;
        if current
            .iter()
            .collect::<std::collections::BTreeSet<_>>()
            .len()
            < 4
        {
            previous.clear();
            consecutive = 0;
            continue;
        }
        consecutive = if previous == current {
            consecutive + 1
        } else {
            1
        };
        previous = current;
        if consecutive == 3 {
            return Ok(previous.iter().map(|b| format!("{b:02x}")).collect());
        }
    }
    Err(Refused("no three consecutive valid matching flash UID reads".into()).into())
}

struct Sonix<'a, X: VendorControl>(&'a X);

impl<X: VendorControl> Sonix<'_, X> {
    const SELECTOR: u8 = 1;
    const CHIP_ID: u16 = 0x101f;
    const CHIP_SELECT: u16 = 0x1080;
    const TRANSFER: u16 = 0x1081;
    const SEND: u16 = 0x1082;
    const RECEIVE: u16 = 0x1083;
    const DONE: u16 = 0x1084;
    const MODE: u16 = 0x1091;
    const WRITABLE: [u16; 5] = [
        Self::CHIP_SELECT,
        Self::MODE,
        Self::SEND,
        Self::RECEIVE,
        Self::TRANSFER,
    ];

    fn read(&self, address: u16) -> Result<u8, X::Error> {
        self.0.query(
            Self::SELECTOR,
            UVC_SET_CUR,
            &mut [address as u8, (address >> 8) as u8, 0, 255],
        )?;
        let mut bytes = [0; 4];
        self.0.query(Self::SELECTOR, UVC_GET_CUR, &mut bytes)?;
        Ok(bytes[2])
    }

    fn write(&self, address: u16, value: u8) -> Result<(), X::Error> {
        if !Self::WRITABLE.contains(&address) {
            return Err(Refused("non-SPI register write".into()).into());
        }
        self.0.query(
            Self::SELECTOR,
            UVC_SET_CUR,
            &mut [address as u8, (address >> 8) as u8, value, 0],
        )
    }

    fn wait(&self) -> Result<(), X::Error> {
        thread::sleep(Duration::from_millis(5));
        let deadline = Instant::now() + Duration::from_millis(50);
        while Instant::now() < deadline {
            if self.read(Self::DONE)? & 1 != 0 {
                return Ok(());
            }
            thread::sleep(Duration::from_millis(1));
        }
        Err(Refused("SPI completion timed out".into()).into())
    }

    fn spi(&self, opcode: u8, answer: usize) -> Result<Vec<u8>, X::Error> {
        if self.read(Self::CHIP_ID)? != 0x71 {
            return Err(Refused("Sonix ASIC is not 0x71".into()).into());
        }
        let selected = self.read(Self::CHIP_SELECT)?;
        let mode = self.read(Self::MODE)?;
        if selected != 0 {
            return Err(Refused("SPI bus already selected".into()).into());
        }
        let result = (|| {
            self.write(Self::CHIP_SELECT, 1)?;
            self.write(Self::MODE, 0)?;
            self.write(Self::SEND, opcode)?;
            self.write(Self::TRANSFER, 1)?;
            self.wait()?;
            if opcode == UNIQUE_ID {
                for _ in 0..4 {
                    self.write(Self::SEND, 0)?;
                    self.write(Self::TRANSFER, 1)?;
                    self.wait()?;
                }
            }
            (0..answer)
                .map(|_| {
                    self.write(Self::RECEIVE, 0)?;
                    self.write(Self::TRANSFER, 2)?;
                    self.wait()?;
                    self.read(Self::RECEIVE)
                })
                .collect()
        })();
        let deselect = self.write(Self::CHIP_SELECT, 0);
        let restore = self.write(Self::MODE, mode);
        deselect?;
        restore?;
        result
    }
}

struct SunplusIt<'a, X: VendorControl>(&'a X);

impl<X: VendorControl> SunplusIt<'_, X> {
    const SELECT_ADDRESS: u8 = 2;
    const SELECT_DATA: u8 = 3;
    const FIFO: u16 = 0x2c24;
    const CONTROL: u16 = 0x2c25;
    const LENGTH_LOW: u16 = 0x2c26;
    const LENGTH_HIGH: u16 = 0x2c27;
    const POLL: u16 = 0x2c2a;
    const WRITABLE: [u16; 5] = [
        Self::FIFO,
        Self::CONTROL,
        Self::LENGTH_LOW,
        Self::LENGTH_HIGH,
        Self::POLL,
    ];
    const CLEAR_FIFO: u8 = 0x10;
    const START: u8 = 0x01;
    const BUSY: u8 = 0x80;

    fn read(&self, address: u16) -> Result<u8, X::Error> {
        self.0.query(
            Self::SELECT_ADDRESS,
            UVC_SET_CUR,
            &mut address.to_le_bytes(),
        )?;
        let mut byte = [0; 1];
        self.0.query(Self::SELECT_DATA, UVC_GET_CUR, &mut byte)?;
        Ok(byte[0])
    }

    fn write(&self, address: u16, value: u8) -> Result<(), X::Error> {
        if !Self::WRITABLE.contains(&address) {
            return Err(Refused("non-SPI register write".into()).into());
        }
        self.0.query(
            Self::SELECT_ADDRESS,
            UVC_SET_CUR,
            &mut address.to_le_bytes(),
        )?;
        self.0.query(Self::SELECT_DATA, UVC_SET_CUR, &mut [value])
    }

    /// The camera firmware's own sequence: clear the FIFO, queue the command bytes (the
    /// UID read carries four dummy address bytes), say how many answer bytes to clock in,
    /// start, wait for busy to clear, then read the answer out of the FIFO.
    fn spi(&self, opcode: u8, answer: usize) -> Result<Vec<u8>, X::Error> {
        if self.read(Self::CONTROL)? & Self::BUSY != 0 {
            return Err(
                Refused("SPI bus busy; is another program using the camera?".into()).into(),
            );
        }
        self.write(Self::CONTROL, Self::CLEAR_FIFO)?;
        self.write(Self::FIFO, opcode)?;
        if opcode == UNIQUE_ID {
            for _ in 0..4 {
                self.write(Self::FIFO, 0)?;
            }
        }
        self.write(Self::LENGTH_LOW, answer as u8)?;
        self.write(Self::LENGTH_HIGH, 0)?;
        self.write(Self::POLL, 0)?;
        self.write(Self::CONTROL, Self::START)?;
        let deadline = Instant::now() + Duration::from_millis(200);
        while self.read(Self::CONTROL)? & Self::BUSY != 0 {
            if Instant::now() > deadline {
                return Err(Refused("SPI completion timed out".into()).into());
            }
            thread::sleep(Duration::from_millis(1));
        }
        (0..answer).map(|_| self.read(Self::FIFO)).collect()
    }
}

/// The encoder's identity from its USB serial string: the ESP32's factory MAC, upper-case,
/// as `usb-serial:AA:BB:CC:DD:EE:FF`.
pub fn encoder_identity(serial: &str) -> Result<String, Refused> {
    let mac = serial.trim().to_ascii_uppercase();
    if mac.len() != 17
        || !mac
            .split(':')
            .all(|p| p.len() == 2 && p.bytes().all(|b| b.is_ascii_hexdigit()))
    {
        return Err(Refused("ESP32 USB serial is not a factory MAC".into()));
    }
    Ok(format!("usb-serial:{mac}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::collections::VecDeque;

    #[derive(Debug)]
    enum FakeError {
        Refused(String),
        Unplugged,
    }
    impl From<Refused> for FakeError {
        fn from(value: Refused) -> Self {
            Self::Refused(value.0)
        }
    }
    impl std::fmt::Display for FakeError {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            match self {
                Self::Refused(detail) => f.write_str(detail),
                Self::Unplugged => f.write_str("unplugged"),
            }
        }
    }

    /// A Sonix controller: register reads are an address select (flag 255) then a GET.
    struct FakeSonix {
        selected: RefCell<u16>,
        writes: RefCell<Vec<(u16, u8)>>,
        replies: RefCell<VecDeque<u8>>,
        fail_trigger: RefCell<bool>,
        chip: u8,
        complete: bool,
    }
    impl FakeSonix {
        fn new(uids: Vec<u8>) -> Self {
            Self {
                selected: RefCell::new(0),
                writes: RefCell::new(Vec::new()),
                replies: RefCell::new([vec![0x5e, 0x60, 0x13], uids].concat().into()),
                fail_trigger: RefCell::new(false),
                chip: 0x71,
                complete: true,
            }
        }
    }
    impl VendorControl for FakeSonix {
        type Error = FakeError;
        fn query(&self, selector: u8, request: u8, b: &mut [u8]) -> Result<(), FakeError> {
            assert_eq!((selector, b.len()), (1, 4));
            if request == UVC_SET_CUR {
                let address = u16::from_le_bytes([b[0], b[1]]);
                if b[3] == 255 {
                    *self.selected.borrow_mut() = address;
                } else {
                    self.writes.borrow_mut().push((address, b[2]));
                    if address == 0x1081 && self.fail_trigger.replace(false) {
                        return Err(FakeError::Unplugged);
                    }
                }
            } else {
                b[2] = match *self.selected.borrow() {
                    0x101f => self.chip,
                    0x1084 => u8::from(self.complete),
                    0x1091 => 7,
                    0x1083 => self
                        .replies
                        .borrow_mut()
                        .pop_front()
                        .expect("scripted SPI reply"),
                    _ => 0,
                };
            }
            Ok(())
        }
    }

    #[test]
    fn sonix_requires_three_matching_nondegenerate_reads_and_only_identification_commands() {
        let uid: Vec<u8> = (0..16).collect();
        let fake = FakeSonix::new([vec![255; 16], (16..32).collect(), uid.repeat(3)].concat());
        assert_eq!(
            flash_uid(FlashReader::Sonix, &fake).unwrap(),
            "000102030405060708090a0b0c0d0e0f"
        );
        let writes = fake.writes.borrow();
        assert!(
            writes
                .iter()
                .filter(|(a, _)| *a == 0x1082)
                .all(|(_, v)| [0, 0x9f, 0x4b].contains(v))
        );
        assert_eq!(&writes[writes.len() - 2..], &[(0x1080, 0), (0x1091, 7)]);
    }

    #[test]
    fn sonix_repeated_stale_bytes_never_become_an_identity() {
        let fake = FakeSonix::new(vec![0; 16 * 8]);
        assert!(
            flash_uid(FlashReader::Sonix, &fake)
                .unwrap_err()
                .to_string()
                .contains("three consecutive")
        );
    }

    #[test]
    fn sonix_unsupported_chip_and_jedec_stop_before_uid_access() {
        let mut fake = FakeSonix::new(Vec::new());
        fake.chip = 0;
        assert!(flash_uid(FlashReader::Sonix, &fake).is_err());
        assert!(fake.writes.borrow().is_empty());
        let fake = FakeSonix::new(Vec::new());
        *fake.replies.borrow_mut() = vec![0, 0, 0].into();
        assert!(
            flash_uid(FlashReader::Sonix, &fake)
                .unwrap_err()
                .to_string()
                .contains("JEDEC")
        );
        assert!(!fake.writes.borrow().contains(&(0x1082, 0x4b)));
    }

    #[test]
    fn sonix_unplug_and_completion_timeout_restore_controller_state() {
        for timeout in [false, true] {
            let mut fake = FakeSonix::new(Vec::new());
            if timeout {
                fake.complete = false;
            } else {
                fake.fail_trigger.replace(true);
            }
            assert!(flash_uid(FlashReader::Sonix, &fake).is_err());
            let writes = fake.writes.borrow();
            assert_eq!(&writes[writes.len() - 2..], &[(0x1080, 0), (0x1091, 7)]);
        }
    }

    /// A SunplusIT controller: selector 2 picks the register, selector 3 moves its byte. The
    /// FIFO register answers the queued reply bytes; the control register reads busy while
    /// a start is pending and clears after `busy_reads` polls.
    struct FakeSunplus {
        address: RefCell<u16>,
        writes: RefCell<Vec<(u16, u8)>>,
        replies: RefCell<VecDeque<u8>>,
        busy_reads: RefCell<u32>,
        busy_after_start: u32,
        busy_before_start: bool,
    }
    impl FakeSunplus {
        fn new(uids: Vec<u8>) -> Self {
            Self {
                address: RefCell::new(0),
                writes: RefCell::new(Vec::new()),
                replies: RefCell::new([vec![0xc8, 0x40, 0x13], uids].concat().into()),
                busy_reads: RefCell::new(0),
                busy_after_start: 2,
                busy_before_start: false,
            }
        }
        /// The command bytes queued between one FIFO clear and the next start.
        fn commands(&self) -> Vec<Vec<u8>> {
            let mut commands = Vec::new();
            for (address, value) in self.writes.borrow().iter() {
                match (*address, *value) {
                    (0x2c25, 0x10) => commands.push(Vec::new()),
                    (0x2c24, byte) => commands.last_mut().unwrap().push(byte),
                    _ => {}
                }
            }
            commands
        }
    }
    impl VendorControl for FakeSunplus {
        type Error = FakeError;
        fn query(&self, selector: u8, request: u8, b: &mut [u8]) -> Result<(), FakeError> {
            match (selector, request, b.len()) {
                (2, UVC_SET_CUR, 2) => {
                    *self.address.borrow_mut() = u16::from_le_bytes([b[0], b[1]])
                }
                (3, UVC_SET_CUR, 1) => {
                    let address = *self.address.borrow();
                    self.writes.borrow_mut().push((address, b[0]));
                    if address == 0x2c25 && b[0] == 0x01 {
                        *self.busy_reads.borrow_mut() = self.busy_after_start;
                    }
                }
                (3, UVC_GET_CUR, 1) => {
                    b[0] = match *self.address.borrow() {
                        0x2c25 => {
                            let mut busy = self.busy_reads.borrow_mut();
                            if self.busy_before_start || *busy > 0 {
                                *busy = busy.saturating_sub(1);
                                0x80
                            } else {
                                0
                            }
                        }
                        0x2c24 => self
                            .replies
                            .borrow_mut()
                            .pop_front()
                            .expect("scripted SPI reply"),
                        _ => 0,
                    }
                }
                other => panic!("unexpected vendor control {other:?}"),
            }
            Ok(())
        }
    }

    #[test]
    fn sunplusit_reads_the_uid_with_identification_commands_only() {
        let uid: Vec<u8> = (0x30..0x40).collect();
        let fake = FakeSunplus::new([vec![255; 16], uid.repeat(3)].concat());
        assert_eq!(
            flash_uid(FlashReader::SunplusIt, &fake).unwrap(),
            "303132333435363738393a3b3c3d3e3f"
        );
        let commands = fake.commands();
        assert_eq!(commands[0], vec![0x9f]);
        assert_eq!(commands.len(), 5);
        for command in &commands[1..] {
            assert_eq!(command, &vec![0x4b, 0, 0, 0, 0]);
        }
        let writes = fake.writes.borrow();
        // Every write stays inside the transfer registers; the answer length is written
        // before each start.
        assert!(
            writes
                .iter()
                .all(|(a, _)| [0x2c24, 0x2c25, 0x2c26, 0x2c27, 0x2c2a].contains(a))
        );
        assert!(writes.contains(&(0x2c26, 3)));
        assert!(writes.contains(&(0x2c26, 16)));
    }

    #[test]
    fn sunplusit_refuses_a_busy_bus_an_unknown_flash_and_a_stuck_transfer() {
        let mut fake = FakeSunplus::new(Vec::new());
        fake.busy_before_start = true;
        assert!(
            flash_uid(FlashReader::SunplusIt, &fake)
                .unwrap_err()
                .to_string()
                .contains("busy")
        );
        assert!(fake.writes.borrow().is_empty());

        let fake = FakeSunplus::new(Vec::new());
        *fake.replies.borrow_mut() = vec![0x5e, 0x60, 0x13].into();
        assert!(
            flash_uid(FlashReader::SunplusIt, &fake)
                .unwrap_err()
                .to_string()
                .contains("JEDEC")
        );
        assert_eq!(fake.commands(), vec![vec![0x9f]]);

        let mut fake = FakeSunplus::new(Vec::new());
        fake.busy_after_start = u32::MAX;
        assert!(
            flash_uid(FlashReader::SunplusIt, &fake)
                .unwrap_err()
                .to_string()
                .contains("timed out")
        );
    }

    #[test]
    fn sunplusit_repeated_stale_bytes_never_become_an_identity() {
        let fake = FakeSunplus::new(vec![0xff; 16 * 8]);
        assert!(
            flash_uid(FlashReader::SunplusIt, &fake)
                .unwrap_err()
                .to_string()
                .contains("three consecutive")
        );
    }

    #[test]
    fn encoder_identity_is_the_factory_mac() {
        assert_eq!(
            encoder_identity("f0:f5:bd:01:02:0a\n").unwrap(),
            "usb-serial:F0:F5:BD:01:02:0A"
        );
        for bad in ["", "shared-or-empty", "F0:F5:BD:01:02", "G0:F5:BD:01:02:0A"] {
            assert!(encoder_identity(bad).is_err(), "{bad}");
        }
    }
}
