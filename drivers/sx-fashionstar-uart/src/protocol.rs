//! FashionStar UART servo packets, translated from `fashionstar-uart-sdk` 1.3.12
//! (`fashionstar_uart_sdk/uservo.py`, cited by line below).
//!
//! A packet is a two-byte header, a function code, a parameter length, the parameters and a
//! checksum, the sum of every byte before it modulo 256 (`uservo.py:28-31`, `:56-61`). Requests
//! begin `12 4C`, responses `05 1C` (`:22`). Parameters are little-endian (`struct.pack('<...')`).
//!
//! Only the one request a read-only leader needs is encodable here: the synchronous monitor
//! query. No position, damping, unlock, zero-reset or origin-set packet exists in this crate, so
//! a leader read through it can never be moved or recalibrated.

/// `uservo.py:22`, `HEADERS[0]`.
pub const REQUEST_HEADER: [u8; 2] = [0x12, 0x4C];
/// `uservo.py:22`, `HEADERS[1]`.
pub const RESPONSE_HEADER: [u8; 2] = [0x05, 0x1C];
/// `uservo.py:251`, `CODE_QUERY_SERVO_MONITOR`.
pub const QUERY_SERVO_MONITOR: u8 = 22;
/// `uservo.py:254`, `CODE_SYNC_COMMAND`.
pub const SYNC_COMMAND: u8 = 25;
/// The parameters of one monitor answer: `<BHHHHBih` (`uservo.py:694`).
pub const MONITOR_PARAMS: usize = 16;
/// One whole monitor answer packet: header, code, size, parameters, checksum (`uservo.py:961-967`
/// reads them 21 bytes at a time).
pub const MONITOR_PACKET: usize = 2 + 1 + 1 + MONITOR_PARAMS + 1;
/// The angle a servo reports when it has no reading (`uservo.py:709`): the SDK keeps its cached
/// angle then; a fresh read treats it as no answer.
pub const NO_READING: (i32, i16) = (-235_929_599, 0);

fn checksum(header: [u8; 2], code: u8, params: &[u8]) -> u8 {
    let size = u8::try_from(params.len()).unwrap_or(u8::MAX);
    let sum = header
        .iter()
        .chain(&[code, size])
        .chain(params)
        .fold(0u32, |sum, byte| sum + u32::from(*byte));
    // Modulo 256 makes the cast exact.
    #[allow(clippy::cast_possible_truncation)]
    let checksum = (sum % 256) as u8;
    checksum
}

/// The synchronous monitor query for `ids` (`send_sync_servo_monitor`, `uservo.py:861-873`):
/// `SYNC_COMMAND` with parameters `QUERY_SERVO_MONITOR, 1, n, ids...`.
///
/// # Panics
///
/// Never for a chain of at most 252 servos.
#[must_use]
pub fn sync_monitor_request(ids: &[u8]) -> Vec<u8> {
    let count = u8::try_from(ids.len()).expect("a chain of at most 252 servos");
    let mut params = vec![QUERY_SERVO_MONITOR, 1, count];
    params.extend_from_slice(ids);
    let mut packet = REQUEST_HEADER.to_vec();
    packet.push(SYNC_COMMAND);
    packet.push(u8::try_from(params.len()).expect("short"));
    packet.extend_from_slice(&params);
    packet.push(checksum(REQUEST_HEADER, SYNC_COMMAND, &params));
    packet
}

/// One servo's monitor answer (`response_query_servo_monitor`, `uservo.py:692-722`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Monitor {
    pub id: u8,
    /// Millivolts.
    pub voltage: u16,
    /// Milliamps.
    pub current: u16,
    /// Milliwatts.
    pub power: u16,
    /// The thermistor's raw ADC count.
    pub temperature_raw: u16,
    pub status: u8,
    /// The angle in 0.1 degree.
    pub angle_decideg: i32,
    pub turn: i16,
}

impl Monitor {
    /// The angle in degrees, or `None` for the servo's no-reading sentinel.
    #[must_use]
    pub fn degrees(&self) -> Option<f64> {
        ((self.angle_decideg, self.turn) != NO_READING)
            .then(|| f64::from(self.angle_decideg) / 10.0)
    }

    fn decode(params: &[u8]) -> Option<Self> {
        let p: &[u8; MONITOR_PARAMS] = params.try_into().ok()?;
        let u16_at = |i: usize| u16::from_le_bytes([p[i], p[i + 1]]);
        Some(Self {
            id: p[0],
            voltage: u16_at(1),
            current: u16_at(3),
            power: u16_at(5),
            temperature_raw: u16_at(7),
            status: p[9],
            angle_decideg: i32::from_le_bytes([p[10], p[11], p[12], p[13]]),
            turn: i16::from_le_bytes([p[14], p[15]]),
        })
    }

    /// This answer as the servo sends it.
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut params = vec![self.id];
        for value in [self.voltage, self.current, self.power, self.temperature_raw] {
            params.extend_from_slice(&value.to_le_bytes());
        }
        params.push(self.status);
        params.extend_from_slice(&self.angle_decideg.to_le_bytes());
        params.extend_from_slice(&self.turn.to_le_bytes());
        let mut packet = RESPONSE_HEADER.to_vec();
        packet.push(QUERY_SERVO_MONITOR);
        packet.push(u8::try_from(params.len()).unwrap_or(u8::MAX));
        packet.extend_from_slice(&params);
        packet.push(checksum(RESPONSE_HEADER, QUERY_SERVO_MONITOR, &params));
        packet
    }
}

/// Response packets found in a byte stream, as the SDK's `PacketBuffer` finds them
/// (`uservo.py:80-130`): resynchronise on the header, take code and size, then the parameters and
/// checksum; a packet whose checksum fails is dropped.
#[derive(Debug, Default)]
pub struct Packets {
    buffer: Vec<u8>,
}

impl Packets {
    pub fn extend(&mut self, bytes: &[u8]) {
        self.buffer.extend_from_slice(bytes);
    }

    /// The next valid monitor answer in the stream, if a whole one has arrived.
    pub fn next_monitor(&mut self) -> Option<Monitor> {
        loop {
            let start = self.buffer.windows(2).position(|w| w == RESPONSE_HEADER)?;
            self.buffer.drain(..start);
            if self.buffer.len() < 4 {
                return None;
            }
            let (code, size) = (self.buffer[2], usize::from(self.buffer[3]));
            let total = 4 + size + 1;
            if self.buffer.len() < total {
                return None;
            }
            if self.buffer[total - 1] != checksum(RESPONSE_HEADER, code, &self.buffer[4..4 + size])
            {
                // A corrupt packet: skip its header and resynchronise on the next one.
                self.buffer.drain(..2);
                continue;
            }
            let packet: Vec<u8> = self.buffer.drain(..total).collect();
            let params = &packet[4..4 + size];
            if let Some(monitor) = (code == QUERY_SERVO_MONITOR)
                .then(|| Monitor::decode(params))
                .flatten()
            {
                return Some(monitor);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_sync_monitor_request_is_the_sdks_bytes() {
        // send_sync_servo_monitor([0..7]) -> Packet.pack(25, <BBB 22,1,7> + ids)
        // (uservo.py:861-873, :56-61): 12 4C 19 0A 16 01 07 00 01 02 03 04 05 06 + checksum.
        let packet = sync_monitor_request(&[0, 1, 2, 3, 4, 5, 6]);
        let body = [
            0x12, 0x4C, 0x19, 0x0A, 0x16, 0x01, 0x07, 0, 1, 2, 3, 4, 5, 6,
        ];
        assert_eq!(&packet[..14], &body);
        let sum: u32 = body.iter().map(|b| u32::from(*b)).sum();
        assert_eq!(u32::from(packet[14]), sum % 256);
        assert_eq!(packet[14], 0xB4);
    }

    #[test]
    fn a_monitor_answer_decodes_as_the_sdk_unpacks_it() {
        // struct.unpack('<BHHHHBih') (uservo.py:694): id 3, 12000 mV, 150 mA, 1800 mW,
        // ADC 2048, status 0, angle -1234 (=-123.4 deg), turn 0.
        let mut bytes = vec![
            0x05, 0x1C, 22, 16, 3, 0xE0, 0x2E, 0x96, 0, 0x08, 0x07, 0, 0x08, 0,
        ];
        bytes.extend_from_slice(&(-1234i32).to_le_bytes());
        bytes.extend_from_slice(&0i16.to_le_bytes());
        let sum: u32 = bytes.iter().map(|b| u32::from(*b)).sum();
        bytes.push(u8::try_from(sum % 256).expect("byte"));
        let mut packets = Packets::default();
        packets.extend(&[0xAA, 0x05]);
        packets.extend(&bytes);
        let monitor = packets.next_monitor().expect("one answer");
        assert_eq!(monitor.id, 3);
        assert_eq!(
            (monitor.voltage, monitor.current, monitor.power),
            (12_000, 150, 1800)
        );
        assert_eq!(monitor.temperature_raw, 2048);
        assert_eq!(monitor.degrees(), Some(-123.4));
        assert_eq!(monitor.encode(), bytes);
    }

    #[test]
    fn a_bad_checksum_is_dropped_and_the_stream_resynchronises() {
        let good = Monitor {
            id: 1,
            voltage: 0,
            current: 0,
            power: 0,
            temperature_raw: 0,
            status: 0,
            angle_decideg: 900,
            turn: 0,
        }
        .encode();
        let mut bad = good.clone();
        *bad.last_mut().expect("checksum") ^= 0xFF;
        let mut packets = Packets::default();
        packets.extend(&bad);
        packets.extend(&good);
        assert_eq!(
            packets.next_monitor().map(|m| m.degrees()),
            Some(Some(90.0))
        );
        assert!(packets.next_monitor().is_none());
    }

    #[test]
    fn the_no_reading_sentinel_is_no_angle() {
        let monitor = Monitor {
            id: 0,
            voltage: 0,
            current: 0,
            power: 0,
            temperature_raw: 0,
            status: 0,
            angle_decideg: NO_READING.0,
            turn: NO_READING.1,
        };
        assert_eq!(monitor.degrees(), None);
    }
}
