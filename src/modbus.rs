use std::fmt::Write as _;

use crate::alog::TemperatureReadings;

/// Modbus slave IDs on the Kapok 501 internal RS-485 bus (Delta DTA/DTB PID controllers).
pub const SLAVE_ID_EXHAUST: u8 = 1; // ET
pub const SLAVE_ID_BEAN: u8 = 2; // BT
pub const SLAVE_ID_INLET: u8 = 3; // Inlet

/// Delta DTA holding register addresses (also supported on DTB for backward compatibility).
pub const REG_DTA_PV: u16 = 0x4700; // 18176: Channel 1 Process Value (0.1 deg)
pub const REG_DTA_SV: u16 = 0x4701; // 18177: Channel 2 Set Point Value (0.1 deg)
pub const REG_DTA_END: u16 = 0x4750;

/// Delta DTB native holding register addresses.
pub const REG_DTB_PV: u16 = 0x1000; // 4096: Process Value (0.1 deg)
pub const REG_DTB_SV: u16 = 0x1001; // 4097: Set Point Value (0.1 deg)
pub const REG_DTB_END: u16 = 0x1067;

/// Supported Modbus function codes.
pub const FUNC_READ_HOLDING_REGISTERS: u8 = 0x03;
pub const FUNC_WRITE_SINGLE_REGISTER: u8 = 0x06;

/// Standard Modbus exception codes.
pub const EXC_ILLEGAL_FUNCTION: u8 = 0x01;
pub const EXC_ILLEGAL_DATA_ADDRESS: u8 = 0x02;
pub const EXC_ILLEGAL_DATA_VALUE: u8 = 0x03;

/// Maximum Modbus ASCII frame length (per Modbus over Serial Line spec: 513 chars).
const MAX_ASCII_FRAME_LEN: usize = 513;

/// Compute the 8-bit Longitudinal Redundancy Check (LRC) used by Modbus ASCII:
/// two's complement of the 8-bit sum of payload bytes.
pub fn compute_lrc(data: &[u8]) -> u8 {
    data.iter()
        .fold(0u8, |acc, &b| acc.wrapping_add(b))
        .wrapping_neg()
}

/// Encode a temperature reading in degrees to a 16-bit signed integer (in 0.1 degree units)
/// represented as a big-endian register word (`u16`).
pub fn encode_temp_register(temp: f64) -> u16 {
    if !temp.is_finite() {
        return 0;
    }
    let tenths = (temp * 10.0)
        .round()
        .clamp(f64::from(i16::MIN), f64::from(i16::MAX)) as i16;
    tenths as u16
}

/// Encode raw Modbus PDU bytes (`[slave_id, function_code, ...data]`) into a complete
/// Modbus ASCII frame (`:HH...HH<LRC>\r\n`).
pub fn encode_ascii_frame(pdu_with_addr: &[u8]) -> Vec<u8> {
    let lrc = compute_lrc(pdu_with_addr);
    let mut s = String::with_capacity(1 + (pdu_with_addr.len() + 1) * 2 + 2);
    s.push(':');
    for &b in pdu_with_addr {
        let _ = write!(s, "{:02X}", b);
    }
    let _ = write!(s, "{:02X}\r\n", lrc);
    s.into_bytes()
}

/// Error returned when decoding a candidate Modbus ASCII frame fails.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FrameError {
    MissingStartColon,
    EmptyPayload,
    OddHexLength(usize),
    InvalidHexByte(u8),
    TooShort(usize),
    LrcMismatch { expected: u8, actual: u8 },
}

impl std::fmt::Display for FrameError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FrameError::MissingStartColon => write!(f, "missing ':' start character"),
            FrameError::EmptyPayload => write!(f, "empty Modbus ASCII frame"),
            FrameError::OddHexLength(n) => write!(f, "odd number of hex characters ({})", n),
            FrameError::InvalidHexByte(b) => write!(f, "invalid hex character 0x{:02X}", b),
            FrameError::TooShort(n) => write!(f, "decoded frame too short ({} bytes)", n),
            FrameError::LrcMismatch { expected, actual } => write!(
                f,
                "LRC mismatch (expected {:02X}, got {:02X})",
                expected, actual
            ),
        }
    }
}

impl std::error::Error for FrameError {}

/// Decoded Modbus ASCII message (`slave_id`, `function_code`, and payload `data` without LRC).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModbusMessage {
    pub slave_id: u8,
    pub function: u8,
    pub data: Vec<u8>,
}

/// Decode and verify a single complete Modbus ASCII frame (with or without trailing `\r\n`).
pub fn decode_ascii_frame(raw_frame: &[u8]) -> Result<ModbusMessage, FrameError> {
    let mut slice = raw_frame;
    if slice.ends_with(b"\n") {
        slice = &slice[..slice.len() - 1];
    }
    if slice.ends_with(b"\r") {
        slice = &slice[..slice.len() - 1];
    }
    let Some((&first, hex_body)) = slice.split_first() else {
        return Err(FrameError::EmptyPayload);
    };
    if first != b':' {
        return Err(FrameError::MissingStartColon);
    }
    if hex_body.is_empty() {
        return Err(FrameError::EmptyPayload);
    }
    if hex_body.len() % 2 != 0 {
        return Err(FrameError::OddHexLength(hex_body.len()));
    }

    let mut decoded = Vec::with_capacity(hex_body.len() / 2);
    for &[b_hi, b_lo] in hex_body.as_chunks::<2>().0 {
        let hi = decode_hex_nibble(b_hi)?;
        let lo = decode_hex_nibble(b_lo)?;
        decoded.push((hi << 4) | lo);
    }

    // Need at least slave_id (1) + function (1) + lrc (1) = 3 bytes
    if decoded.len() < 3 {
        return Err(FrameError::TooShort(decoded.len()));
    }

    let (payload, lrc_slice) = decoded.split_at(decoded.len() - 1);
    let actual_lrc = lrc_slice[0];
    let expected_lrc = compute_lrc(payload);
    if actual_lrc != expected_lrc {
        return Err(FrameError::LrcMismatch {
            expected: expected_lrc,
            actual: actual_lrc,
        });
    }

    Ok(ModbusMessage {
        slave_id: payload[0],
        function: payload[1],
        data: payload[2..].to_vec(),
    })
}

fn decode_hex_nibble(b: u8) -> Result<u8, FrameError> {
    match b {
        b'0'..=b'9' => Ok(b - b'0'),
        b'A'..=b'F' => Ok(b - b'A' + 10),
        b'a'..=b'f' => Ok(b - b'a' + 10),
        _ => Err(FrameError::InvalidHexByte(b)),
    }
}

/// Streaming Modbus ASCII frame extractor that buffers partial serial reads and
/// immediately resynchronizes whenever a `':'` start delimiter arrives.
#[derive(Debug, Default)]
pub struct ModbusAsciiFramer {
    buf: Vec<u8>,
    in_frame: bool,
}

impl ModbusAsciiFramer {
    pub fn new() -> Self {
        Self::default()
    }

    /// Feed incoming serial bytes and return all complete raw ASCII frames (`:...` through `\n`).
    pub fn push_bytes(&mut self, chunk: &[u8]) -> Vec<Vec<u8>> {
        let mut frames = Vec::new();
        for &b in chunk {
            if b == b':' {
                // Per Modbus ASCII spec, ':' always starts a new frame and discards prior partial data.
                self.buf.clear();
                self.buf.push(b':');
                self.in_frame = true;
            } else if self.in_frame {
                self.buf.push(b);
                if b == b'\n' {
                    frames.push(std::mem::take(&mut self.buf));
                    self.in_frame = false;
                } else if self.buf.len() >= MAX_ASCII_FRAME_LEN {
                    // Drop oversized malformed data until the next ':' arrives.
                    self.buf.clear();
                    self.in_frame = false;
                }
            }
        }
        frames
    }
}

/// Identifies which of the 3 Kapok 501 temperature controllers was addressed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KapokChannel {
    Exhaust, // Slave ID 1 (ET)
    Bean,    // Slave ID 2 (BT)
    Inlet,   // Slave ID 3 (Inlet)
}

impl KapokChannel {
    pub fn from_slave_id(slave_id: u8) -> Option<Self> {
        match slave_id {
            SLAVE_ID_EXHAUST => Some(KapokChannel::Exhaust),
            SLAVE_ID_BEAN => Some(KapokChannel::Bean),
            SLAVE_ID_INLET => Some(KapokChannel::Inlet),
            _ => None,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            KapokChannel::Exhaust => "ET",
            KapokChannel::Bean => "BT",
            KapokChannel::Inlet => "Inlet",
        }
    }

    pub fn full_name(self) -> &'static str {
        match self {
            KapokChannel::Exhaust => "Exhaust (ET)",
            KapokChannel::Bean => "Bean (BT)",
            KapokChannel::Inlet => "Inlet",
        }
    }

    pub fn reading(self, readings: &TemperatureReadings) -> f64 {
        match self {
            KapokChannel::Exhaust => readings.exhaust,
            KapokChannel::Bean => readings.bean,
            KapokChannel::Inlet => readings.inlet,
        }
    }
}

/// Summary of how a valid Modbus request was handled by the emulator.
#[derive(Debug, Clone, PartialEq)]
pub struct HandledResponse {
    pub channel: KapokChannel,
    pub slave_id: u8,
    pub function: u8,
    pub start_register: u16,
    pub temperature: Option<f64>,
    pub raw_register: Option<u16>,
    pub response_frame: Vec<u8>,
}

/// Emulates the 3 Delta DTA/DTB PID controllers inside a Kapok 501 coffee roaster.
#[derive(Debug, Clone)]
pub struct Kapok501ModbusSlave {
    /// Stored Set Point (SV) values per slave (Exhaust, Bean, Inlet) in 0.1 degree units.
    sv_registers: [u16; 3],
}

impl Default for Kapok501ModbusSlave {
    fn default() -> Self {
        Self::new()
    }
}

impl Kapok501ModbusSlave {
    pub fn new() -> Self {
        Self {
            sv_registers: [0; 3],
        }
    }

    /// Process a decoded Modbus request against the current `readings`.
    /// Returns `Some(HandledResponse)` if the request targets Slave ID 1, 2, or 3;
    /// returns `None` if addressed to a different slave ID or broadcast (`0`).
    pub fn handle_request(
        &mut self,
        msg: &ModbusMessage,
        readings: &TemperatureReadings,
    ) -> Option<HandledResponse> {
        let channel = KapokChannel::from_slave_id(msg.slave_id)?;
        let slave_idx = usize::from(msg.slave_id - 1);

        match msg.function {
            FUNC_READ_HOLDING_REGISTERS => {
                if msg.data.len() != 4 {
                    return Some(self.exception_response(
                        channel,
                        msg.slave_id,
                        msg.function,
                        0,
                        EXC_ILLEGAL_DATA_VALUE,
                    ));
                }
                let start_addr = u16::from_be_bytes([msg.data[0], msg.data[1]]);
                let quantity = u16::from_be_bytes([msg.data[2], msg.data[3]]);

                // Delta DTB specification allows 1..=8 words per 03H read request.
                if quantity == 0 || quantity > 8 {
                    return Some(self.exception_response(
                        channel,
                        msg.slave_id,
                        msg.function,
                        start_addr,
                        EXC_ILLEGAL_DATA_VALUE,
                    ));
                }

                let temp = channel.reading(readings);
                let pv_word = encode_temp_register(temp);
                let sv_word = self.sv_registers[slave_idx];

                let mut words = Vec::with_capacity(usize::from(quantity));
                let mut included_pv = false;
                for offset in 0..quantity {
                    let Some(addr) = start_addr.checked_add(offset) else {
                        return Some(self.exception_response(
                            channel,
                            msg.slave_id,
                            msg.function,
                            start_addr,
                            EXC_ILLEGAL_DATA_ADDRESS,
                        ));
                    };
                    match Self::read_register(addr, pv_word, sv_word) {
                        Some(word) => {
                            if addr == REG_DTA_PV || addr == REG_DTB_PV {
                                included_pv = true;
                            }
                            words.push(word);
                        }
                        None => {
                            return Some(self.exception_response(
                                channel,
                                msg.slave_id,
                                msg.function,
                                start_addr,
                                EXC_ILLEGAL_DATA_ADDRESS,
                            ));
                        }
                    }
                }

                let byte_count = (words.len() * 2) as u8;
                let mut pdu = Vec::with_capacity(3 + words.len() * 2);
                pdu.push(msg.slave_id);
                pdu.push(FUNC_READ_HOLDING_REGISTERS);
                pdu.push(byte_count);
                for w in words {
                    pdu.extend_from_slice(&w.to_be_bytes());
                }

                Some(HandledResponse {
                    channel,
                    slave_id: msg.slave_id,
                    function: msg.function,
                    start_register: start_addr,
                    temperature: included_pv.then_some(temp),
                    raw_register: included_pv.then_some(pv_word),
                    response_frame: encode_ascii_frame(&pdu),
                })
            }
            FUNC_WRITE_SINGLE_REGISTER => {
                if msg.data.len() != 4 {
                    return Some(self.exception_response(
                        channel,
                        msg.slave_id,
                        msg.function,
                        0,
                        EXC_ILLEGAL_DATA_VALUE,
                    ));
                }
                let reg_addr = u16::from_be_bytes([msg.data[0], msg.data[1]]);
                let value = u16::from_be_bytes([msg.data[2], msg.data[3]]);

                if reg_addr == REG_DTA_SV || reg_addr == REG_DTB_SV {
                    self.sv_registers[slave_idx] = value;
                    let mut pdu = Vec::with_capacity(6);
                    pdu.push(msg.slave_id);
                    pdu.push(FUNC_WRITE_SINGLE_REGISTER);
                    pdu.extend_from_slice(&msg.data);
                    Some(HandledResponse {
                        channel,
                        slave_id: msg.slave_id,
                        function: msg.function,
                        start_register: reg_addr,
                        temperature: None,
                        raw_register: Some(value),
                        response_frame: encode_ascii_frame(&pdu),
                    })
                } else {
                    Some(self.exception_response(
                        channel,
                        msg.slave_id,
                        msg.function,
                        reg_addr,
                        EXC_ILLEGAL_DATA_ADDRESS,
                    ))
                }
            }
            _ => Some(self.exception_response(
                channel,
                msg.slave_id,
                msg.function,
                0,
                EXC_ILLEGAL_FUNCTION,
            )),
        }
    }

    fn read_register(addr: u16, pv_word: u16, sv_word: u16) -> Option<u16> {
        match addr {
            REG_DTA_PV | REG_DTB_PV => Some(pv_word),
            REG_DTA_SV | REG_DTB_SV => Some(sv_word),
            // Other valid Delta DTA / DTB status & config registers default to 0x0000.
            0x4702..=REG_DTA_END | 0x1002..=REG_DTB_END => Some(0),
            _ => None,
        }
    }

    fn exception_response(
        &self,
        channel: KapokChannel,
        slave_id: u8,
        function: u8,
        start_register: u16,
        exception_code: u8,
    ) -> HandledResponse {
        let pdu = [slave_id, function | 0x80, exception_code];
        HandledResponse {
            channel,
            slave_id,
            function: function | 0x80,
            start_register,
            temperature: None,
            raw_register: None,
            response_frame: encode_ascii_frame(&pdu),
        }
    }
}
