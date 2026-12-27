use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::path::Path;
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant};

use clap::Parser;
use kapok501_emulator::alog::{RoastProfile, TemperatureReadings, parse_py_literal};
use kapok501_emulator::cli::Cli;
use kapok501_emulator::modbus::{
    EXC_ILLEGAL_DATA_ADDRESS, EXC_ILLEGAL_DATA_VALUE, EXC_ILLEGAL_FUNCTION,
    FUNC_READ_HOLDING_REGISTERS, FUNC_WRITE_SINGLE_REGISTER, Kapok501ModbusSlave,
    ModbusAsciiFramer, REG_DTA_PV, REG_DTA_SV, REG_DTB_PV, decode_ascii_frame,
    encode_ascii_frame, compute_lrc, encode_temp_register,
};
use kapok501_emulator::server::{EmulatorSession, SessionConfig, format_mm_ss, serve_stream};

#[test]
fn modbus_spec_exact_byte_vectors() {
    // Exact request vector from doc/kapok_501_modbus_specs.txt:
    // 3a 30 31 30 33 34 37 30 30 30 30 30 31 42 34 0d 0a
    let req_bytes: &[u8] = &[
        0x3a, 0x30, 0x31, 0x30, 0x33, 0x34, 0x37, 0x30, 0x30, 0x30, 0x30, 0x30, 0x31, 0x42, 0x34,
        0x0d, 0x0a,
    ];
    assert_eq!(req_bytes, b":010347000001B4\r\n");

    let msg = decode_ascii_frame(req_bytes).expect("request frame should decode");
    assert_eq!(msg.slave_id, 1);
    assert_eq!(msg.function, FUNC_READ_HOLDING_REGISTERS);
    assert_eq!(u16::from_be_bytes([msg.data[0], msg.data[1]]), 18176);
    assert_eq!(u16::from_be_bytes([msg.data[2], msg.data[3]]), 1);

    // Exact response vector for 28.5 degrees (285 = 0x011D) from doc/kapok_501_modbus_specs.txt:
    // 3a 30 31 30 33 30 32 30 31 31 44 44 43 0d 0a
    let expected_resp: &[u8] = &[
        0x3a, 0x30, 0x31, 0x30, 0x33, 0x30, 0x32, 0x30, 0x31, 0x31, 0x44, 0x44, 0x43, 0x0d, 0x0a,
    ];
    assert_eq!(expected_resp, b":010302011DDC\r\n");

    let mut slave = Kapok501ModbusSlave::new();
    let readings = TemperatureReadings {
        elapsed_secs: 0.0,
        finished: false,
        exhaust: 28.5,
        bean: 100.0,
        inlet: 150.0,
    };
    let handled = slave
        .handle_request(&msg, &readings)
        .expect("slave 1 should respond");
    assert_eq!(handled.response_frame, expected_resp);

    // Delta DTB manual page 11 LRC example: 01 03 10 00 00 02 -> LRC EA
    assert_eq!(compute_lrc(&[0x01, 0x03, 0x10, 0x00, 0x00, 0x02]), 0xEA);
}

#[test]
fn modbus_all_three_slaves_and_registers() {
    let mut slave = Kapok501ModbusSlave::new();
    let readings = TemperatureReadings {
        elapsed_secs: 10.0,
        finished: false,
        exhaust: 204.8, // 2048 = 0x0800
        bean: 185.9,    // 1859 = 0x0743
        inlet: 211.3,   // 2113 = 0x0841
    };

    for (slave_id, expected_raw) in [(1u8, 2048u16), (2u8, 1859u16), (3u8, 2113u16)] {
        let req_frame = encode_ascii_frame(&[
            slave_id,
            FUNC_READ_HOLDING_REGISTERS,
            (REG_DTA_PV >> 8) as u8,
            (REG_DTA_PV & 0xFF) as u8,
            0x00,
            0x01,
        ]);
        let req = decode_ascii_frame(&req_frame).unwrap();
        let resp = slave.handle_request(&req, &readings).unwrap();
        assert_eq!(resp.raw_register, Some(expected_raw));

        let decoded_resp = decode_ascii_frame(&resp.response_frame).unwrap();
        assert_eq!(decoded_resp.slave_id, slave_id);
        assert_eq!(decoded_resp.function, FUNC_READ_HOLDING_REGISTERS);
        assert_eq!(decoded_resp.data[0], 2); // byte count
        assert_eq!(
            u16::from_be_bytes([decoded_resp.data[1], decoded_resp.data[2]]),
            expected_raw
        );
    }

    // Write SV (register 18177 = 0x4701) on slave 2 and read PV+SV (quantity 2) via DTB alias 0x1000
    let write_sv = decode_ascii_frame(&encode_ascii_frame(&[
        2,
        FUNC_WRITE_SINGLE_REGISTER,
        (REG_DTA_SV >> 8) as u8,
        (REG_DTA_SV & 0xFF) as u8,
        0x08,
        0x98, // 2200 = 220.0 deg
    ]))
    .unwrap();
    let write_resp = slave.handle_request(&write_sv, &readings).unwrap();
    assert_eq!(
        decode_ascii_frame(&write_resp.response_frame).unwrap().data,
        vec![0x47, 0x01, 0x08, 0x98]
    );

    let read_both = decode_ascii_frame(&encode_ascii_frame(&[
        2,
        FUNC_READ_HOLDING_REGISTERS,
        (REG_DTB_PV >> 8) as u8,
        (REG_DTB_PV & 0xFF) as u8,
        0x00,
        0x02,
    ]))
    .unwrap();
    let read_resp = slave.handle_request(&read_both, &readings).unwrap();
    let decoded_both = decode_ascii_frame(&read_resp.response_frame).unwrap();
    assert_eq!(decoded_both.data, vec![4, 0x07, 0x43, 0x08, 0x98]);

    // Unaddressed slave IDs and broadcast 0 must produce no response
    let other_slave = decode_ascii_frame(&encode_ascii_frame(&[4, 0x03, 0x47, 0x00, 0x00, 0x01])).unwrap();
    assert!(slave.handle_request(&other_slave, &readings).is_none());
    let broadcast = decode_ascii_frame(&encode_ascii_frame(&[0, 0x03, 0x47, 0x00, 0x00, 0x01])).unwrap();
    assert!(slave.handle_request(&broadcast, &readings).is_none());
}

#[test]
fn modbus_exception_responses_and_negative_temperatures() {
    assert_eq!(encode_temp_register(-5.2), (-52i16) as u16);

    let mut slave = Kapok501ModbusSlave::new();
    let readings = TemperatureReadings {
        elapsed_secs: 0.0,
        finished: false,
        exhaust: -5.2,
        bean: 0.0,
        inlet: 0.0,
    };

    // Unsupported function 0x04 -> exception 0x01
    let bad_func = decode_ascii_frame(&encode_ascii_frame(&[1, 0x04, 0x47, 0x00, 0x00, 0x01])).unwrap();
    let resp1 = decode_ascii_frame(&slave.handle_request(&bad_func, &readings).unwrap().response_frame).unwrap();
    assert_eq!(resp1.function, 0x84);
    assert_eq!(resp1.data, vec![EXC_ILLEGAL_FUNCTION]);

    // Out-of-range register 0x9999 -> exception 0x02
    let bad_addr = decode_ascii_frame(&encode_ascii_frame(&[1, 0x03, 0x99, 0x99, 0x00, 0x01])).unwrap();
    let resp2 = decode_ascii_frame(&slave.handle_request(&bad_addr, &readings).unwrap().response_frame).unwrap();
    assert_eq!(resp2.function, 0x83);
    assert_eq!(resp2.data, vec![EXC_ILLEGAL_DATA_ADDRESS]);

    // Quantity > 8 -> exception 0x03
    let bad_qty = decode_ascii_frame(&encode_ascii_frame(&[1, 0x03, 0x47, 0x00, 0x00, 0x09])).unwrap();
    let resp3 = decode_ascii_frame(&slave.handle_request(&bad_qty, &readings).unwrap().response_frame).unwrap();
    assert_eq!(resp3.function, 0x83);
    assert_eq!(resp3.data, vec![EXC_ILLEGAL_DATA_VALUE]);
}

#[test]
fn streaming_framer_handles_fragmentation_and_noise() {
    let mut framer = ModbusAsciiFramer::new();
    // Noise + aborted partial frame + two valid frames split across reads
    assert!(framer.push_bytes(b"garbage:0103BROKEN").is_empty());
    assert!(framer.push_bytes(b":0103470").is_empty());
    let out = framer.push_bytes(b"00001B4\r\n:020347000001B3\r\n");
    assert_eq!(
        out,
        vec![
            b":010347000001B4\r\n".to_vec(),
            b":020347000001B3\r\n".to_vec()
        ]
    );
}

#[test]
fn sample1_alog_parses_and_samples_accurately() {
    let profile = RoastProfile::from_file(Path::new("data/sample1.alog"))
        .expect("data/sample1.alog must parse cleanly");

    assert_eq!(profile.unit, "C");
    assert_eq!(profile.roaster_type.as_deref(), Some("KapoK Inlet"));
    assert_eq!(profile.inlet_channel_name.as_deref(), Some("Inlet"));
    assert_eq!(profile.sample_count, 252);
    assert!((profile.duration_secs() - 753.0).abs() < 0.01);

    // Sample 0 (elapsed = 0.0s): ET=204.8, BT=185.9, Inlet=211.3
    let r0 = profile.readings_at(0.0, false, true);
    assert!((r0.exhaust - 204.8).abs() < 1e-6);
    assert!((r0.bean - 185.9).abs() < 1e-6);
    assert!((r0.inlet - 211.3).abs() < 1e-6);
    assert!(!r0.finished);

    // Index 19 (CHARGE, elapsed = 19 * 3.0 = 57.0s): CHARGE_ET=215.3, CHARGE_BT=195.1, Inlet=254.2
    let r_charge = profile.readings_at(57.0, false, true);
    assert!((r_charge.exhaust - 215.3).abs() < 0.05);
    assert!((r_charge.bean - 195.1).abs() < 0.05);
    assert!((r_charge.inlet - 254.2).abs() < 0.05);

    // Midpoint between sample 0 (0.0s: ET=204.8) and sample 1 (3.0s: ET=205.4) -> 205.1 interpolated, 204.8 stepped
    let r_mid_interp = profile.readings_at(1.5, false, true);
    assert!((r_mid_interp.exhaust - 205.1).abs() < 0.02);
    let r_mid_step = profile.readings_at(1.5, false, false);
    assert!((r_mid_step.exhaust - 204.8).abs() < 1e-6);

    // Past end of profile: holds final sample (ET=231.1, BT=202.8, Inlet=283.2) when loop=false
    let r_end = profile.readings_at(900.0, false, true);
    assert!(r_end.finished);
    assert!((r_end.exhaust - 231.1).abs() < 1e-6);
    assert!((r_end.bean - 202.8).abs() < 1e-6);
    assert!((r_end.inlet - 283.2).abs() < 1e-6);

    // When loop=true, wraps modulo duration (~753.0s), so 753.0s wraps back to 0.0s
    let r_loop = profile.readings_at(profile.duration_secs(), true, true);
    assert!(!r_loop.finished);
    assert!((r_loop.exhaust - 204.8).abs() < 0.01);
}

#[test]
fn python_literal_edge_cases_and_missing_inlet() {
    let custom_alog = r#"{
        'mode': 'F',
        'notes': "Farmer's \"Reserve\" \u00b0F",
        'tuple_field': (1, 2, True, None,),
        'timex': [-6.0, -3.0, 0.0],
        'temp1': [390.0, -1.0, 410.0],
        'temp2': [350.0, 340.0, 330.0],
        'extratemp1': [[-1.0, -1.0, -1.0]],
    }"#;

    let val = parse_py_literal(custom_alog).expect("custom python literal should parse");
    assert!(val.as_dict().is_some());

    let profile = RoastProfile::from_alog_str(custom_alog, "custom.alog").unwrap();
    assert_eq!(profile.unit, "F");
    assert!(profile.inlet_channel_name.is_none());

    // At elapsed 3.0s (profile_time = -3.0), temp1 had -1.0 sentinel so it interpolates cleanly between 390 and 410 -> 400.0
    let r = profile.readings_at(3.0, false, true);
    assert!((r.exhaust - 400.0).abs() < 1e-6);
    assert!((r.bean - 340.0).abs() < 1e-6);
    assert_eq!(r.inlet, 0.0);
}

#[test]
fn cli_defaults_to_com4_and_parses_options() {
    let default_cli = Cli::try_parse_from(["kapok501_emulator"]).unwrap();
    assert_eq!(default_cli.port, "COM4");
    assert_eq!(default_cli.baud, 9600);
    assert!(default_cli.file.is_none());
    assert!((default_cli.speed - 1.0).abs() < 1e-9);

    let custom_cli = Cli::try_parse_from([
        "kapok501_emulator",
        "--port",
        "COM7",
        "--baud",
        "38400",
        "--alog",
        "data/sample1.alog",
        "--speed",
        "2.5",
        "--loop",
        "-v",
    ])
    .unwrap();
    assert_eq!(custom_cli.port, "COM7");
    assert_eq!(custom_cli.baud, 38400);
    assert_eq!(
        custom_cli.file.as_deref(),
        Some(Path::new("data/sample1.alog"))
    );
    assert!((custom_cli.speed - 2.5).abs() < 1e-9);
    assert!(custom_cli.loop_playback);
    assert!(custom_cli.verbose);

    assert!(Cli::try_parse_from(["kapok501_emulator", "--speed", "0"]).is_err());
    assert!(Cli::try_parse_from(["kapok501_emulator", "--speed", "-2"]).is_err());
    assert_eq!(format_mm_ss(59.96), "01:00.0");
}

struct MockSerialStream {
    rx_actions: VecDeque<io::Result<Vec<u8>>>,
    tx_written: Vec<u8>,
}

impl Read for MockSerialStream {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        match self.rx_actions.pop_front() {
            Some(Ok(bytes)) => {
                let len = bytes.len().min(buf.len());
                buf[..len].copy_from_slice(&bytes[..len]);
                if len < bytes.len() {
                    self.rx_actions
                        .push_front(Ok(bytes[len..].to_vec()));
                }
                Ok(len)
            }
            Some(Err(e)) => Err(e),
            None => Ok(0), // EOF terminates loop cleanly
        }
    }
}

impl Write for MockSerialStream {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.tx_written.extend_from_slice(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[test]
fn end_to_end_session_and_serial_stream_simulation() {
    let profile = RoastProfile::from_file(Path::new("data/sample1.alog")).unwrap();
    let t0 = Instant::now();
    let mut session = EmulatorSession::new(profile.clone(), SessionConfig::default(), t0);

    // Poll Slave 1 (ET), Slave 2 (BT), Slave 3 (Inlet) at t0 (first poll starts clock at 0.0s)
    let mut out = Vec::new();
    let handled_t0 = session
        .process_chunk(
            b":010347000001B4\r\n:020347000001B3\r\n:030347000001B2\r\n",
            t0,
            &mut out,
        )
        .unwrap();
    assert_eq!(handled_t0.len(), 3);
    assert_eq!(handled_t0[0].raw_register, Some(2048)); // 204.8 C
    assert_eq!(handled_t0[1].raw_register, Some(1859)); // 185.9 C
    assert_eq!(handled_t0[2].raw_register, Some(2113)); // 211.3 C

    // Advance 57 seconds to CHARGE and poll Slave 2 (BT -> 195.1 C = 1951)
    out.clear();
    let handled_charge = session
        .process_chunk(b":020347000001B3\r\n", t0 + Duration::from_secs(57), &mut out)
        .unwrap();
    assert_eq!(handled_charge.len(), 1);
    assert_eq!(handled_charge[0].raw_register, Some(1951));

    // Also test serve_stream across serial read timeouts and split chunks
    let mut mock_port = MockSerialStream {
        rx_actions: VecDeque::from([
            Ok(b":010347".to_vec()),
            Err(io::Error::new(io::ErrorKind::TimedOut, "serial timeout")),
            Ok(b"000001B4\r\n".to_vec()),
        ]),
        tx_written: Vec::new(),
    };
    let mut stream_session = EmulatorSession::new(profile, SessionConfig::default(), Instant::now());
    let running = AtomicBool::new(true);
    serve_stream(&mut mock_port, &mut stream_session, &running).unwrap();

    let decoded = decode_ascii_frame(&mock_port.tx_written).unwrap();
    assert_eq!(decoded.slave_id, 1);
    assert_eq!(decoded.function, FUNC_READ_HOLDING_REGISTERS);
    assert_eq!(decoded.data, vec![2, 0x08, 0x00]); // 2048 = 0x0800
}
