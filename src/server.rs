use std::io::{self, Read, Write};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use anyhow::{Context, Result, anyhow};
use serialport::{DataBits, FlowControl, Parity, StopBits};

use crate::alog::RoastProfile;
use crate::modbus::{
    HandledResponse, Kapok501ModbusSlave, ModbusAsciiFramer, decode_ascii_frame,
    encode_temp_register,
};

/// Runtime settings controlling profile playback and logging.
#[derive(Debug, Clone)]
pub struct SessionConfig {
    pub speed: f64,
    pub loop_playback: bool,
    pub start_immediately: bool,
    pub interpolate: bool,
    pub verbose: bool,
}

impl Default for SessionConfig {
    fn default() -> Self {
        Self {
            speed: 1.0,
            loop_playback: false,
            start_immediately: false,
            interpolate: true,
            verbose: false,
        }
    }
}

/// Stateful Modbus ASCII emulator session coupling a `RoastProfile` timeline with
/// the 3 Kapok 501 slave controllers.
pub struct EmulatorSession {
    profile: RoastProfile,
    config: SessionConfig,
    framer: ModbusAsciiFramer,
    slave: Kapok501ModbusSlave,
    playback_start: Option<Instant>,
    logged_finish: bool,
}

impl EmulatorSession {
    pub fn new(profile: RoastProfile, config: SessionConfig, now: Instant) -> Self {
        let playback_start = config.start_immediately.then_some(now);
        Self {
            profile,
            config,
            framer: ModbusAsciiFramer::new(),
            slave: Kapok501ModbusSlave::new(),
            playback_start,
            logged_finish: false,
        }
    }

    pub fn profile(&self) -> &RoastProfile {
        &self.profile
    }

    /// Feed a chunk of received serial bytes at timestamp `now`, write any Modbus ASCII
    /// responses to `out`, and return all handled responses.
    pub fn process_chunk<W: Write>(
        &mut self,
        chunk: &[u8],
        now: Instant,
        out: &mut W,
    ) -> io::Result<Vec<HandledResponse>> {
        let frames = self.framer.push_bytes(chunk);
        let mut handled_list = Vec::new();

        for raw_frame in frames {
            let msg = match decode_ascii_frame(&raw_frame) {
                Ok(m) => m,
                Err(err) => {
                    if self.config.verbose {
                        eprintln!(
                            "[WARN] Dropping invalid Modbus ASCII frame {:?}: {}",
                            format_ascii_lossy(&raw_frame),
                            err
                        );
                    }
                    continue;
                }
            };

            // Start playback timer on the first valid poll to one of our slaves (1, 2, 3).
            if self.playback_start.is_none() && (1..=3).contains(&msg.slave_id) {
                self.playback_start = Some(now);
                println!("[00:00.0] First Modbus request received — starting roast playback.");
            }

            let elapsed_secs = self.playback_start.map_or(0.0, |start| {
                now.saturating_duration_since(start).as_secs_f64() * self.config.speed
            });

            let readings = self.profile.readings_at(
                elapsed_secs,
                self.config.loop_playback,
                self.config.interpolate,
            );

            if let Some(handled) = self.slave.handle_request(&msg, &readings) {
                out.write_all(&handled.response_frame)?;
                out.flush()?;

                self.log_exchange(&raw_frame, &handled, readings.elapsed_secs);

                if readings.finished && !self.logged_finish {
                    self.logged_finish = true;
                    println!(
                        "[{}] Roast profile reached end — holding final temperature readings.",
                        format_mm_ss(readings.elapsed_secs)
                    );
                }

                handled_list.push(handled);
            } else if self.config.verbose {
                println!(
                    "[{}] Ignored request for unemulated slave ID {} ({})",
                    format_mm_ss(readings.elapsed_secs),
                    msg.slave_id,
                    format_ascii_lossy(&raw_frame)
                );
            }
        }

        Ok(handled_list)
    }

    fn log_exchange(&self, raw_req: &[u8], handled: &HandledResponse, elapsed_secs: f64) {
        let ts = format_mm_ss(elapsed_secs);
        let unit = &self.profile.unit;

        if self.config.verbose {
            match (handled.temperature, handled.raw_register) {
                (Some(temp), Some(raw)) => {
                    println!(
                        "[{}] RX {} -> TX {} | Slave {} ({:<5}) = {:5.1} °{} (0x{:04X})",
                        ts,
                        format_ascii_lossy(raw_req),
                        format_ascii_lossy(&handled.response_frame),
                        handled.slave_id,
                        handled.channel.label(),
                        temp,
                        unit,
                        raw
                    );
                }
                _ => {
                    println!(
                        "[{}] RX {} -> TX {} | Slave {} ({:<5}) func 0x{:02X} reg {}",
                        ts,
                        format_ascii_lossy(raw_req),
                        format_ascii_lossy(&handled.response_frame),
                        handled.slave_id,
                        handled.channel.label(),
                        handled.function,
                        handled.start_register
                    );
                }
            }
        } else if let (Some(temp), Some(raw)) = (handled.temperature, handled.raw_register) {
            println!(
                "[{}] Slave {} ({:<5}) Reg {} -> {:5.1} °{} (raw {:4}, 0x{:04X})",
                ts,
                handled.slave_id,
                handled.channel.label(),
                handled.start_register,
                temp,
                unit,
                raw as i16,
                raw
            );
        } else {
            println!(
                "[{}] Slave {} ({:<5}) Func 0x{:02X} Reg {}",
                ts,
                handled.slave_id,
                handled.channel.label(),
                handled.function,
                handled.start_register
            );
        }
    }
}

/// Serve a stream (`Read + Write`, such as an open serial port) until `running` becomes `false`
/// or an unrecoverable I/O error / EOF occurs.
pub fn serve_stream<S: Read + Write>(
    stream: &mut S,
    session: &mut EmulatorSession,
    running: &AtomicBool,
) -> Result<()> {
    let mut read_buf = [0u8; 256];
    while running.load(Ordering::Relaxed) {
        match stream.read(&mut read_buf) {
            Ok(0) => break,
            Ok(n) => {
                session
                    .process_chunk(&read_buf[..n], Instant::now(), stream)
                    .context("failed while writing Modbus ASCII response to serial port")?;
            }
            Err(err)
                if matches!(
                    err.kind(),
                    io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(err) => {
                return Err(err).context("serial port read error");
            }
        }
    }
    Ok(())
}

/// Open the configured serial port (`8, N, 1`, Modbus ASCII) and run the Kapok 501 emulator.
pub fn run_serial_server(
    port_name: &str,
    baud_rate: u32,
    profile: RoastProfile,
    config: SessionConfig,
    running: Arc<AtomicBool>,
) -> Result<()> {
    let mut port = serialport::new(port_name, baud_rate)
        .data_bits(DataBits::Eight)
        .parity(Parity::None)
        .stop_bits(StopBits::One)
        .flow_control(FlowControl::None)
        .timeout(Duration::from_millis(100))
        .open()
        .map_err(|e| {
            let detected = detected_ports_summary();
            anyhow!(
                "failed to open serial port '{}' at {} baud (8, N, 1): {}\nDetected serial ports: {}\nHint: use --port <PORT> to specify a serial port (or --list-ports to inspect).",
                port_name,
                baud_rate,
                e,
                detected
            )
        })?;

    print_startup_banner(port_name, baud_rate, &profile, &config);

    let mut session = EmulatorSession::new(profile, config, Instant::now());
    serve_stream(&mut port, &mut session, &running)?;

    println!("Shutting down Kapok 501 emulator.");
    Ok(())
}

/// Print all serial ports detected on the host machine.
pub fn print_available_ports() -> Result<()> {
    let ports = serialport::available_ports().context("failed to enumerate serial ports")?;
    if ports.is_empty() {
        println!("No serial ports detected.");
        return Ok(());
    }
    println!("Available serial ports:");
    for p in ports {
        let detail = match p.port_type {
            serialport::SerialPortType::UsbPort(info) => {
                let prod = info.product.unwrap_or_else(|| "USB Serial".to_string());
                format!("USB ({prod}, VID:{:04X} PID:{:04X})", info.vid, info.pid)
            }
            serialport::SerialPortType::PciPort => "PCI".to_string(),
            serialport::SerialPortType::BluetoothPort => "Bluetooth".to_string(),
            serialport::SerialPortType::Unknown => "Standard / Virtual".to_string(),
        };
        println!("  {:<10} {}", p.port_name, detail);
    }
    Ok(())
}

fn detected_ports_summary() -> String {
    match serialport::available_ports() {
        Ok(ports) if !ports.is_empty() => ports
            .into_iter()
            .map(|p| p.port_name)
            .collect::<Vec<_>>()
            .join(", "),
        _ => "none".to_string(),
    }
}

fn print_startup_banner(
    port_name: &str,
    baud_rate: u32,
    profile: &RoastProfile,
    config: &SessionConfig,
) {
    let initial = profile.readings_at(0.0, config.loop_playback, config.interpolate);
    let inlet_note = match &profile.inlet_channel_name {
        Some(name) => format!("channel '{}'", name),
        None => "no extra inlet channel in .alog (defaulting to 0.0)".to_string(),
    };

    println!("Kapok 501 Coffee Roaster Emulator (Modbus ASCII)");
    println!("  Serial port : {} ({}, 8, N, 1)", port_name, baud_rate);
    println!(
        "  Profile     : {} ({} samples, duration {}, unit °{})",
        profile.source_name,
        profile.sample_count,
        format_mm_ss(profile.duration_secs()),
        profile.unit
    );
    println!(
        "  Slaves      : ID 1 = Exhaust (ET), ID 2 = Bean (BT), ID 3 = Inlet ({})",
        inlet_note
    );
    println!(
        "  Playback    : speed {:.2}x, loop={}, interpolate={}, start={}",
        config.speed,
        config.loop_playback,
        config.interpolate,
        if config.start_immediately {
            "immediate"
        } else {
            "on first Modbus poll"
        }
    );
    println!(
        "  Initial PV  : ET = {:.1} °{} (0x{:04X}) | BT = {:.1} °{} (0x{:04X}) | Inlet = {:.1} °{} (0x{:04X})",
        initial.exhaust,
        profile.unit,
        encode_temp_register(initial.exhaust),
        initial.bean,
        profile.unit,
        encode_temp_register(initial.bean),
        initial.inlet,
        profile.unit,
        encode_temp_register(initial.inlet),
    );
    println!("Listening for Modbus ASCII requests... (Press Ctrl+C to stop)");
}

/// Format elapsed seconds as `MM:SS.t` using integer tenths of a second to avoid `00:60.0` rounding.
pub fn format_mm_ss(secs: f64) -> String {
    let tenths = (secs.max(0.0) * 10.0).round() as u64;
    let mins = tenths / 600;
    let rem = tenths % 600;
    format!("{:02}:{:02}.{}", mins, rem / 10, rem % 10)
}

fn format_ascii_lossy(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() + 4);
    for &b in bytes {
        match b {
            b'\r' => out.push_str("\\r"),
            b'\n' => out.push_str("\\n"),
            0x20..=0x7E => out.push(b as char),
            _ => out.push_str(&format!("\\x{:02X}", b)),
        }
    }
    out
}
