use std::path::PathBuf;

use anyhow::{Result, bail};
use clap::Parser;

/// Command-line emulator for the Kapok 501 coffee roaster.
///
/// Emulates the 3 Delta DTA/DTB Modbus ASCII temperature controllers on a serial port:
///   - Slave ID 1: Exhaust temperature (ET)
///   - Slave ID 2: Bean temperature (BT)
///   - Slave ID 3: Inlet temperature (Inlet)
#[derive(Debug, Clone, Parser)]
#[command(name = "kapok501_emulator", version, about, long_about = None)]
pub struct Cli {
    /// Serial port to use for Modbus ASCII communication
    #[arg(short = 'p', long = "port", default_value = "COM4")]
    pub port: String,

    /// Serial port baud rate (Kapok 501 default: 9600, 8, N, 1)
    #[arg(short = 'b', long = "baud", default_value_t = 9600)]
    pub baud: u32,

    /// Path to Artisan Scope .alog file for temperature emulation
    /// (defaults to data/sample1.alog if omitted)
    #[arg(short = 'f', long = "file", visible_alias = "alog")]
    pub file: Option<PathBuf>,

    /// Playback speed multiplier (e.g. 2.0 for 2x speed)
    #[arg(short = 's', long = "speed", default_value_t = 1.0, value_parser = parse_positive_speed)]
    pub speed: f64,

    /// Loop temperature profile playback from the beginning when it reaches the end
    #[arg(long = "loop")]
    pub loop_playback: bool,

    /// Start advancing the roast timeline immediately on launch instead of waiting for the first Modbus poll
    #[arg(long = "start-immediately")]
    pub start_immediately: bool,

    /// Step through discrete .alog sample values instead of linearly interpolating between samples
    #[arg(long = "no-interpolate")]
    pub no_interpolate: bool,

    /// List available serial ports on this system and exit
    #[arg(long = "list-ports")]
    pub list_ports: bool,

    /// Print raw Modbus ASCII RX/TX frames and diagnostic details
    #[arg(short = 'v', long = "verbose")]
    pub verbose: bool,
}

fn parse_positive_speed(raw: &str) -> Result<f64, String> {
    let val: f64 = raw
        .parse()
        .map_err(|_| format!("invalid playback speed '{raw}'"))?;
    if !val.is_finite() || val <= 0.0 {
        return Err("playback speed must be a finite number greater than 0".to_string());
    }
    Ok(val)
}

impl Cli {
    pub fn validate(&self) -> Result<()> {
        if self.baud == 0 {
            bail!("baud rate must be greater than 0");
        }
        Ok(())
    }
}
