use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use anyhow::{Context, Result};
use clap::Parser;

use kapok501_emulator::alog::RoastProfile;
use kapok501_emulator::cli::Cli;
use kapok501_emulator::server::{SessionConfig, print_available_ports, run_serial_server};

fn main() -> Result<()> {
    let cli = Cli::parse();
    cli.validate()?;

    if cli.list_ports {
        return print_available_ports();
    }

    let profile = RoastProfile::load_or_default(cli.file.as_deref())?;

    let running = Arc::new(AtomicBool::new(true));
    {
        let running = Arc::clone(&running);
        ctrlc::set_handler(move || {
            running.store(false, Ordering::Relaxed);
        })
        .context("failed to install Ctrl+C signal handler")?;
    }

    let config = SessionConfig {
        speed: cli.speed,
        loop_playback: cli.loop_playback,
        start_immediately: cli.start_immediately,
        interpolate: !cli.no_interpolate,
        verbose: cli.verbose,
    };

    run_serial_server(&cli.port, cli.baud, profile, config, running)
}
