
# Run on default serial port (COM4, 9600 8N1) using data/sample1.alog
cargo run --release

# Specify a custom serial port and .alog file
cargo run --release -- --port COM4 --file data/sample1.alog

# List detected serial ports or view all options
cargo run --release -- --list-ports
cargo run --release -- --help