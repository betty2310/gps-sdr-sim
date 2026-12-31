//! Receive-only USB/UART -> raw UBX TCP fanout; never configures the receiver.
//!
//! One process owns the serial port. Slow clients are disconnected instead of
//! accumulating old GPS timestamps. Read-only identity/RF/time-pulse polls expose
//! diagnostics; clients cannot write configuration or reset commands.

mod bridge;
mod sys;
mod ubx;

use std::error::Error;
use std::io::{self, Write};
use std::net::TcpListener;
use std::process::ExitCode;

const USAGE: &str = "\
Receive-only USB/UART -> raw UBX TCP fanout; never configures the receiver.

usage: ubx_tcp_bridge --serial PATH [--baud RATE] [--host ADDR] [--port PORT] [--pps]

  --serial PATH  serial device of the u-blox receiver (required)
  --baud RATE    UART baud rate (default 115200)
  --host ADDR    TCP listen address (default 127.0.0.1)
  --port PORT    TCP listen port (default 5019)
  --pps          poll next-pulse labels at 10 Hz and TP5/VALGET/leap readbacks;
                 no configuration writes
  -h, --help     show this help
";

struct Options {
    serial: String,
    baud: u32,
    host: String,
    port: u16,
    pps: bool,
}

/// Returns None when help was requested.
fn parse_options() -> Result<Option<Options>, lexopt::Error> {
    use lexopt::prelude::*;
    let mut serial = None;
    let (mut baud, mut host, mut port, mut pps) = (115_200, "127.0.0.1".to_owned(), 5019, false);
    let mut parser = lexopt::Parser::from_env();
    while let Some(argument) = parser.next()? {
        match argument {
            Long("serial") => serial = Some(parser.value()?.string()?),
            Long("baud") => baud = parser.value()?.parse()?,
            Long("host") => host = parser.value()?.string()?,
            Long("port") => port = parser.value()?.parse()?,
            Long("pps") => pps = true,
            Short('h') | Long("help") => return Ok(None),
            _ => return Err(argument.unexpected()),
        }
    }
    let serial = serial.ok_or("--serial is required")?;
    Ok(Some(Options { serial, baud, host, port, pps }))
}

fn json_string(text: &str) -> String {
    let mut quoted = String::from('"');
    for character in text.chars() {
        match character {
            '"' | '\\' => quoted.extend(['\\', character]),
            '\0'..='\x1f' => quoted.push_str(&format!("\\u{:04x}", u32::from(character))),
            _ => quoted.push(character),
        }
    }
    quoted.push('"');
    quoted
}

fn run(options: &Options) -> Result<(), Box<dyn Error>> {
    let stop = sys::stop_signal()?;
    let serial = sys::open_serial(&options.serial, options.baud)
        .map_err(|error| format!("could not open port {}: {error}", options.serial))?;
    let listener = TcpListener::bind((options.host.as_str(), options.port))
        .map_err(|error| format!("could not listen on {}:{}: {error}", options.host, options.port))?;
    listener.set_nonblocking(true)?;

    // A closed stdout must not stop the stream, so its errors are ignored.
    let _ = writeln!(
        io::stdout(),
        r#"{{"event": "ready", "serial": {}, "endpoint": {}, "pps_polling": {}, "receiver_configuration_changed": false}}"#,
        json_string(&options.serial),
        json_string(&format!("{}:{}", options.host, listener.local_addr()?.port())),
        options.pps,
    );
    let mut counters = bridge::Counters::default();
    let result = bridge::run(&serial, &listener, &stop, options.pps, &mut counters);
    let _ = writeln!(
        io::stdout(),
        r#"{{"event": "stopped", "serial_bytes": {}, "connections": {}, "slow_clients": {}}}"#,
        counters.serial_bytes, counters.connections, counters.slow_clients,
    );
    result.map_err(|error| format!("{}: {error}", options.serial).into())
}

fn main() -> ExitCode {
    let options = match parse_options() {
        Ok(Some(options)) => options,
        Ok(None) => {
            print!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Err(error) => {
            eprintln!("ubx_tcp_bridge: {error}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    match run(&options) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("ubx_tcp_bridge: {error}");
            ExitCode::FAILURE
        }
    }
}
