//! One thread, one poll loop: serial in, fanout to every client.

use std::collections::VecDeque;
use std::fs::File;
use std::io::{self, ErrorKind, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::time::{Duration, Instant};

use libc::{POLLIN, POLLOUT};

use crate::{sys, ubx};

const DIAGNOSTIC_PERIOD: Duration = Duration::from_secs(5);
const PULSE_PERIOD: Duration = Duration::from_millis(100);
const READ_SIZE: usize = 16 * 1024;
const MAX_CLIENTS: usize = 32;

// A client that cannot keep up is disconnected, never fed old GPS timestamps.
// These bound what the bridge and its kernel send buffer hold. The client's own
// receive buffer (up to about 400 KB on macOS) fills first and is invisible here.
const MAX_BACKLOG_BYTES: usize = 64 * 1024;
const MAX_BACKLOG_AGE: Duration = Duration::from_secs(1);
const SEND_BUFFER: libc::c_int = 16 * 1024;

#[derive(Default)]
pub struct Counters {
    pub serial_bytes: u64,
    pub connections: u64,
    pub slow_clients: u64,
}

/// A fixed-rate deadline that does not drift and never bursts to catch up.
struct Timer {
    period: Duration,
    due: Instant,
}

impl Timer {
    fn expired(&mut self, now: Instant) -> bool {
        if now < self.due {
            return false;
        }
        self.due += self.period;
        if self.due <= now {
            self.due = now + self.period;
        }
        true
    }
}

/// Writes as much of the queue as the descriptor accepts without blocking.
fn drain(queue: &mut VecDeque<u8>, mut output: impl Write) -> io::Result<()> {
    while !queue.is_empty() {
        match output.write(queue.as_slices().0) {
            Ok(0) => return Err(ErrorKind::WriteZero.into()),
            Ok(sent) => drop(queue.drain(..sent)),
            Err(error) if error.kind() == ErrorKind::WouldBlock => break,
            Err(error) if error.kind() == ErrorKind::Interrupted => {}
            Err(error) => return Err(error),
        }
    }
    Ok(())
}

enum Closed {
    Gone,
    Slow,
}

struct Client {
    stream: TcpStream,
    backlog: VecDeque<u8>,
    behind_since: Option<Instant>,
}

impl Client {
    fn new(stream: TcpStream) -> io::Result<Self> {
        stream.set_nonblocking(true)?;
        stream.set_nodelay(true)?;
        sys::set_send_buffer(&stream, SEND_BUFFER)?;
        Ok(Self { stream, backlog: VecDeque::new(), behind_since: None })
    }

    fn interest(&self) -> libc::pollfd {
        let write = if self.backlog.is_empty() { 0 } else { POLLOUT };
        sys::interest(&self.stream, POLLIN | write)
    }

    fn service(&mut self, events: libc::c_short, chunk: &[u8], now: Instant) -> Result<(), Closed> {
        if events & !POLLOUT != 0 {
            // EOF, an error, or any client write closes this read-only stream.
            let _ = self.stream.read(&mut [0; 1024]);
            return Err(Closed::Gone);
        }
        self.send(chunk).map_err(|_| Closed::Gone)?;
        if self.backlog.is_empty() {
            self.behind_since = None;
            return Ok(());
        }
        let since = *self.behind_since.get_or_insert(now);
        if self.backlog.len() > MAX_BACKLOG_BYTES || now - since >= MAX_BACKLOG_AGE {
            return Err(Closed::Slow);
        }
        Ok(())
    }

    /// Hands bytes straight to the kernel; only what it refuses is copied.
    fn send(&mut self, mut chunk: &[u8]) -> io::Result<()> {
        drain(&mut self.backlog, &self.stream)?;
        while self.backlog.is_empty() && !chunk.is_empty() {
            match self.stream.write(chunk) {
                Ok(0) => return Err(ErrorKind::WriteZero.into()),
                Ok(sent) => chunk = &chunk[sent..],
                Err(error) if error.kind() == ErrorKind::WouldBlock => break,
                Err(error) if error.kind() == ErrorKind::Interrupted => {}
                Err(error) => return Err(error),
            }
        }
        self.backlog.extend(chunk);
        Ok(())
    }
}

/// Reads what the port holds. An error means the receiver is gone.
fn read_serial(mut serial: &File, events: libc::c_short, buffer: &mut [u8]) -> io::Result<usize> {
    if events & !POLLOUT == 0 {
        return Ok(0);
    }
    match serial.read(buffer) {
        Ok(0) => Err(io::Error::new(ErrorKind::UnexpectedEof, "receiver disconnected")),
        Err(error) if matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::Interrupted) => {
            if events & !(POLLIN | POLLOUT) != 0 {
                return Err(io::Error::new(ErrorKind::UnexpectedEof, "receiver disconnected"));
            }
            Ok(0)
        }
        result => result,
    }
}

/// Runs until the stop pipe is readable or the receiver fails.
pub fn run(
    serial: &File,
    listener: &TcpListener,
    stop: &io::PipeReader,
    pps: bool,
    counters: &mut Counters,
) -> io::Result<()> {
    const STOP: usize = 0;
    const SERIAL: usize = 1;
    const LISTENER: usize = 2;
    const CLIENTS: usize = 3;

    let diagnostic_frames = ubx::diagnostic_polls(pps);
    let pulse_frame = ubx::pulse_poll();
    let start = Instant::now();
    let mut diagnostics = Timer { period: DIAGNOSTIC_PERIOD, due: start };
    let mut pulses = pps.then_some(Timer { period: PULSE_PERIOD, due: start });

    let mut buffer = vec![0; READ_SIZE];
    let mut requests = VecDeque::new();
    let mut clients: Vec<Client> = Vec::new();
    let mut fds = Vec::new();

    loop {
        // Polls wait while the receiver is not accepting earlier ones, so
        // they neither pile up nor delay the stream.
        let now = Instant::now();
        if requests.is_empty() {
            if diagnostics.expired(now) {
                requests.extend(&diagnostic_frames);
            }
            if pulses.as_mut().is_some_and(|timer| timer.expired(now)) {
                requests.extend(&pulse_frame);
            }
            drain(&mut requests, serial)?;
        }

        let poll_due = requests
            .is_empty()
            .then(|| pulses.as_ref().map_or(diagnostics.due, |timer| timer.due.min(diagnostics.due)));
        let stall_due = clients.iter().filter_map(|c| c.behind_since).min().map(|t| t + MAX_BACKLOG_AGE);
        let deadline = poll_due.into_iter().chain(stall_due).min();

        fds.clear();
        fds.push(sys::interest(stop, POLLIN));
        fds.push(sys::interest(serial, if requests.is_empty() { POLLIN } else { POLLIN | POLLOUT }));
        fds.push(sys::interest(listener, if clients.len() < MAX_CLIENTS { POLLIN } else { 0 }));
        fds.extend(clients.iter().map(Client::interest));
        sys::wait(&mut fds, deadline.map(|due| due.saturating_duration_since(Instant::now())))?;

        if fds[STOP].revents != 0 {
            return Ok(());
        }
        let received = read_serial(serial, fds[SERIAL].revents, &mut buffer)?;
        counters.serial_bytes += received as u64;
        let now = Instant::now();
        let mut events = fds[CLIENTS..].iter().map(|fd| fd.revents);
        clients.retain_mut(|client| {
            match client.service(events.next().unwrap_or(0), &buffer[..received], now) {
                Ok(()) => true,
                Err(Closed::Gone) => false,
                Err(Closed::Slow) => {
                    counters.slow_clients += 1;
                    false
                }
            }
        });
        if fds[SERIAL].revents & POLLOUT != 0 {
            drain(&mut requests, serial)?;
        }
        if fds[LISTENER].revents != 0 {
            // A connection that already failed is the client's problem only.
            if let Ok(client) = listener.accept().and_then(|(stream, _)| Client::new(stream)) {
                clients.push(client);
                counters.connections += 1;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A client that never reads, with the kernel buffers already full.
    fn stalled_client() -> (Client, TcpStream) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let peer = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        let mut client = Client::new(listener.accept().unwrap().0).unwrap();
        loop {
            client.send(&[0; 512]).unwrap();
            if !client.backlog.is_empty() {
                // The kernel may still be moving bytes to the peer's buffer.
                std::thread::sleep(Duration::from_millis(50));
                client.send(&[]).unwrap();
                if !client.backlog.is_empty() {
                    return (client, peer);
                }
            }
        }
    }

    #[test]
    fn a_small_backlog_is_dropped_once_it_is_old() {
        let (mut client, _peer) = stalled_client();
        let start = Instant::now();
        let almost = start + MAX_BACKLOG_AGE - Duration::from_millis(1);
        assert!(client.service(0, &[], start).is_ok());
        assert!(client.service(0, &[], almost).is_ok());
        assert!(matches!(client.service(0, &[], start + MAX_BACKLOG_AGE), Err(Closed::Slow)));
    }

    #[test]
    fn a_large_backlog_is_dropped_at_once() {
        let (mut client, _peer) = stalled_client();
        let chunk = [0; 2 * MAX_BACKLOG_BYTES];
        assert!(matches!(client.service(0, &chunk, Instant::now()), Err(Closed::Slow)));
    }

    #[test]
    fn a_timer_keeps_its_phase_and_skips_missed_ticks() {
        let start = Instant::now();
        let mut timer = Timer { period: PULSE_PERIOD, due: start };
        assert!(timer.expired(start + PULSE_PERIOD / 4));
        assert_eq!(timer.due, start + PULSE_PERIOD);
        let late = start + PULSE_PERIOD * 10;
        assert!(timer.expired(late));
        assert_eq!(timer.due, late + PULSE_PERIOD);
    }
}
