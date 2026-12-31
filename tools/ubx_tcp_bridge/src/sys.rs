//! The few POSIX calls std does not cover. All unsafe code lives here.

use std::fs::{File, OpenOptions};
use std::io;
use std::mem::MaybeUninit;
use std::net::TcpStream;
use std::os::fd::{AsRawFd, IntoRawFd, RawFd};
use std::os::unix::fs::OpenOptionsExt;
use std::sync::atomic::{AtomicI32, Ordering};
use std::time::Duration;

fn check(status: libc::c_int) -> io::Result<libc::c_int> {
    if status < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(status)
    }
}

/// Opens a serial port raw, 8N1, non-blocking and exclusively owned.
pub fn open_serial(path: &str, baud: u32) -> io::Result<File> {
    let port = OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NOCTTY | libc::O_NONBLOCK)
        .open(path)?;
    // flock excludes other flock users such as pyserial; TIOCEXCL excludes
    // every later open by a non-root process.
    port.try_lock().map_err(io::Error::from)?;
    let fd = port.as_raw_fd();
    // SAFETY: fd is open for the whole function, and tcgetattr initialises
    // the termios before it is read.
    unsafe {
        check(libc::ioctl(fd, libc::TIOCEXCL as _))?;
        let mut tty = MaybeUninit::<libc::termios>::uninit();
        check(libc::tcgetattr(fd, tty.as_mut_ptr()))?;
        let mut tty = tty.assume_init();
        libc::cfmakeraw(&mut tty);
        tty.c_iflag &= !(libc::IXOFF | libc::IXANY);
        tty.c_cflag &= !(libc::CSTOPB | libc::CRTSCTS);
        tty.c_cflag |= libc::CLOCAL | libc::CREAD;
        // With VMIN 1 an empty port reads EAGAIN, so 0 always means hangup.
        tty.c_cc[libc::VMIN] = 1;
        tty.c_cc[libc::VTIME] = 0;
        set_line(fd, &mut tty, baud)?;
        check(libc::tcflush(fd, libc::TCIFLUSH))?;
    }
    Ok(port)
}

/// SAFETY: fd must be an open terminal.
#[cfg(target_os = "macos")]
unsafe fn set_line(fd: RawFd, tty: &mut libc::termios, baud: u32) -> io::Result<()> {
    const IOSSIOSPEED: libc::c_ulong = 0x8008_5402; // _IOW('T', 2, speed_t)
    const STANDARD: [u32; 14] = [
        1200, 1800, 2400, 4800, 7200, 9600, 14400, 19200, 28800, 38400, 57600, 76800, 115_200,
        230_400,
    ];
    let speed = libc::speed_t::from(baud);
    let standard = STANDARD.contains(&baud);
    unsafe {
        check(libc::cfsetspeed(tty, if standard { speed } else { libc::B9600 }))?;
        check(libc::tcsetattr(fd, libc::TCSANOW, tty))?;
        if !standard {
            // termios stops at 230400; the driver takes other rates here.
            check(libc::ioctl(fd, IOSSIOSPEED, &raw const speed))?;
        }
    }
    Ok(())
}

/// SAFETY: fd must be an open terminal.
#[cfg(target_os = "linux")]
unsafe fn set_line(fd: RawFd, tty: &mut libc::termios, baud: u32) -> io::Result<()> {
    unsafe {
        check(libc::tcsetattr(fd, libc::TCSANOW, tty))?;
        // BOTHER takes any numeric rate, standard or not.
        let mut line = MaybeUninit::<libc::termios2>::uninit();
        check(libc::ioctl(fd, libc::TCGETS2, line.as_mut_ptr()))?;
        let mut line = line.assume_init();
        line.c_cflag = (line.c_cflag & !(libc::CBAUD | libc::CIBAUD)) | libc::BOTHER;
        line.c_ispeed = baud;
        line.c_ospeed = baud;
        check(libc::ioctl(fd, libc::TCSETS2, &raw const line))?;
    }
    Ok(())
}

pub fn set_send_buffer(stream: &TcpStream, bytes: libc::c_int) -> io::Result<()> {
    // SAFETY: the pointer and length describe one live c_int.
    check(unsafe {
        libc::setsockopt(
            stream.as_raw_fd(),
            libc::SOL_SOCKET,
            libc::SO_SNDBUF,
            (&raw const bytes).cast(),
            size_of::<libc::c_int>() as libc::socklen_t,
        )
    })?;
    Ok(())
}

pub fn interest(fd: &impl AsRawFd, events: libc::c_short) -> libc::pollfd {
    libc::pollfd { fd: fd.as_raw_fd(), events, revents: 0 }
}

/// Waits for events; None waits forever. A signal counts as an empty wakeup.
pub fn wait(fds: &mut [libc::pollfd], timeout: Option<Duration>) -> io::Result<()> {
    // Round up: a truncated timeout would spin until the deadline passes.
    let millis = timeout.map_or(-1, |t| {
        i32::try_from(t.as_nanos().div_ceil(1_000_000)).unwrap_or(i32::MAX)
    });
    // SAFETY: the pointer and length come from one live slice.
    match check(unsafe { libc::poll(fds.as_mut_ptr(), fds.len() as libc::nfds_t, millis) }) {
        Err(error) if error.kind() == io::ErrorKind::Interrupted => {
            for fd in fds {
                fd.revents = 0;
            }
            Ok(())
        }
        result => result.map(drop),
    }
}

static STOP_PIPE: AtomicI32 = AtomicI32::new(-1);

extern "C" fn request_stop(_: libc::c_int) {
    // SAFETY: write is async-signal-safe and the descriptor is never closed.
    unsafe { libc::write(STOP_PIPE.load(Ordering::Relaxed), c"".as_ptr().cast(), 1) };
}

/// Returns a pipe that becomes readable on SIGINT or SIGTERM.
pub fn stop_signal() -> io::Result<io::PipeReader> {
    let (reader, writer) = io::pipe()?;
    STOP_PIPE.store(writer.into_raw_fd(), Ordering::Relaxed);
    for signal in [libc::SIGINT, libc::SIGTERM] {
        // SAFETY: a zeroed sigaction is valid, and the handler is async-signal-safe.
        unsafe {
            let mut action: libc::sigaction = std::mem::zeroed();
            action.sa_sigaction = request_stop as extern "C" fn(libc::c_int) as usize;
            action.sa_flags = libc::SA_RESTART;
            check(libc::sigaction(signal, &action, std::ptr::null_mut()))?;
        }
    }
    Ok(reader)
}
