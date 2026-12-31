---
icon: lucide/cable
---

# `ubx_tcp_bridge` — Read-Only UBX USB-to-TCP Fanout Bridge

`ubx_tcp_bridge` owns a single u-blox USB/UART serial port exclusively and fans out the raw
UBX byte stream to one or more local TCP clients (`127.0.0.1:5019` by default). It is a
small Rust program with its source in `tools/ubx_tcp_bridge/`. It is the shared live-receiver frontend for [`x300tx`](../x300tx/index.md),
[`x300jam`](../x300jam/index.md), and [`revive_candidates`](revive-candidates.md).

!!! note "Read-only by design"

    `ubx_tcp_bridge` **never writes configuration or reset commands** to the receiver.
    It sends only read-only diagnostic polls and immediately disconnects any TCP client
    that attempts to write bytes upstream.

## Why This Bridge Exists

1. **Single serial-port owner**: macOS/Linux serial ports split bytes unpredictably when
   two processes open `/dev/cu.usbmodem*` at once. The bridge locks the port
   (`flock` and `TIOCEXCL`) and fans out identical raw bytes to every connected TCP client (for
   example, running `revive_candidates` and `x300tx`/`x300jam` against the same live-sky
   reference receiver).
2. **No stale GPS timestamps**: each serial chunk goes straight to every client socket
   (`TCP_NODELAY`). The bridge queues only what a socket refuses. It disconnects a client
   whose queue passes **65,536 bytes** or stays non-empty for **1 second**
   (`slow_clients` counter).
3. **Read-only PPS & identity polling**: periodically polls identity, RF monitor, and
   (with `--pps`) time-pulse metadata without altering any receiver RAM or flash settings.
   If the receiver stops accepting polls, the bridge pauses them and keeps streaming.

!!! warning "A stalled client still has old data in its own socket"

    The limits cover the bridge queue and its 16 KB kernel send buffer. A stalled client's
    own receive buffer fills first, and the bridge cannot see it. On macOS it held about
    330 to 400 KB in a test on 2026-12-31. A client that was paused must treat
    the data it reads next as old.

!!! warning "The bridge does not associate PPS edges"

    Passing `--pps` only polls read-only `TIM-TP`, `CFG-TP5`/`CFG-VALGET`, and
    `NAV-TIMELS` messages from the u-blox receiver. Associating those labels with physical
    X300 PPS hardware edges happens inside [`x300tx`](../x300tx/pps-alignment.md) or
    [`x300jam`](../x300jam/usage.md), not in the bridge.

## Build

The bridge needs a Rust toolchain. It has no other runtime or library dependency.

```bash
make ubx_tcp_bridge
make test-ubx-bridge
```

The tests use a pseudo-terminal as the receiver, so they need no hardware.

## Usage

### Basic fanout (time, navigation, `revive_candidates`)

```bash
./ubx_tcp_bridge \
  --serial /dev/cu.usbmodem11301 \
  --baud 115200 \
  --host 127.0.0.1 \
  --port 5019
```

### With `--pps` (required for `x300tx --gps-pps` and `x300jam --gps-pps`)

```bash
./ubx_tcp_bridge \
  --serial /dev/cu.usbmodem11301 \
  --baud 115200 \
  --host 127.0.0.1 \
  --port 5019 \
  --pps
```

Stop the bridge cleanly with `Ctrl-C` (`SIGINT`) or `SIGTERM`.

## CLI Reference

| Option | Default | Description |
|---|---|---|
| `--serial <path>` | *(required)* | Serial device path (e.g. `/dev/cu.usbmodem11301` or `/dev/ttyACM0`). Opened exclusively. |
| `--baud <rate>` | `115200` | UART baud rate. Any rate the driver supports, including 460800 and 921600. |
| `--host <ip>` | `127.0.0.1` | TCP listen address (keep loopback unless deliberately exposing read-only stream). |
| `--port <port>` | `5019` | TCP listen port. `0` picks a free port and reports it in the `ready` record. |
| `--pps` | off | Enable read-only 10 Hz `TIM-TP` polling and 5 s `CFG-TP5` / `CFG-VALGET` / `NAV-TIMELS` readbacks. |

## Read-Only UBX Polls Sent to the Receiver

Every poll frame is constructed with valid UBX sync bytes (`0xB5 0x62`) and Fletcher-8
checksums; no `CFG-SET`, `CFG-VALSET`, or `CFG-RST` message is ever emitted.

### Always polled every 5 seconds

| Message | Class / ID | Purpose |
|---|---|---|
| `MON-VER` | `0x0A 0x04` | Receiver firmware/hardware identity (verifies `ZED-F9P` or `ZED-F9K`) |
| `SEC-UNIQID` | `0x27 0x03` | Hardware chip unique ID |
| `MON-RF` | `0x0A 0x38` | L1/L2 RF front-end AGC, noise, and CW jamming indicators |
| `TIM-TP` | `0x0D 0x01` | Time-pulse quantization error and next-pulse time label |

### Additional polls when `--pps` is enabled

| Cadence | Message | Class / ID | Purpose |
|---|---|---|---|
| **Every 0.1 s (10 Hz)** | `TIM-TP` | `0x0D 0x01` | Fresh next-pulse second labels for PPS edge association |
| **Every 5 s** | `CFG-TP5` (payload `0x00`) | `0x06 0x31` | Readback of `TIMEPULSE0` settings (ZED-F9P) |
| **Every 5 s** | `CFG-VALGET` (18 `CFG-TP-*` keys) | `0x06 0x8B` | RAM-layer `TIMEPULSE0` readback fallback for **ZED-F9K** (which NAKs `CFG-TP5`) |
| **Every 5 s** | `NAV-TIMELS` | `0x01 0x26` | Current leap seconds and upcoming leap-second event guard |

!!! note "10 Hz polling does not give 10 Hz labels"

    On the ZED-F9P checked below, `TIM-TP` arrived once per second both with and without
    `--pps`. Each label belongs to one pulse, so one per second matches the 1 PPS output.

## Hardware Check

Checked on 2026-12-31 with a ZED-F9P (firmware HPG 1.51) over USB on macOS. No RF was
sent, and PPS edge association (`--check-pps`) was not run.

| Check | Result |
|---|---|
| Three clients for 60 s with `--pps` | 138,720 identical bytes each, no UBX checksum errors, no slow clients |
| Clients that connect later | Each one received an exact tail of the first client's stream |
| Client that writes to the socket | Disconnected; the other clients were not affected |
| `revive_candidates` and `x300tx --check-time` on one bridge | Both finished: 11 PRNs with live ephemeris, and a valid GPS time estimate |
| Resource use during the 60 s run | 0.12 s of CPU time and 1.6 MB of memory |

## JSON Lifecycle Output

The bridge prints single-line JSON events to `stdout` on startup and shutdown:

```json
{"event": "ready", "serial": "/dev/cu.usbmodem11301", "endpoint": "127.0.0.1:5019", "pps_polling": true, "receiver_configuration_changed": false}
```

On `SIGINT`/`SIGTERM`:

```json
{"event": "stopped", "serial_bytes": 184320, "connections": 3, "slow_clients": 0}
```

- `slow_clients > 0` means a client passed the 64 KiB or 1 second queue limit and was
  intentionally dropped to prevent stale time data.
- The exit code is 0 after a signal, 1 when the port cannot be opened or the receiver is
  unplugged, and 2 for a wrong option. An unplugged receiver also prints the `stopped` record.

## Client Compatibility and Troubleshooting

| Symptom | Cause & Fix |
|---|---|
| `Resource busy` / `could not open port` | Another app (such as Eldir, u-center, or a prior bridge) still holds the serial port. Close it first; the port has one owner. |
| Client disconnects immediately after connecting | The client sent bytes to the TCP socket. `ubx_tcp_bridge` is strictly read-only and closes any connection that writes data. |
| `x300tx` / `x300jam` says `waiting for CFG-TP5/CFG-VALGET and NAV-TIMELS` | Restart the bridge with `--pps`. |
| `no valid NAV-TIMEGPS` or `PRN X missing SF1,SF2,SF3` | The bridge never enables receiver output messages. Enable `NAV-TIMEGPS`, `NAV-PVT`, `RXM-SFRBX`, `NAV-SIG`/`NAV-SAT` (and `RXM-RAWX` on F9P) directly on the receiver USB port first, while the bridge is stopped. |

## Related Pages

- [`x300tx` PPS alignment](../x300tx/pps-alignment.md)
- [`x300jam` commands](../x300jam/commands.md)
- [`revive_candidates`](revive-candidates.md)
