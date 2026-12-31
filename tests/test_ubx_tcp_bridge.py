#!/usr/bin/env python3
"""Black-box bridge tests: a pseudo-terminal is the receiver, no hardware.

BRIDGE overrides the command under test.
"""
import fcntl
import json
import os
import random
import select
import shlex
import signal
import socket
import struct
import subprocess
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BRIDGE = shlex.split(os.environ.get("BRIDGE", str(ROOT / "ubx_tcp_bridge")))

TIM_TP = bytes.fromhex("b5620d0100000e37")
BASE_POLLS = bytes.fromhex("b5620a0400000e34 b562270300002aa5 b5620a38000042d0") + TIM_TP
TP_KEYS = (0x30050001, 0x40050002, 0x40050003, 0x40050004, 0x40050005, 0x40050006,
           0x10050007, 0x10050008, 0x10050009, 0x1005000a, 0x1005000b, 0x2005000c,
           0x20050023, 0x40050024, 0x40050025, 0x5005002a, 0x5005002b, 0x20050030)


def ubx(cls, ident, payload=b""):
    data = bytes((cls, ident)) + struct.pack("<H", len(payload)) + payload
    a = b = 0
    for value in data:
        a = (a + value) & 255
        b = (b + a) & 255
    return b"\xb5\x62" + data + bytes((a, b))


PPS_POLLS = (BASE_POLLS + ubx(0x06, 0x31, b"\0")
             + ubx(0x06, 0x8b, bytes(4) + struct.pack("<18I", *TP_KEYS))
             + ubx(0x01, 0x26))


def receive(client, length, timeout=10):
    client.settimeout(timeout)
    data = bytearray()
    while len(data) < length:
        chunk = client.recv(65536)
        if not chunk:
            break
        data.extend(chunk)
    return bytes(data)


class BridgeTest(unittest.TestCase):
    def setUp(self):
        self.master, self.slave = os.openpty()
        self.path = os.ttyname(self.slave)
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            self.port = probe.getsockname()[1]
        self.process = None
        self.clients = []

    def tearDown(self):
        for client in self.clients:
            client.close()
        if self.process and self.process.poll() is None:
            self.process.kill()
        if self.process:
            self.process.communicate()
        for fd in (self.master, self.slave):
            if fd is not None:
                os.close(fd)

    def command(self, *options):
        return [*BRIDGE, "--serial", self.path, "--port", str(self.port), *options]

    def start(self, *options):
        self.process = subprocess.Popen(self.command(*options), stdout=subprocess.PIPE,
                                        stderr=subprocess.PIPE, text=True)
        ready = self.process.stdout.readline()
        self.assertTrue(ready, "bridge did not start")
        return json.loads(ready)

    def connect_ready(self, count=1):
        """Connects clients and proves each one is in the fanout."""
        clients = [socket.create_connection(("127.0.0.1", self.port)) for _ in range(count)]
        self.clients.extend(clients)
        time.sleep(.3)
        os.write(self.master, b"ready")
        for client in clients:
            self.assertEqual(receive(client, 5), b"ready")
        return clients

    def feed(self, data):
        for offset in range(0, len(data), 512):
            os.write(self.master, data[offset:offset + 512])

    def stop(self, sig=signal.SIGTERM):
        self.process.send_signal(sig)
        output, error = self.process.communicate(timeout=5)
        self.assertEqual(self.process.returncode, 0, error)
        return json.loads(output)

    def requests(self, seconds):
        data = bytearray()
        deadline = time.monotonic() + seconds
        while (left := deadline - time.monotonic()) > 0:
            if select.select([self.master], [], [], left)[0]:
                data.extend(os.read(self.master, 4096))
        return bytes(data)

    def test_ready_record(self):
        self.assertEqual(self.start("--pps", "--baud", "38400"), {
            "event": "ready", "serial": self.path, "endpoint": f"127.0.0.1:{self.port}",
            "pps_polling": True, "receiver_configuration_changed": False})

    def test_every_client_gets_identical_bytes(self):
        self.start()
        clients = self.connect_ready(3)
        data = random.Random(1).randbytes(300_000)
        received = [None] * 3
        threads = [threading.Thread(target=lambda i=i: received.__setitem__(
            i, receive(clients[i], len(data)))) for i in range(3)]
        for thread in threads:
            thread.start()
        self.feed(data)
        for thread in threads:
            thread.join()
        for copy in received:
            self.assertTrue(copy == data, "stream was altered")
        self.assertEqual(self.stop(), {"event": "stopped", "serial_bytes": len(data) + 5,
                                       "connections": 3, "slow_clients": 0})

    def test_default_polls(self):
        self.start()
        self.assertEqual(self.requests(5.5), BASE_POLLS * 2)

    def test_pps_polls(self):
        self.start("--pps")
        data = self.requests(5.5)
        self.assertTrue(data.startswith(PPS_POLLS + TIM_TP))
        self.assertEqual(data.count(PPS_POLLS), 2)
        pulses = data.replace(PPS_POLLS, b"")
        self.assertEqual(pulses, TIM_TP * (len(pulses) // len(TIM_TP)))
        self.assertIn(len(pulses) // len(TIM_TP), range(45, 57))

    def test_client_write_closes_only_that_client(self):
        self.start()
        writer, reader = self.connect_ready(2)
        writer.sendall(ubx(0x06, 0x04, bytes(4)))
        self.assertEqual(receive(writer, 1), b"")
        os.write(self.master, b"still here")
        self.assertEqual(receive(reader, 10), b"still here")
        self.assertNotIn(b"\xb5\x62\x06\x04", self.requests(.3))

    def test_client_eof_is_released(self):
        self.start()
        leaver, reader = self.connect_ready(2)
        leaver.close()
        os.write(self.master, b"still here")
        self.assertEqual(receive(reader, 10), b"still here")
        self.assertEqual(self.stop()["slow_clients"], 0)

    def test_backlogged_client_is_dropped(self):
        self.start()
        _, reader = self.connect_ready(2)
        data = random.Random(2).randbytes(1_500_000)
        thread = threading.Thread(target=self.feed, args=(data,))
        thread.start()
        self.assertTrue(receive(reader, len(data)) == data, "healthy client lost data")
        thread.join()
        self.assertEqual(self.stop()["slow_clients"], 1)

    def test_receiver_that_stops_accepting_polls_keeps_streaming(self):
        self.start("--pps")
        client, = self.connect_ready()
        flags = fcntl.fcntl(self.slave, fcntl.F_GETFL)
        fcntl.fcntl(self.slave, fcntl.F_SETFL, flags | os.O_NONBLOCK)
        try:
            while True:
                os.write(self.slave, bytes(64))
        except BlockingIOError:
            pass
        time.sleep(1)
        os.write(self.master, b"still here")
        self.assertEqual(receive(client, 10, timeout=2), b"still here")
        self.stop()

    def test_signals_stop_cleanly(self):
        for sig in (signal.SIGINT, signal.SIGTERM):
            with self.subTest(sig=sig):
                self.start()
                self.assertEqual(self.stop(sig), {"event": "stopped", "serial_bytes": 0,
                                                  "connections": 0, "slow_clients": 0})

    def test_port_is_exclusive(self):
        self.start()
        second = subprocess.run(self.command(), capture_output=True, text=True, timeout=10)
        self.assertNotEqual(second.returncode, 0)
        self.assertIn("could not", second.stderr)
        self.assertIsNone(self.process.poll())

    def test_unplugged_receiver_ends_the_stream(self):
        self.start()
        client, = self.connect_ready()
        os.close(self.slave)
        os.close(self.master)
        self.slave = self.master = None
        self.assertEqual(receive(client, 1), b"")
        output, error = self.process.communicate(timeout=5)
        self.assertNotEqual(self.process.returncode, 0)
        self.assertEqual(json.loads(output)["event"], "stopped")
        self.assertTrue(error)

    def test_bad_usage(self):
        for options in ([], ["--serial"], ["--serial", "x", "--port", "70000"], ["--nope"]):
            with self.subTest(options=options):
                result = subprocess.run([*BRIDGE, *options], capture_output=True, text=True,
                                        timeout=10)
                self.assertEqual(result.returncode, 2)
                self.assertIn("usage", result.stderr)


if __name__ == "__main__":
    unittest.main()
