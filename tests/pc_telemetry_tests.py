#!/usr/bin/env python3
"""End-to-end & cross-language tests for the PC binary telemetry & workbench package."""

from __future__ import annotations

import csv
import http.client
import json
import math
import os
import pty
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


def _robot_sitl_path() -> Path:
    if len(sys.argv) > 1 and not sys.argv[1].startswith("-"):
        candidate = Path(sys.argv[1]).resolve()
        if candidate.exists():
            return candidate
    return REPO_ROOT / "build-host" / "robot_sitl"


SITL_BIN = _robot_sitl_path()


class PcTelemetryTests(unittest.TestCase):
    def test_01_cpp_sitl_wire_compatibility_and_roundtrip(self) -> None:
        from pc.telemetry_codec import (
            Action,
            CalibrationState,
            DecodeEvent,
            FastFlags,
            Fault,
            Mode,
            Reason,
            ResultCode,
            Source,
            SysFlags,
            TelemetryDecoder,
            TelemetryLinkTracker,
            TelemetryMode,
            crc16_ccitt,
            encode_fast_telemetry,
            encode_reply_telemetry,
            encode_system_telemetry,
        )

        self.assertEqual(crc16_ccitt(b"123456789"), 0x29B1)
        self.assertTrue(SITL_BIN.exists(), f"Missing {SITL_BIN}")

        with tempfile.TemporaryDirectory() as tmp:
            cobs_path = Path(tmp) / "sitl.cobs"
            subprocess.run([str(SITL_BIN), "--bin", str(cobs_path)], check=True,
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            raw_wire = cobs_path.read_bytes()
            # 6.0 s @ 50 Hz Fast (300*88) + 5 Hz System (30*48) + 2 cmds * 2 replies (4*42) = 28008B
            self.assertEqual(len(raw_wire), 28008)

            # Split wire into individual 0x00-delimited frames to also verify byte-exact re-encode.
            wire_frames = [chunk + b"\x00" for chunk in raw_wire.split(b"\x00") if chunk]
            self.assertEqual(len(wire_frames), 334)

            decoder = TelemetryDecoder()
            tracker = TelemetryLinkTracker()
            fast_frames = []
            sys_frames = []
            reply_frames = []

            for wf in wire_frames:
                pkt = None
                for b in wf:
                    pkt = decoder.feed_byte(b)
                self.assertIsNotNone(pkt)
                assert pkt is not None
                self.assertIn(
                    pkt.event,
                    (DecodeEvent.FAST_STATE, DecodeEvent.SYSTEM_HEALTH, DecodeEvent.COMMAND_REPLY),
                )
                chk = tracker.observe(pkt.header)
                self.assertTrue(chk.accept)
                self.assertFalse(chk.session_reset)
                self.assertEqual(chk.dropped_before, 0)

                if pkt.event == DecodeEvent.FAST_STATE:
                    assert pkt.fast is not None
                    fast_frames.append(pkt.fast)
                    self.assertEqual(len(wf), 88)
                    self.assertEqual(encode_fast_telemetry(pkt.fast), wf)
                elif pkt.event == DecodeEvent.SYSTEM_HEALTH:
                    assert pkt.system is not None
                    sys_frames.append(pkt.system)
                    self.assertEqual(len(wf), 48)
                    self.assertEqual(encode_system_telemetry(pkt.system), wf)
                elif pkt.event == DecodeEvent.COMMAND_REPLY:
                    assert pkt.reply is not None
                    reply_frames.append(pkt.reply)
                    self.assertEqual(len(wf), 42)
                    self.assertEqual(encode_reply_telemetry(pkt.reply), wf)

            self.assertEqual(len(fast_frames), 300)
            self.assertEqual(len(sys_frames), 30)
            self.assertEqual(len(reply_frames), 4)
            self.assertEqual(decoder.stats.crc_errors, 0)
            self.assertEqual(decoder.stats.framing_errors, 0)
            self.assertEqual(tracker.stats.dropped_packets, 0)
            self.assertEqual(tracker.stats.out_of_order_packets, 0)

            # Verify physical LQR recovery captured in decoded C++ SITL frames.
            self.assertGreater(fast_frames[0].pitch_rad, 0.08)  # Started near +6 deg (0.1047 rad)
            self.assertLess(abs(fast_frames[-1].pitch_rad), 0.015)
            self.assertLess(abs(fast_frames[-1].position_m), 0.02)
            self.assertTrue(bool(fast_frames[-1].flags & FastFlags.BODY_CALIBRATED))
            self.assertTrue(bool(fast_frames[-1].flags & FastFlags.VEHICLE_STATE_VALID))
            self.assertTrue(bool(fast_frames[-1].flags & FastFlags.MOTOR_CURRENT_VALID))
            self.assertEqual(sys_frames[-1].mode, Mode.BALANCING)
            self.assertEqual(sys_frames[-1].fault, Fault.NONE)
            self.assertEqual(sys_frames[-1].calibration, CalibrationState.READY)
            self.assertFalse(bool(sys_frames[-1].flags & SysFlags.BUS_VOLTAGE_VALID))
            self.assertEqual(reply_frames[1].action, Action.SET_TELEMETRY)
            self.assertEqual(reply_frames[1].telemetry_mode, TelemetryMode.BINARY)
            self.assertEqual(reply_frames[3].action, Action.ARM)
            self.assertEqual(reply_frames[3].code, ResultCode.APPLIED)
            self.assertEqual(reply_frames[3].reason, Reason.OK)
            self.assertEqual(reply_frames[3].owner, Source.NONE)

    def test_02_corruption_resync_wraparound_and_reboot_segments(self) -> None:
        from pc.telemetry_codec import (
            DecodeEvent,
            FastTelemetryFrame,
            SystemTelemetryFrame,
            TelemetryDecoder,
            TelemetryHeader,
            TelemetryLinkTracker,
            TelemetryTopic,
            encode_fast_telemetry,
            encode_notice_telemetry,
            encode_system_telemetry,
        )

        decoder = TelemetryDecoder()
        # Leading idle 0x00 delimiters ignored silently.
        self.assertEqual(decoder.feed_bytes(b"\x00\x00"), [])

        good_fast = bytearray(encode_fast_telemetry(FastTelemetryFrame(boot_session=0x1234, sequence=1, timestamp_us=10000)))
        corrupted = bytearray(good_fast)
        corrupted[20] ^= 0x08
        if corrupted[20] == 0:
            corrupted[20] = 1
        good_sys = encode_system_telemetry(SystemTelemetryFrame(boot_session=0x1234, sequence=0, timestamp_us=15000))
        notice = encode_notice_telemetry(0x1234, 0, 16000, "notice line_overflow")

        # Feed corrupted + bad COBS + oversized garbage + valid frames in prime-sized 5B chunks.
        oversized = bytes([0x55] * 200) + b"\x00"
        bad_cobs = b"\x09\x01\x02\x00"
        stream = bytes(corrupted) + bad_cobs + oversized + bytes(good_fast) + good_sys + notice
        events = []
        for idx in range(0, len(stream), 5):
            for pkt in decoder.feed_bytes(stream[idx : idx + 5]):
                events.append(pkt)

        self.assertEqual(
            [e.event for e in events],
            [
                DecodeEvent.CRC_ERROR,
                DecodeEvent.FRAMING_ERROR,
                DecodeEvent.FRAMING_ERROR,
                DecodeEvent.FAST_STATE,
                DecodeEvent.SYSTEM_HEALTH,
                DecodeEvent.EVENT_NOTICE,
            ],
        )
        self.assertEqual(events[-1].notice_text, "notice line_overflow")

        # Link tracker: gap counting, duplicate/out-of-order rejection, u16 wraparound, reboot split.
        tracker = TelemetryLinkTracker()
        c0 = tracker.observe(TelemetryHeader(1, TelemetryTopic.FAST_STATE, 0, 68, 0x1111, 65534, 10000))
        self.assertTrue(c0.accept and not c0.session_reset and c0.dropped_before == 0 and c0.segment_id == 0)
        c1 = tracker.observe(TelemetryHeader(1, TelemetryTopic.FAST_STATE, 0, 68, 0x1111, 0, 50000))
        self.assertTrue(c1.accept and c1.dropped_before == 1)  # 65535 was dropped across wrap!
        dup = tracker.observe(TelemetryHeader(1, TelemetryTopic.FAST_STATE, 0, 68, 0x1111, 0, 50000))
        self.assertFalse(dup.accept)
        # Reboot with new boot_session -> segment 1
        reb1 = tracker.observe(TelemetryHeader(1, TelemetryTopic.FAST_STATE, 0, 68, 0x2222, 0, 12000))
        self.assertTrue(reb1.accept and reb1.session_reset and reb1.segment_id == 1)
        # Advance clock to 2.0 s, then reboot with same boot_session & clock rollback -> segment 2
        self.assertTrue(tracker.observe(TelemetryHeader(1, TelemetryTopic.FAST_STATE, 0, 68, 0x2222, 1, 2000000)).accept)
        reb2 = tracker.observe(TelemetryHeader(1, TelemetryTopic.FAST_STATE, 0, 68, 0x2222, 0, 5000))
        self.assertTrue(reb2.accept and reb2.session_reset and reb2.segment_id == 2)

    def test_03_recorder_honest_unmeasured_flags_and_html_csv_export(self) -> None:
        from pc.recorder import CobsLogRecorder, decode_cobs_file, export_session_csv
        from pc.telemetry_codec import (
            FastFlags,
            FastTelemetryFrame,
            SystemTelemetryFrame,
            encode_fast_telemetry,
            encode_system_telemetry,
        )
        from pc.workbench import render_standalone_html

        with tempfile.TemporaryDirectory() as tmp:
            log_file = Path(tmp) / "uncalibrated_v4.cobs"
            csv_file = Path(tmp) / "uncalibrated_v4.csv"
            html_file = Path(tmp) / "uncalibrated_v4.html"

            # Simulate V4 readonly hardware: native IMU valid, NO body calibration, NO vehicle state,
            # NullMotors (no motor current), NO bus voltage.
            with CobsLogRecorder(log_file) as rec:
                for i in range(10):
                    ff = FastTelemetryFrame(
                        boot_session=0x77,
                        sequence=i,
                        timestamp_us=10000 + i * 20000,
                        flags=int(FastFlags.IMU_VALID | FastFlags.ATTITUDE_VALID | FastFlags.M0_VALID | FastFlags.M1_VALID),
                        pitch_rad=0.05 * math.sin(i * 0.3),
                        m0_angle_rad=0.2 * i,
                        m1_angle_rad=0.2 * i,
                        left_iq_a=0.0,
                        right_iq_a=0.0,
                    )
                    rec.write_bytes(encode_fast_telemetry(ff))
                rec.write_bytes(encode_system_telemetry(SystemTelemetryFrame(boot_session=0x77, sequence=0, timestamp_us=190000)))

            session = decode_cobs_file(log_file, source_label="REPLAY")
            self.assertEqual(session["source_mode"], "REPLAY")
            self.assertEqual(len(session["fast_frames"]), 10)
            self.assertFalse(session["fast_frames"][0]["body_calibrated"])
            self.assertFalse(session["fast_frames"][0]["vehicle_state_valid"])
            self.assertFalse(session["fast_frames"][0]["motor_current_valid"])
            # Unmeasured Iq and bus voltage must be exported as None / empty in CSV, never fake 0.0!
            self.assertIsNone(session["fast_frames"][0]["left_iq_a"])
            self.assertIsNone(session["system_frames"][0]["bus_voltage_v"])

            export_session_csv(session, csv_file)
            with csv_file.open("r", encoding="utf-8") as fp:
                rows = list(csv.DictReader(fp))
            self.assertEqual(len(rows), 10)
            self.assertEqual(rows[0]["body_calibrated"], "0")
            self.assertEqual(rows[0]["left_iq_a"], "")

            html = render_standalone_html(session, title="V4 Readonly Replay")
            html_file.write_text(html, encoding="utf-8")
            self.assertLess(len(html.encode("utf-8")), 512 * 1024)
            self.assertIn("REPLAY", html)
            self.assertIn("V4 Readonly Replay", html)
            self.assertIn("badgeVbus", html)
            self.assertIn("Standby 调参", html)
            self.assertIn("btnReadPitchZero", html)
            self.assertIn("btnApplyTuning", html)

    def test_04_replay_readonly_guard_and_pty_live_serial_bridge(self) -> None:
        from pc.telemetry_codec import (
            FastFlags,
            FastTelemetryFrame,
            Mode,
            SystemTelemetryFrame,
            encode_fast_telemetry,
            encode_system_telemetry,
        )
        from pc.workbench import LiveSerialBridge, WorkbenchHttpServer, create_replay_server

        with tempfile.TemporaryDirectory() as tmp:
            # 1. Replay HTTP server MUST forbid command transmission (403).
            cobs_path = Path(tmp) / "replay.cobs"
            cobs_path.write_bytes(
                encode_fast_telemetry(FastTelemetryFrame(sequence=0, timestamp_us=20000, flags=int(FastFlags.IMU_VALID)))
            )
            replay_srv = create_replay_server(cobs_path, host="127.0.0.1", port=0)
            replay_thread = threading.Thread(target=replay_srv.serve_forever, daemon=True)
            replay_thread.start()
            try:
                port = replay_srv.server_address[1]
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=3)
                conn.request("POST", "/api/cmd", body=json.dumps({"cmd": "arm"}),
                             headers={"Content-Type": "application/json"})
                resp = conn.getresponse()
                resp.read()
                self.assertEqual(resp.status, 403)
                conn.close()
            finally:
                replay_srv.shutdown()
                replay_srv.server_close()

            # 2. Live serial bridge over a real Linux PTY pair: bidirectional COBS RX + ASCII TX + recording.
            master_fd, slave_fd = pty.openpty()
            slave_name = os.ttyname(slave_fd)
            rec_path = Path(tmp) / "live_capture.cobs"
            bridge = LiveSerialBridge(port=slave_name, baudrate=115200, record_path=rec_path,
                                      auto_binary_on_open=False)
            bridge.start()
            live_srv = WorkbenchHttpServer(bridge=bridge, host="127.0.0.1", port=0)
            live_thread = threading.Thread(target=live_srv.serve_forever, daemon=True)
            live_thread.start()
            try:
                # Simulate ESP32 pushing COBS frames into master_fd.
                tx_wire = (
                    encode_fast_telemetry(
                        FastTelemetryFrame(
                            boot_session=0x99,
                            sequence=0,
                            timestamp_us=50000,
                            flags=int(FastFlags.IMU_VALID | FastFlags.ATTITUDE_VALID),
                            pitch_rad=0.12,
                        )
                    )
                    + encode_system_telemetry(
                        SystemTelemetryFrame(
                            boot_session=0x99,
                            sequence=0,
                            timestamp_us=50000,
                            mode=Mode.STANDBY,
                        )
                    )
                )
                os.write(master_fd, tx_wire)

                deadline = time.monotonic() + 2.0
                snap = bridge.snapshot()
                while snap["stats"]["packets_ok"] < 2 and time.monotonic() < deadline:
                    time.sleep(0.02)
                    snap = bridge.snapshot()

                self.assertEqual(snap["stats"]["packets_ok"], 2)
                self.assertAlmostEqual(snap["latest_fast"]["pitch_rad"], 0.12, places=4)

                # Send an operator command via HTTP POST /api/cmd and verify exact ASCII line arrives at MCU PTY.
                port = live_srv.server_address[1]
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=3)
                conn.request("POST", "/api/cmd", body=json.dumps({"cmd": "emergency"}),
                             headers={"Content-Type": "application/json"})
                resp = conn.getresponse()
                body = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(resp.status, 200)
                self.assertTrue(body["ok"])
                conn.close()

                rx_cmd = os.read(master_fd, 64)
                self.assertEqual(rx_cmd, b"emergency\n")
            finally:
                live_srv.shutdown()
                live_srv.server_close()
                bridge.stop()
                os.close(master_fd)
                os.close(slave_fd)

            self.assertEqual(rec_path.read_bytes(), tx_wire)

    def test_05_pyserial_socket_url_bridge(self) -> None:
        from pc.telemetry_codec import (
            FastFlags,
            FastTelemetryFrame,
            Mode,
            SystemTelemetryFrame,
            encode_fast_telemetry,
            encode_system_telemetry,
        )
        from pc.workbench import LiveSerialBridge

        tx_wire = (
            encode_fast_telemetry(
                FastTelemetryFrame(
                    boot_session=0xA5,
                    sequence=0,
                    timestamp_us=80000,
                    flags=int(FastFlags.IMU_VALID | FastFlags.ATTITUDE_VALID),
                    pitch_rad=-0.15,
                )
            )
            + encode_system_telemetry(
                SystemTelemetryFrame(
                    boot_session=0xA5,
                    sequence=0,
                    timestamp_us=80000,
                    mode=Mode.STANDBY,
                )
            )
        )

        srv_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv_sock.bind(("127.0.0.1", 0))
        srv_sock.listen(1)
        srv_sock.settimeout(3.0)
        tcp_port = srv_sock.getsockname()[1]
        received_cmd = bytearray()
        server_error: list[BaseException] = []

        def fake_rfc_peer() -> None:
            try:
                conn, _ = srv_sock.accept()
                conn.settimeout(3.0)
                try:
                    while b"\n" not in received_cmd and len(received_cmd) < 64:
                        chunk = conn.recv(64)
                        if not chunk:
                            break
                        received_cmd.extend(chunk)
                    conn.sendall(tx_wire)
                    # Keep socket open briefly so bridge reads before EOF reset.
                    time.sleep(0.3)
                finally:
                    conn.close()
            except BaseException as exc:
                server_error.append(exc)
            finally:
                srv_sock.close()

        peer_thread = threading.Thread(target=fake_rfc_peer, daemon=True)
        peer_thread.start()

        with tempfile.TemporaryDirectory() as tmp:
            rec_path = Path(tmp) / "socket_capture.cobs"
            bridge = LiveSerialBridge(
                port=f"socket://127.0.0.1:{tcp_port}",
                baudrate=115200,
                record_path=rec_path,
                auto_binary_on_open=True,
            )
            bridge.start()
            try:
                deadline = time.monotonic() + 2.0
                snap = bridge.snapshot()
                while snap["stats"]["packets_ok"] < 2 and time.monotonic() < deadline:
                    time.sleep(0.02)
                    snap = bridge.snapshot()
            finally:
                bridge.stop()
                peer_thread.join(timeout=2.0)

            self.assertEqual(server_error, [])
            self.assertEqual(bytes(received_cmd), b"telemetry binary\n")
            self.assertEqual(snap["stats"]["packets_ok"], 2)
            self.assertEqual(snap["stats"]["crc_errors"], 0)
            self.assertEqual(snap["stats"]["framing_errors"], 0)
            self.assertAlmostEqual(snap["latest_fast"]["pitch_rad"], -0.15, places=4)
            self.assertEqual(snap["latest_system"]["mode"], "standby")
            self.assertEqual(rec_path.read_bytes(), tx_wire)

    def test_06_pyserial_stream_rfc2217_dtr_rts_and_no_write_timeout(self) -> None:
        from pc.workbench import _PySerialStream

        calls: list[tuple[str, dict[str, object], list[tuple[str, object]]]] = []

        class FakeSerial:
            def __init__(self, events: list[tuple[str, object]]) -> None:
                self._events = events
                self._dtr = True
                self._rts = True

            @property
            def dtr(self) -> bool:
                return self._dtr

            @dtr.setter
            def dtr(self, value: bool) -> None:
                self._dtr = value
                self._events.append(("dtr", value))

            @property
            def rts(self) -> bool:
                return self._rts

            @rts.setter
            def rts(self, value: bool) -> None:
                self._rts = value
                self._events.append(("rts", value))

            def open(self) -> None:
                self._events.append(("open", None))

            def close(self) -> None:
                self._events.append(("close", None))

        def fake_serial_for_url(port: str, **kwargs: object) -> FakeSerial:
            events: list[tuple[str, object]] = []
            calls.append((port, dict(kwargs), events))
            return FakeSerial(events)

        with patch("serial.serial_for_url", side_effect=fake_serial_for_url):
            rfc_stream = _PySerialStream("rfc2217://127.0.0.1:4000?ign_set_control", 115200)
            rfc_stream.close()
            sock_stream = _PySerialStream("socket://127.0.0.1:4000", 115200)
            sock_stream.close()

        self.assertEqual(len(calls), 2)
        rfc_port, rfc_kwargs, rfc_events = calls[0]
        self.assertEqual(rfc_port, "rfc2217://127.0.0.1:4000?ign_set_control")
        self.assertIs(rfc_kwargs.get("do_not_open"), True)
        self.assertNotIn("write_timeout", rfc_kwargs)
        self.assertEqual(
            rfc_events[:3],
            [("dtr", False), ("rts", False), ("open", None)],
        )

        sock_port, sock_kwargs, sock_events = calls[1]
        self.assertEqual(sock_port, "socket://127.0.0.1:4000")
        self.assertIs(sock_kwargs.get("do_not_open"), True)
        self.assertIn("write_timeout", sock_kwargs)
        self.assertEqual(
            sock_events[:3],
            [("dtr", False), ("rts", False), ("open", None)],
        )


if __name__ == "__main__":
    # Strip optional positional robot_sitl binary path before unittest parses argv.
    if len(sys.argv) > 1 and not sys.argv[1].startswith("-"):
        sys.argv.pop(1)
    unittest.main(verbosity=2)
