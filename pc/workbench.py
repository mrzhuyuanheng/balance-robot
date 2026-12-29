"""CLI, live serial COBS bridge (POSIX termios / pyserial) and local HTTP workbench server."""

from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import queue
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any, Dict, List, Optional, Union

try:
    import select
    import termios
    import tty
except ImportError:
    select = None  # type: ignore[assignment]
    termios = None  # type: ignore[assignment]
    tty = None  # type: ignore[assignment]

from pc.recorder import (
    CobsLogRecorder,
    decode_cobs_file,
    export_session_csv,
    fast_frame_to_dict,
    reply_frame_to_dict,
    system_frame_to_dict,
)
from pc.telemetry_codec import DecodeEvent, TelemetryDecoder, TelemetryLinkTracker
from pc.ui_template import build_workbench_html

if termios is not None:
    _BAUD_MAP = {
        9600: termios.B9600,
        19200: termios.B19200,
        38400: termios.B38400,
        57600: termios.B57600,
        115200: termios.B115200,
        230400: termios.B230400,
        460800: getattr(termios, "B460800", termios.B115200),
        921600: getattr(termios, "B921600", termios.B115200),
    }
else:
    _BAUD_MAP = {}


class _PosixSerialStream:
    """Zero-dependency raw POSIX termios serial stream (Linux/macOS /dev/tty* and PTYs)."""

    def __init__(self, port: str, baudrate: int) -> None:
        assert termios is not None and tty is not None and select is not None
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            tty.setraw(fd, when=termios.TCSANOW)
            attrs = termios.tcgetattr(fd)
            speed = _BAUD_MAP.get(baudrate, termios.B115200)
            attrs[0] = 0  # iflag: no IXON/IXOFF/ICRNL so 0x00, 0x0D, 0x11, 0x13 pass untouched!
            attrs[1] = 0  # oflag: raw output
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0  # lflag: non-canonical, no echo, no signals
            attrs[4] = speed
            attrs[5] = speed
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
        except BaseException:
            os.close(fd)
            raise
        self._fd: Optional[int] = fd

    def read_chunk(self, max_bytes: int = 512) -> bytes:
        assert select is not None
        fd = self._fd
        if fd is None:
            raise OSError("serial stream closed")
        ready, _, _ = select.select([fd], [], [], 0.05)
        if not ready:
            return b""
        try:
            return os.read(fd, max_bytes)
        except BlockingIOError:
            return b""

    def write_all(self, payload: bytes) -> bool:
        fd = self._fd
        if fd is None:
            return False
        written = 0
        while written < len(payload):
            n = os.write(fd, payload[written:])
            if n <= 0:
                return False
            written += n
        return True

    def close(self) -> None:
        if self._fd is not None:
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = None


class _PySerialStream:
    """Cross-platform serial backend supporting Windows COMx, rfc2217://, and socket:// URLs."""

    def __init__(self, port: str, baudrate: int) -> None:
        import serial

        self._serial_exc = serial.SerialException
        kwargs: Dict[str, Any] = {
            "baudrate": baudrate,
            "timeout": 0.05,
            "dsrdtr": False,
            "rtscts": False,
        }
        # pyserial's rfc2217 backend raises NotImplementedError if write_timeout is set.
        if not port.lower().startswith("rfc2217://"):
            kwargs["write_timeout"] = 1.0
        # Default SerialBase dtr=True makes esp_rfc2217_server force ESP32 ROM download mode
        # on open(); clear DTR/RTS beforehand so open() sends DTR_OFF + RTS_OFF (normal boot).
        self._ser = serial.serial_for_url(port, do_not_open=True, **kwargs)
        self._ser.dtr = False
        self._ser.rts = False
        self._ser.open()

    def read_chunk(self, max_bytes: int = 512) -> bytes:
        ser = self._ser
        if ser is None:
            raise OSError("serial stream closed")
        try:
            waiting = ser.in_waiting
        except (OSError, self._serial_exc):
            waiting = 1
        size = min(max_bytes, max(1, waiting))
        try:
            return bytes(ser.read(size))
        except self._serial_exc as exc:
            raise OSError(str(exc)) from exc

    def write_all(self, payload: bytes) -> bool:
        ser = self._ser
        if ser is None:
            return False
        try:
            written = ser.write(payload)
            ser.flush()
            return written is not None and written == len(payload)
        except (OSError, self._serial_exc):
            return False

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except (OSError, self._serial_exc):
                pass
            self._ser = None


def render_standalone_html(session: Dict[str, Any],
                           title: str = "DengFOC V4 遥测与数字孪生调试台") -> str:
    return build_workbench_html(session, title=title, live_http=False)


class LiveSerialBridge:
    """Non-blocking serial reader/writer that decodes COBS telemetry and records raw wire bytes."""

    def __init__(self, port: str, baudrate: int = 115200,
                 record_path: Optional[Union[str, Path]] = None,
                 auto_binary_on_open: bool = True,
                 max_fast_history: int = 1500) -> None:
        self.port = port
        self.baudrate = baudrate
        self.auto_binary_on_open = auto_binary_on_open
        self.max_fast_history = max_fast_history
        self._record_path = record_path
        self._recorder: Optional[CobsLogRecorder] = None
        self._decoder = TelemetryDecoder()
        self._tracker = TelemetryLinkTracker()
        self._lock = threading.Lock()
        self._stream: Optional[Union[_PosixSerialStream, _PySerialStream]] = None
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._started_monotonic: float = 0.0
        self._binary_retry_delays: List[float] = []
        self._wire_bytes = 0
        self._fast_frames: List[Dict[str, Any]] = []
        self._system_frames: List[Dict[str, Any]] = []
        self._replies: List[Dict[str, Any]] = []
        self._notices: List[Dict[str, Any]] = []
        self._subscribers: List["queue.Queue[str]"] = []

    def _open_stream(self) -> Union[_PosixSerialStream, _PySerialStream]:
        if "://" in self.port or termios is None:
            return _PySerialStream(self.port, self.baudrate)
        return _PosixSerialStream(self.port, self.baudrate)

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stream = self._open_stream()
        try:
            if self._record_path is not None:
                self._recorder = CobsLogRecorder(self._record_path)
            self._stop_event.clear()
            self._started_monotonic = time.monotonic()
            # esp_rfc2217_server triggers a normal HardReset on connect, so retry switching to
            # binary telemetry after boot settles if no valid packet has arrived yet.
            self._binary_retry_delays = (
                [1.8, 3.5]
                if (self.auto_binary_on_open and self.port.lower().startswith("rfc2217://"))
                else []
            )
            self._thread = threading.Thread(
                target=self._reader_loop, name="v4_serial_rx", daemon=True
            )
            self._thread.start()
        except BaseException:
            self.stop()
            raise
        if self.auto_binary_on_open:
            self.send_command("telemetry binary")

    def stop(self) -> None:
        self._stop_event.set()
        stream = self._stream
        thread = self._thread
        if thread is not None:
            thread.join(timeout=1.5)
            self._thread = None
        with self._lock:
            if stream is not None:
                stream.close()
            self._stream = None
            if self._recorder is not None:
                self._recorder.close()
                self._recorder = None

    def send_command(self, line: str) -> bool:
        clean = line.strip()
        if not clean or "\n" in clean or "\r" in clean:
            return False
        payload = (clean + "\n").encode("ascii", errors="ignore")
        with self._lock:
            if self._stream is None:
                return False
            return self._stream.write_all(payload)

    def subscribe(self) -> "queue.Queue[str]":
        q: "queue.Queue[str]" = queue.Queue(maxsize=128)
        with self._lock:
            self._subscribers.append(q)
        return q

    def unsubscribe(self, q: "queue.Queue[str]") -> None:
        with self._lock:
            if q in self._subscribers:
                self._subscribers.remove(q)

    def _stats_dict_locked(self) -> Dict[str, int]:
        ds = self._decoder.stats
        ls = self._tracker.stats
        return {
            "packets_ok": ds.packets_ok,
            "crc_errors": ds.crc_errors,
            "framing_errors": ds.framing_errors,
            "unsupported_versions": ds.unsupported_versions,
            "unknown_topics": ds.unknown_topics,
            "accepted_packets": ls.accepted_packets,
            "dropped_packets": ls.dropped_packets,
            "out_of_order_packets": ls.out_of_order_packets,
            "session_resets": ls.session_resets,
            "segments": ls.current_segment + (1 if ls.accepted_packets > 0 else 0),
        }

    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "source_mode": "LIVE",
                "readonly": False,
                "port": self.port,
                "wire_bytes": self._wire_bytes,
                "stats": self._stats_dict_locked(),
                "latest_fast": self._fast_frames[-1] if self._fast_frames else None,
                "latest_system": self._system_frames[-1] if self._system_frames else None,
                "fast_frames": list(self._fast_frames),
                "system_frames": list(self._system_frames),
                "replies": list(self._replies[-32:]),
                "notices": list(self._notices[-16:]),
            }

    def _reader_loop(self) -> None:
        while not self._stop_event.is_set():
            if self._binary_retry_delays:
                should_retry = False
                with self._lock:
                    if self._decoder.stats.packets_ok > 0:
                        self._binary_retry_delays.clear()
                    elif time.monotonic() - self._started_monotonic >= self._binary_retry_delays[0]:
                        self._binary_retry_delays.pop(0)
                        should_retry = True
                if should_retry:
                    self.send_command("telemetry binary")
            stream = self._stream
            if stream is None:
                break
            try:
                chunk = stream.read_chunk(512)
            except (OSError, ValueError):
                with self._lock:
                    self._decoder.reset()
                if self._stop_event.is_set():
                    break
                continue
            if not chunk:
                continue

            with self._lock:
                self._wire_bytes += len(chunk)
                if self._recorder is not None:
                    self._recorder.write_bytes(chunk)

                for pkt in self._decoder.feed_bytes(chunk):
                    if pkt.event not in (
                        DecodeEvent.FAST_STATE,
                        DecodeEvent.SYSTEM_HEALTH,
                        DecodeEvent.COMMAND_REPLY,
                        DecodeEvent.EVENT_NOTICE,
                    ):
                        continue
                    chk = self._tracker.observe(pkt.header)
                    if not chk.accept:
                        continue

                    event_payload: Dict[str, Any] = {"stats": self._stats_dict_locked()}
                    if pkt.event == DecodeEvent.FAST_STATE and pkt.fast is not None:
                        fd_dict = fast_frame_to_dict(pkt.fast, chk.segment_id)
                        self._fast_frames.append(fd_dict)
                        if len(self._fast_frames) > self.max_fast_history:
                            self._fast_frames.pop(0)
                        event_payload["fast"] = fd_dict
                    elif pkt.event == DecodeEvent.SYSTEM_HEALTH and pkt.system is not None:
                        sd_dict = system_frame_to_dict(pkt.system, chk.segment_id)
                        self._system_frames.append(sd_dict)
                        if len(self._system_frames) > 300:
                            self._system_frames.pop(0)
                        event_payload["system"] = sd_dict
                    elif pkt.event == DecodeEvent.COMMAND_REPLY and pkt.reply is not None:
                        rd_dict = reply_frame_to_dict(pkt.reply, chk.segment_id)
                        self._replies.append(rd_dict)
                        event_payload["reply"] = rd_dict
                    elif pkt.event == DecodeEvent.EVENT_NOTICE:
                        nd_dict = {
                            "segment_id": chk.segment_id,
                            "timestamp_us": pkt.header.timestamp_us,
                            "text": pkt.notice_text,
                        }
                        self._notices.append(nd_dict)
                        event_payload["notice"] = nd_dict

                    encoded = json.dumps(event_payload, separators=(",", ":"))
                    for sub_q in list(self._subscribers):
                        try:
                            sub_q.put_nowait(encoded)
                        except queue.Full:
                            pass


class WorkbenchHttpServer(ThreadingHTTPServer):
    """Serves the 3D/curve workbench UI in either LIVE serial mode or strictly read-only REPLAY mode."""

    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, host: str = "127.0.0.1", port: int = 8765,
                 bridge: Optional[LiveSerialBridge] = None,
                 replay_session: Optional[Dict[str, Any]] = None,
                 title: str = "DengFOC V4 遥测与数字孪生调试台") -> None:
        self.bridge = bridge
        self.replay_session = replay_session
        self.workbench_title = title
        super().__init__((host, port), _WorkbenchRequestHandler)


class _WorkbenchRequestHandler(BaseHTTPRequestHandler):
    def log_message(self, fmt: str, *args: Any) -> None:
        return  # Keep stdout clean during automated tests and interactive sessions.

    def _send_json(self, status: int, data: Dict[str, Any]) -> None:
        raw = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self) -> None:
        srv: WorkbenchHttpServer = self.server  # type: ignore[assignment]
        if self.path in ("/", "/index.html"):
            if srv.bridge is not None:
                session = srv.bridge.snapshot()
                html = build_workbench_html(session, title=srv.workbench_title, live_http=True)
            else:
                session = srv.replay_session or {"source_mode": "REPLAY", "readonly": True}
                html = build_workbench_html(session, title=srv.workbench_title, live_http=False)
            raw = html.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
            return

        if self.path == "/api/session":
            session = (
                srv.bridge.snapshot()
                if srv.bridge is not None
                else (srv.replay_session or {"source_mode": "REPLAY", "readonly": True})
            )
            self._send_json(200, session)
            return

        if self.path == "/api/events" and srv.bridge is not None:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            sub_q = srv.bridge.subscribe()
            try:
                while True:
                    try:
                        msg = sub_q.get(timeout=1.0)
                        self.wfile.write(f"data: {msg}\n\n".encode("utf-8"))
                        self.wfile.flush()
                    except queue.Empty:
                        self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                srv.bridge.unsubscribe(sub_q)
            return

        self._send_json(404, {"ok": False, "error": "not_found"})

    def do_POST(self) -> None:
        srv: WorkbenchHttpServer = self.server  # type: ignore[assignment]
        if self.path == "/api/cmd":
            # Safety invariant: Replay sessions NEVER expose a command egress path.
            if srv.bridge is None:
                self._send_json(403, {"ok": False, "error": "replay_is_readonly"})
                return
            length = int(self.headers.get("Content-Length", "0"))
            body_raw = self.rfile.read(max(0, min(length, 4096)))
            try:
                payload = json.loads(body_raw.decode("utf-8"))
                cmd = str(payload.get("cmd", ""))
            except (ValueError, UnicodeDecodeError):
                self._send_json(400, {"ok": False, "error": "invalid_json"})
                return
            ok = srv.bridge.send_command(cmd)
            self._send_json(200 if ok else 400, {"ok": ok})
            return

        self._send_json(404, {"ok": False, "error": "not_found"})


def create_replay_server(cobs_path: Union[str, Path], host: str = "127.0.0.1",
                         port: int = 8765,
                         title: str = "DengFOC V4 离线数据回放 (只读)") -> WorkbenchHttpServer:
    session = decode_cobs_file(cobs_path, source_label="REPLAY")
    return WorkbenchHttpServer(host=host, port=port, bridge=None, replay_session=session,
                               title=title)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="DengFOC V4 PC 二进制遥测与数字孪生调试台")
    sub = parser.add_subparsers(dest="subcmd", required=True)

    p_rep = sub.add_parser("replay", help="解码并回放 .cobs 二进制遥测日志（严格只读）")
    p_rep.add_argument("--input", "-i", required=True, help="输入的 .cobs 文件路径")
    p_rep.add_argument("--export-html", help="导出单文件零依赖三维与曲线回放 HTML")
    p_rep.add_argument("--export-csv", help="导出 FastState 时间序列 CSV（未测通道留空）")
    p_rep.add_argument("--serve", action="store_true", help="启动本地只读 HTTP 调试台")
    p_rep.add_argument("--host", default="127.0.0.1")
    p_rep.add_argument("--port", type=int, default=8765)

    p_sitl = sub.add_parser("sitl", help="运行 C++ robot_sitl 导出 COBS 二进制流并生成/启动三维调试台")
    p_sitl.add_argument("--robot-sitl", default="build-host/robot_sitl", help="robot_sitl 可执行文件路径")
    p_sitl.add_argument("--save-cobs", help="保留导出的 .cobs 原始文件")
    p_sitl.add_argument("--export-html", help="导出单文件三维与曲线 HTML")
    p_sitl.add_argument("--export-csv", help="导出 CSV")
    p_sitl.add_argument("--serve", action="store_true", help="启动本地只读 HTTP 调试台")
    p_sitl.add_argument("--host", default="127.0.0.1")
    p_sitl.add_argument("--port", type=int, default=8765)

    p_live = sub.add_parser("live", help="连接真实 ESP32 串口，实时三维显示、录制 .cobs 并下发行命令")
    p_live.add_argument(
        "--serial-port",
        "-p",
        required=True,
        help="串口设备或网络 URL，如 /dev/ttyUSB0、COM3、rfc2217://100.x.y.z:4000?ign_set_control",
    )
    p_live.add_argument("--baud", type=int, default=115200)
    p_live.add_argument("--record", help="同步录制原始 .cobs 文件路径")
    p_live.add_argument("--no-auto-binary", action="store_true", help="打开串口时不自动发送 telemetry binary")
    p_live.add_argument("--host", default="127.0.0.1")
    p_live.add_argument("--port", type=int, default=8765)

    args = parser.parse_args(argv)

    if args.subcmd == "replay":
        session = decode_cobs_file(args.input, source_label="REPLAY")
        print(f"Decoded {args.input}: {len(session['fast_frames'])} fast, "
              f"{len(session['system_frames'])} system, stats={session['stats']}")
        if args.export_csv:
            export_session_csv(session, args.export_csv)
            print(f"Exported CSV -> {args.export_csv}")
        if args.export_html:
            html = render_standalone_html(session, title=f"DengFOC V4 回放 · {Path(args.input).name}")
            Path(args.export_html).write_text(html, encoding="utf-8")
            print(f"Exported HTML ({len(html)} bytes) -> {args.export_html}")
        if args.serve:
            srv = WorkbenchHttpServer(host=args.host, port=args.port, replay_session=session)
            print(f"Serving read-only replay workbench at http://{args.host}:{srv.server_address[1]}/")
            try:
                srv.serve_forever()
            except KeyboardInterrupt:
                pass
            finally:
                srv.server_close()
        return 0

    if args.subcmd == "sitl":
        with tempfile.TemporaryDirectory() as tmp:
            cobs_out = Path(args.save_cobs) if args.save_cobs else (Path(tmp) / "sitl.cobs")
            cobs_out.parent.mkdir(parents=True, exist_ok=True)
            subprocess.run([args.robot_sitl, "--bin", str(cobs_out)], check=True)
            session = decode_cobs_file(cobs_out, source_label="SITL_BINARY")
        print(f"Decoded SITL binary stream: {len(session['fast_frames'])} fast, "
              f"{len(session['system_frames'])} system, stats={session['stats']}")
        if args.export_csv:
            export_session_csv(session, args.export_csv)
            print(f"Exported CSV -> {args.export_csv}")
        if args.export_html:
            html = render_standalone_html(session, title="DengFOC V4 · C++ 二进制遥测闭环仿真调试台")
            Path(args.export_html).write_text(html, encoding="utf-8")
            print(f"Exported HTML ({len(html)} bytes) -> {args.export_html}")
        if args.serve:
            srv = WorkbenchHttpServer(host=args.host, port=args.port, replay_session=session,
                                      title="DengFOC V4 · C++ 二进制遥测闭环仿真调试台")
            print(f"Serving SITL binary workbench at http://{args.host}:{srv.server_address[1]}/")
            try:
                srv.serve_forever()
            except KeyboardInterrupt:
                pass
            finally:
                srv.server_close()
        return 0

    if args.subcmd == "live":
        bridge = LiveSerialBridge(
            port=args.serial_port,
            baudrate=args.baud,
            record_path=args.record,
            auto_binary_on_open=not args.no_auto_binary,
        )
        bridge.start()
        srv = WorkbenchHttpServer(host=args.host, port=args.port, bridge=bridge,
                                  title=f"DengFOC V4 实时调试台 · {args.serial_port}")
        print(f"Live workbench listening on http://{args.host}:{srv.server_address[1]}/ "
              f"(serial={args.serial_port}@{args.baud})")
        try:
            srv.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            srv.server_close()
            bridge.stop()
        return 0

    return 2


if __name__ == "__main__":
    sys.exit(main())
