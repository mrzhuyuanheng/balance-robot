"""Byte-exact Python 3 mirror of components/robot_core/telemetry_protocol.cpp (COBS + CRC16-CCITT)."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, IntEnum, IntFlag
import math
import struct
from typing import List, Optional

TELEMETRY_PROTOCOL_VERSION = 1
TELEMETRY_HEADER_SIZE = 16
TELEMETRY_MAX_PAYLOAD_SIZE = 128
TELEMETRY_MAX_WIRE_SIZE = 160
REBOOT_ROLLBACK_THRESHOLD_US = 500_000

_HEADER_STRUCT = struct.Struct("<BBBBHHQ")
_FAST_STRUCT = struct.Struct("<HH14f4h")
_SYSTEM_STRUCT = struct.Struct("<6BH3hHI2HI")
_REPLY_STRUCT = struct.Struct("<I8BI3h")


class TelemetryTopic(IntEnum):
    FAST_STATE = 0x01
    SYSTEM_HEALTH = 0x02
    COMMAND_REPLY = 0x03
    EVENT_NOTICE = 0x04


class FastFlags(IntFlag):
    IMU_VALID = 1 << 0
    ATTITUDE_VALID = 1 << 1
    BODY_CALIBRATED = 1 << 2
    M0_VALID = 1 << 3
    M1_VALID = 1 << 4
    VEHICLE_STATE_VALID = 1 << 5
    CONTROL_ENABLED = 1 << 6
    MOTOR_CURRENT_VALID = 1 << 7


class SysFlags(IntFlag):
    BUSES_INIT = 1 << 0
    IMU_ENDPOINT_INIT = 1 << 1
    M0_ENDPOINT_INIT = 1 << 2
    M1_ENDPOINT_INIT = 1 << 3
    IMU_CHIP_INIT = 1 << 4
    IMU_BIAS_CALIBRATED = 1 << 5
    MOTORS_READY = 1 << 6
    BUS_VOLTAGE_VALID = 1 << 7


class ReplyFlags(IntFlag):
    FINAL_RESULT = 1 << 0
    APPLIED = 1 << 1
    READY = 1 << 2
    OUTPUT_ENABLED = 1 << 3


class Source(IntEnum):
    NONE = 0
    SERIAL = 1
    GAMEPAD = 2
    PHONE_BLUETOOTH = 3
    WIFI = 4


class Mode(IntEnum):
    BOOT = 0
    STANDBY = 1
    CALIBRATING = 2
    BALANCING = 3
    FAULT = 4


class Fault(IntEnum):
    NONE = 0
    EMERGENCY = 1
    INVALID_STATE = 2
    INVALID_CONTROL = 3
    TIMING = 4
    TILT = 5
    CALIBRATION = 6


class Action(IntEnum):
    HELP = 0
    STATUS = 1
    ACQUIRE = 2
    RELEASE = 3
    DRIVE = 4
    STOP = 5
    SET_PARAM = 6
    SET_TELEMETRY = 7
    CALIBRATE = 8
    ARM = 9
    DISARM = 10
    EMERGENCY = 11
    RESET = 12


class TelemetryMode(IntEnum):
    OFF = 0
    TEXT = 1
    BINARY = 2


class ResultCode(IntEnum):
    APPLIED = 0
    REJECTED = 1


class Reason(IntEnum):
    OK = 0
    INVALID_ARGUMENT = 1
    BUSY = 2
    NOT_OWNER = 3
    STALE = 4
    NOT_READY = 5
    FAULTED = 6
    INVALID_MODE = 7


class CalibrationState(IntEnum):
    UNAVAILABLE = 0
    IDLE = 1
    RUNNING = 2
    READY = 3
    FAILED = 4


class DecodeEvent(str, Enum):
    NONE = "none"
    FAST_STATE = "fast_state"
    SYSTEM_HEALTH = "system_health"
    COMMAND_REPLY = "command_reply"
    EVENT_NOTICE = "event_notice"
    FRAMING_ERROR = "framing_error"
    CRC_ERROR = "crc_error"
    UNSUPPORTED_VERSION = "unsupported_version"
    UNKNOWN_TOPIC = "unknown_topic"


@dataclass
class TelemetryHeader:
    version: int = TELEMETRY_PROTOCOL_VERSION
    topic: TelemetryTopic = TelemetryTopic.FAST_STATE
    flags: int = 0
    payload_length: int = 0
    boot_session: int = 1
    sequence: int = 0
    timestamp_us: int = 0


@dataclass
class FastTelemetryFrame:
    boot_session: int = 1
    sequence: int = 0
    timestamp_us: int = 0
    flags: int = 0
    imu_age_us: int = 0
    encoder_age_us: int = 0
    accel_x_mps2: float = 0.0
    accel_y_mps2: float = 0.0
    accel_z_mps2: float = 0.0
    gyro_x_radps: float = 0.0
    gyro_y_radps: float = 0.0
    gyro_z_radps: float = 0.0
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    m0_angle_rad: float = 0.0
    m1_angle_rad: float = 0.0
    m0_speed_radps: float = 0.0
    m1_speed_radps: float = 0.0
    position_m: float = 0.0
    speed_mps: float = 0.0
    left_torque_nm: float = 0.0
    right_torque_nm: float = 0.0
    left_iq_a: float = 0.0
    right_iq_a: float = 0.0


@dataclass
class SystemTelemetryFrame:
    boot_session: int = 1
    sequence: int = 0
    timestamp_us: int = 0
    flags: int = 0
    mode: Mode = Mode.BOOT
    fault: Fault = Fault.NONE
    owner: Source = Source.NONE
    calibration: CalibrationState = CalibrationState.UNAVAILABLE
    m0_magnet_status: int = 0
    m1_magnet_status: int = 0
    bus_voltage_mv: int = 0
    cmd_speed_mps: float = 0.0
    cmd_yaw_rate_radps: float = 0.0
    pitch_offset_rad: float = 0.0
    slow_dt_us: int = 0
    imu_failures: int = 0
    m0_failures: int = 0
    m1_failures: int = 0
    telemetry_dropped: int = 0


@dataclass
class ReplyTelemetryFrame:
    boot_session: int = 1
    sequence: int = 0
    timestamp_us: int = 0
    is_final_result: bool = True
    request_id: int = 0
    action: Action = Action.STATUS
    code: ResultCode = ResultCode.REJECTED
    reason: Reason = Reason.INVALID_ARGUMENT
    mode: Mode = Mode.BOOT
    fault: Fault = Fault.NONE
    owner: Source = Source.NONE
    telemetry_mode: TelemetryMode = TelemetryMode.TEXT
    owner_session: int = 0
    ref_speed_mps: float = 0.0
    ref_yaw_rate_radps: float = 0.0
    pitch_offset_rad: float = 0.0
    ready: bool = False
    output_enabled: bool = False


@dataclass
class DecodedPacket:
    event: DecodeEvent = DecodeEvent.NONE
    header: TelemetryHeader = field(default_factory=TelemetryHeader)
    fast: Optional[FastTelemetryFrame] = None
    system: Optional[SystemTelemetryFrame] = None
    reply: Optional[ReplyTelemetryFrame] = None
    notice_text: str = ""


@dataclass
class DecoderStats:
    packets_ok: int = 0
    framing_errors: int = 0
    crc_errors: int = 0
    unsupported_versions: int = 0
    unknown_topics: int = 0


def crc16_ccitt(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, xorout=0x0000."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def _quantize_i16(value: float, scale: float) -> int:
    if not math.isfinite(value):
        return 0
    v32 = struct.unpack("<f", struct.pack("<f", float(value)))[0]
    s32 = struct.unpack("<f", struct.pack("<f", float(scale)))[0]
    prod = struct.unpack("<f", struct.pack("<f", v32 * s32))[0]
    rounded = math.floor(prod + 0.5) if prod >= 0.0 else math.ceil(prod - 0.5)
    return max(-32768, min(32767, int(rounded)))


def cobs_encode(raw: bytes) -> bytes:
    """COBS encode with trailing 0x00 delimiter."""
    out = bytearray([0])
    code_idx = 0
    code = 1
    for i, byte in enumerate(raw):
        if byte == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(byte)
            code += 1
            if code == 0xFF and (i + 1 < len(raw)):
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    out.append(0x00)
    return bytes(out)


def cobs_decode(encoded: bytes) -> Optional[bytes]:
    if not encoded:
        return None
    out = bytearray()
    idx = 0
    n = len(encoded)
    while idx < n:
        code = encoded[idx]
        idx += 1
        if code == 0:
            return None
        copy_len = code - 1
        if idx + copy_len > n:
            return None
        chunk = encoded[idx : idx + copy_len]
        if 0 in chunk:
            return None
        out.extend(chunk)
        idx += copy_len
        if code < 0xFF and idx < n:
            out.append(0)
    return bytes(out)


def _frame_with_crc(topic: TelemetryTopic, flags: int, boot_session: int, sequence: int,
                    timestamp_us: int, payload: bytes) -> bytes:
    header = _HEADER_STRUCT.pack(
        TELEMETRY_PROTOCOL_VERSION,
        int(topic) & 0xFF,
        flags & 0xFF,
        len(payload) & 0xFF,
        boot_session & 0xFFFF,
        sequence & 0xFFFF,
        timestamp_us & 0xFFFFFFFFFFFFFFFF,
    )
    body = header + payload
    crc = crc16_ccitt(body)
    return cobs_encode(body + struct.pack("<H", crc))


def encode_fast_telemetry(frame: FastTelemetryFrame) -> bytes:
    payload = _FAST_STRUCT.pack(
        frame.imu_age_us & 0xFFFF,
        frame.encoder_age_us & 0xFFFF,
        frame.accel_x_mps2,
        frame.accel_y_mps2,
        frame.accel_z_mps2,
        frame.gyro_x_radps,
        frame.gyro_y_radps,
        frame.gyro_z_radps,
        frame.roll_rad,
        frame.pitch_rad,
        frame.m0_angle_rad,
        frame.m1_angle_rad,
        frame.m0_speed_radps,
        frame.m1_speed_radps,
        frame.position_m,
        frame.speed_mps,
        _quantize_i16(frame.left_torque_nm, 10000.0),
        _quantize_i16(frame.right_torque_nm, 10000.0),
        _quantize_i16(frame.left_iq_a, 1000.0),
        _quantize_i16(frame.right_iq_a, 1000.0),
    )
    return _frame_with_crc(
        TelemetryTopic.FAST_STATE,
        frame.flags,
        frame.boot_session,
        frame.sequence,
        frame.timestamp_us,
        payload,
    )


def encode_system_telemetry(frame: SystemTelemetryFrame) -> bytes:
    payload = _SYSTEM_STRUCT.pack(
        int(frame.mode) & 0xFF,
        int(frame.fault) & 0xFF,
        int(frame.owner) & 0xFF,
        int(frame.calibration) & 0xFF,
        frame.m0_magnet_status & 0xFF,
        frame.m1_magnet_status & 0xFF,
        frame.bus_voltage_mv & 0xFFFF,
        _quantize_i16(frame.cmd_speed_mps, 1000.0),
        _quantize_i16(frame.cmd_yaw_rate_radps, 1000.0),
        _quantize_i16(frame.pitch_offset_rad, 10000.0),
        frame.slow_dt_us & 0xFFFF,
        frame.imu_failures & 0xFFFFFFFF,
        frame.m0_failures & 0xFFFF,
        frame.m1_failures & 0xFFFF,
        frame.telemetry_dropped & 0xFFFFFFFF,
    )
    return _frame_with_crc(
        TelemetryTopic.SYSTEM_HEALTH,
        frame.flags,
        frame.boot_session,
        frame.sequence,
        frame.timestamp_us,
        payload,
    )


def encode_reply_telemetry(frame: ReplyTelemetryFrame) -> bytes:
    flags = 0
    if frame.is_final_result:
        flags |= int(ReplyFlags.FINAL_RESULT)
    if frame.code == ResultCode.APPLIED:
        flags |= int(ReplyFlags.APPLIED)
    if frame.ready:
        flags |= int(ReplyFlags.READY)
    if frame.output_enabled:
        flags |= int(ReplyFlags.OUTPUT_ENABLED)
    payload = _REPLY_STRUCT.pack(
        frame.request_id & 0xFFFFFFFF,
        int(frame.action) & 0xFF,
        int(frame.code) & 0xFF,
        int(frame.reason) & 0xFF,
        int(frame.mode) & 0xFF,
        int(frame.fault) & 0xFF,
        int(frame.owner) & 0xFF,
        int(frame.telemetry_mode) & 0xFF,
        0,
        frame.owner_session & 0xFFFFFFFF,
        _quantize_i16(frame.ref_speed_mps, 1000.0),
        _quantize_i16(frame.ref_yaw_rate_radps, 1000.0),
        _quantize_i16(frame.pitch_offset_rad, 10000.0),
    )
    return _frame_with_crc(
        TelemetryTopic.COMMAND_REPLY,
        flags,
        frame.boot_session,
        frame.sequence,
        frame.timestamp_us,
        payload,
    )


def encode_notice_telemetry(boot_session: int, sequence: int, timestamp_us: int, text: str) -> bytes:
    payload = text.encode("utf-8")
    if len(payload) > TELEMETRY_MAX_PAYLOAD_SIZE:
        raise ValueError(f"Notice text exceeds {TELEMETRY_MAX_PAYLOAD_SIZE} bytes")
    return _frame_with_crc(TelemetryTopic.EVENT_NOTICE, 0, boot_session, sequence, timestamp_us, payload)


class TelemetryDecoder:
    """Streaming COBS + CRC16 decoder resilient to arbitrary fragmentation and line noise."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._overflow = False
        self.stats = DecoderStats()

    def reset(self) -> None:
        self._buf.clear()
        self._overflow = False

    def feed_bytes(self, chunk: bytes) -> List[DecodedPacket]:
        out: List[DecodedPacket] = []
        for b in chunk:
            pkt = self.feed_byte(b)
            if pkt is not None:
                out.append(pkt)
        return out

    def feed_byte(self, byte: int) -> Optional[DecodedPacket]:
        if byte != 0x00:
            if not self._overflow:
                if len(self._buf) < TELEMETRY_MAX_WIRE_SIZE:
                    self._buf.append(byte)
                else:
                    self._overflow = True
            return None

        if not self._buf and not self._overflow:
            return None

        had_overflow = self._overflow
        encoded = bytes(self._buf)
        self._buf.clear()
        self._overflow = False

        if had_overflow:
            self.stats.framing_errors += 1
            return DecodedPacket(event=DecodeEvent.FRAMING_ERROR)

        raw = cobs_decode(encoded)
        if raw is None or len(raw) < TELEMETRY_HEADER_SIZE + 2:
            self.stats.framing_errors += 1
            return DecodedPacket(event=DecodeEvent.FRAMING_ERROR)

        body = raw[:-2]
        (expected_crc,) = struct.unpack("<H", raw[-2:])
        if crc16_ccitt(body) != expected_crc:
            self.stats.crc_errors += 1
            return DecodedPacket(event=DecodeEvent.CRC_ERROR)

        version, raw_topic, flags, payload_len, boot_session, seq, ts_us = _HEADER_STRUCT.unpack(
            body[:TELEMETRY_HEADER_SIZE]
        )
        hdr = TelemetryHeader(
            version=version,
            topic=TelemetryTopic.FAST_STATE,
            flags=flags,
            payload_length=payload_len,
            boot_session=boot_session,
            sequence=seq,
            timestamp_us=ts_us,
        )

        if version != TELEMETRY_PROTOCOL_VERSION:
            self.stats.unsupported_versions += 1
            return DecodedPacket(event=DecodeEvent.UNSUPPORTED_VERSION, header=hdr)

        payload = body[TELEMETRY_HEADER_SIZE:]
        if len(payload) != payload_len:
            self.stats.framing_errors += 1
            return DecodedPacket(event=DecodeEvent.FRAMING_ERROR, header=hdr)

        if raw_topic == int(TelemetryTopic.FAST_STATE):
            if payload_len != _FAST_STRUCT.size:
                self.stats.framing_errors += 1
                return DecodedPacket(event=DecodeEvent.FRAMING_ERROR, header=hdr)
            hdr.topic = TelemetryTopic.FAST_STATE
            u = _FAST_STRUCT.unpack(payload)
            # Round float32 unpack values cleanly while preserving exact IEEE-754 float32 semantics.
            fast = FastTelemetryFrame(
                boot_session=boot_session,
                sequence=seq,
                timestamp_us=ts_us,
                flags=flags,
                imu_age_us=u[0],
                encoder_age_us=u[1],
                accel_x_mps2=u[2],
                accel_y_mps2=u[3],
                accel_z_mps2=u[4],
                gyro_x_radps=u[5],
                gyro_y_radps=u[6],
                gyro_z_radps=u[7],
                roll_rad=u[8],
                pitch_rad=u[9],
                m0_angle_rad=u[10],
                m1_angle_rad=u[11],
                m0_speed_radps=u[12],
                m1_speed_radps=u[13],
                position_m=u[14],
                speed_mps=u[15],
                left_torque_nm=u[16] * 0.0001,
                right_torque_nm=u[17] * 0.0001,
                left_iq_a=u[18] * 0.001,
                right_iq_a=u[19] * 0.001,
            )
            self.stats.packets_ok += 1
            return DecodedPacket(event=DecodeEvent.FAST_STATE, header=hdr, fast=fast)

        if raw_topic == int(TelemetryTopic.SYSTEM_HEALTH):
            if payload_len != _SYSTEM_STRUCT.size:
                self.stats.framing_errors += 1
                return DecodedPacket(event=DecodeEvent.FRAMING_ERROR, header=hdr)
            u = _SYSTEM_STRUCT.unpack(payload)
            try:
                mode = Mode(u[0])
                fault = Fault(u[1])
                owner = Source(u[2])
                cal = CalibrationState(u[3])
            except ValueError:
                self.stats.framing_errors += 1
                return DecodedPacket(event=DecodeEvent.FRAMING_ERROR, header=hdr)
            hdr.topic = TelemetryTopic.SYSTEM_HEALTH
            sys_frame = SystemTelemetryFrame(
                boot_session=boot_session,
                sequence=seq,
                timestamp_us=ts_us,
                flags=flags,
                mode=mode,
                fault=fault,
                owner=owner,
                calibration=cal,
                m0_magnet_status=u[4],
                m1_magnet_status=u[5],
                bus_voltage_mv=u[6],
                cmd_speed_mps=u[7] * 0.001,
                cmd_yaw_rate_radps=u[8] * 0.001,
                pitch_offset_rad=u[9] * 0.0001,
                slow_dt_us=u[10],
                imu_failures=u[11],
                m0_failures=u[12],
                m1_failures=u[13],
                telemetry_dropped=u[14],
            )
            self.stats.packets_ok += 1
            return DecodedPacket(event=DecodeEvent.SYSTEM_HEALTH, header=hdr, system=sys_frame)

        if raw_topic == int(TelemetryTopic.COMMAND_REPLY):
            if payload_len != _REPLY_STRUCT.size:
                self.stats.framing_errors += 1
                return DecodedPacket(event=DecodeEvent.FRAMING_ERROR, header=hdr)
            u = _REPLY_STRUCT.unpack(payload)
            try:
                action = Action(u[1])
                code = ResultCode(u[2])
                reason = Reason(u[3])
                mode = Mode(u[4])
                fault = Fault(u[5])
                owner = Source(u[6])
                tel_mode = TelemetryMode(u[7])
            except ValueError:
                self.stats.framing_errors += 1
                return DecodedPacket(event=DecodeEvent.FRAMING_ERROR, header=hdr)
            hdr.topic = TelemetryTopic.COMMAND_REPLY
            rep = ReplyTelemetryFrame(
                boot_session=boot_session,
                sequence=seq,
                timestamp_us=ts_us,
                is_final_result=bool(flags & int(ReplyFlags.FINAL_RESULT)),
                request_id=u[0],
                action=action,
                code=code,
                reason=reason,
                mode=mode,
                fault=fault,
                owner=owner,
                telemetry_mode=tel_mode,
                owner_session=u[9],
                ref_speed_mps=u[10] * 0.001,
                ref_yaw_rate_radps=u[11] * 0.001,
                pitch_offset_rad=u[12] * 0.0001,
                ready=bool(flags & int(ReplyFlags.READY)),
                output_enabled=bool(flags & int(ReplyFlags.OUTPUT_ENABLED)),
            )
            self.stats.packets_ok += 1
            return DecodedPacket(event=DecodeEvent.COMMAND_REPLY, header=hdr, reply=rep)

        if raw_topic == int(TelemetryTopic.EVENT_NOTICE):
            if payload_len > TELEMETRY_MAX_PAYLOAD_SIZE:
                self.stats.framing_errors += 1
                return DecodedPacket(event=DecodeEvent.FRAMING_ERROR, header=hdr)
            hdr.topic = TelemetryTopic.EVENT_NOTICE
            text = payload.decode("utf-8", errors="replace")
            self.stats.packets_ok += 1
            return DecodedPacket(event=DecodeEvent.EVENT_NOTICE, header=hdr, notice_text=text)

        self.stats.unknown_topics += 1
        return DecodedPacket(event=DecodeEvent.UNKNOWN_TOPIC, header=hdr)


@dataclass
class LinkCheck:
    accept: bool = False
    session_reset: bool = False
    dropped_before: int = 0
    segment_id: int = 0


@dataclass
class LinkStats:
    accepted_packets: int = 0
    dropped_packets: int = 0
    out_of_order_packets: int = 0
    session_resets: int = 0
    current_segment: int = 0


@dataclass
class _TopicCursor:
    seeded: bool = False
    last_sequence: int = 0
    last_timestamp_us: int = 0


class TelemetryLinkTracker:
    """Tracks per-topic wrapping u16 sequences, dropped gaps and MCU reboot timeline segments."""

    def __init__(self) -> None:
        self._has_session = False
        self._boot_session = 0
        self._latest_device_us = 0
        self._topics = {t: _TopicCursor() for t in TelemetryTopic}
        self.stats = LinkStats()

    def reset(self) -> None:
        self._has_session = False
        self._boot_session = 0
        self._latest_device_us = 0
        self._topics = {t: _TopicCursor() for t in TelemetryTopic}
        self.stats = LinkStats()

    def observe(self, header: TelemetryHeader) -> LinkCheck:
        if header.topic not in self._topics:
            return LinkCheck(segment_id=self.stats.current_segment)

        if not self._has_session:
            self._has_session = True
            self._boot_session = header.boot_session
            self._latest_device_us = header.timestamp_us
            self._topics[header.topic] = _TopicCursor(True, header.sequence, header.timestamp_us)
            self.stats.accepted_packets += 1
            return LinkCheck(accept=True, segment_id=self.stats.current_segment)

        boot_changed = header.boot_session != self._boot_session
        clock_rolled_back = (
            self._latest_device_us > REBOOT_ROLLBACK_THRESHOLD_US
            and header.timestamp_us + REBOOT_ROLLBACK_THRESHOLD_US < self._latest_device_us
        )
        if boot_changed or clock_rolled_back:
            self.stats.session_resets += 1
            self.stats.current_segment += 1
            self._boot_session = header.boot_session
            self._latest_device_us = header.timestamp_us
            self._topics = {t: _TopicCursor() for t in TelemetryTopic}
            self._topics[header.topic] = _TopicCursor(True, header.sequence, header.timestamp_us)
            self.stats.accepted_packets += 1
            return LinkCheck(
                accept=True,
                session_reset=True,
                dropped_before=0,
                segment_id=self.stats.current_segment,
            )

        cursor = self._topics[header.topic]
        if not cursor.seeded:
            self._topics[header.topic] = _TopicCursor(True, header.sequence, header.timestamp_us)
            if header.timestamp_us > self._latest_device_us:
                self._latest_device_us = header.timestamp_us
            self.stats.accepted_packets += 1
            return LinkCheck(accept=True, segment_id=self.stats.current_segment)

        delta = (header.sequence - cursor.last_sequence) & 0xFFFF
        if delta == 0 or delta >= 0x8000 or header.timestamp_us < cursor.last_timestamp_us:
            self.stats.out_of_order_packets += 1
            return LinkCheck(accept=False, segment_id=self.stats.current_segment)

        dropped = delta - 1
        self.stats.dropped_packets += dropped
        self.stats.accepted_packets += 1
        cursor.last_sequence = header.sequence
        cursor.last_timestamp_us = header.timestamp_us
        if header.timestamp_us > self._latest_device_us:
            self._latest_device_us = header.timestamp_us
        return LinkCheck(accept=True, dropped_before=dropped, segment_id=self.stats.current_segment)
