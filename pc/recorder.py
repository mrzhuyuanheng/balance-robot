"""Raw COBS binary stream recorder, replay decoder and honest CSV exporter (never fabricates unmeasured SI values)."""

from __future__ import annotations

import csv
from pathlib import Path
from typing import Any, Dict, List, Optional, Union

from pc.telemetry_codec import (
    DecodeEvent,
    FastFlags,
    FastTelemetryFrame,
    ReplyTelemetryFrame,
    SysFlags,
    SystemTelemetryFrame,
    TelemetryDecoder,
    TelemetryLinkTracker,
)


def fast_frame_to_dict(frame: FastTelemetryFrame, segment_id: int = 0) -> Dict[str, Any]:
    imu_valid = bool(frame.flags & int(FastFlags.IMU_VALID))
    attitude_valid = bool(frame.flags & int(FastFlags.ATTITUDE_VALID))
    body_calibrated = bool(frame.flags & int(FastFlags.BODY_CALIBRATED))
    m0_valid = bool(frame.flags & int(FastFlags.M0_VALID))
    m1_valid = bool(frame.flags & int(FastFlags.M1_VALID))
    vehicle_state_valid = bool(frame.flags & int(FastFlags.VEHICLE_STATE_VALID))
    control_enabled = bool(frame.flags & int(FastFlags.CONTROL_ENABLED))
    motor_current_valid = bool(frame.flags & int(FastFlags.MOTOR_CURRENT_VALID))

    return {
        "segment_id": segment_id,
        "boot_session": frame.boot_session,
        "sequence": frame.sequence,
        "timestamp_us": frame.timestamp_us,
        "flags": frame.flags,
        "imu_valid": imu_valid,
        "attitude_valid": attitude_valid,
        "body_calibrated": body_calibrated,
        "m0_valid": m0_valid,
        "m1_valid": m1_valid,
        "vehicle_state_valid": vehicle_state_valid,
        "control_enabled": control_enabled,
        "motor_current_valid": motor_current_valid,
        "imu_age_us": frame.imu_age_us,
        "encoder_age_us": frame.encoder_age_us,
        "accel_x_mps2": round(frame.accel_x_mps2, 5) if imu_valid else None,
        "accel_y_mps2": round(frame.accel_y_mps2, 5) if imu_valid else None,
        "accel_z_mps2": round(frame.accel_z_mps2, 5) if imu_valid else None,
        "gyro_x_radps": round(frame.gyro_x_radps, 5) if imu_valid else None,
        "gyro_y_radps": round(frame.gyro_y_radps, 5) if imu_valid else None,
        "gyro_z_radps": round(frame.gyro_z_radps, 5) if imu_valid else None,
        "roll_rad": round(frame.roll_rad, 6) if attitude_valid else None,
        "pitch_rad": round(frame.pitch_rad, 6) if attitude_valid else None,
        "m0_angle_rad": round(frame.m0_angle_rad, 5) if m0_valid else None,
        "m1_angle_rad": round(frame.m1_angle_rad, 5) if m1_valid else None,
        "m0_speed_radps": round(frame.m0_speed_radps, 4) if m0_valid else None,
        "m1_speed_radps": round(frame.m1_speed_radps, 4) if m1_valid else None,
        "position_m": round(frame.position_m, 5) if vehicle_state_valid else None,
        "speed_mps": round(frame.speed_mps, 5) if vehicle_state_valid else None,
        "left_torque_nm": round(frame.left_torque_nm, 4),
        "right_torque_nm": round(frame.right_torque_nm, 4),
        "left_iq_a": round(frame.left_iq_a, 3) if motor_current_valid else None,
        "right_iq_a": round(frame.right_iq_a, 3) if motor_current_valid else None,
    }


def system_frame_to_dict(frame: SystemTelemetryFrame, segment_id: int = 0) -> Dict[str, Any]:
    bus_voltage_valid = bool(frame.flags & int(SysFlags.BUS_VOLTAGE_VALID))
    return {
        "segment_id": segment_id,
        "boot_session": frame.boot_session,
        "sequence": frame.sequence,
        "timestamp_us": frame.timestamp_us,
        "flags": frame.flags,
        "buses_init": bool(frame.flags & int(SysFlags.BUSES_INIT)),
        "imu_endpoint_init": bool(frame.flags & int(SysFlags.IMU_ENDPOINT_INIT)),
        "m0_endpoint_init": bool(frame.flags & int(SysFlags.M0_ENDPOINT_INIT)),
        "m1_endpoint_init": bool(frame.flags & int(SysFlags.M1_ENDPOINT_INIT)),
        "imu_chip_init": bool(frame.flags & int(SysFlags.IMU_CHIP_INIT)),
        "imu_bias_calibrated": bool(frame.flags & int(SysFlags.IMU_BIAS_CALIBRATED)),
        "motors_ready": bool(frame.flags & int(SysFlags.MOTORS_READY)),
        "bus_voltage_valid": bus_voltage_valid,
        "mode": frame.mode.name.lower(),
        "fault": frame.fault.name.lower(),
        "owner": frame.owner.name.lower(),
        "calibration": frame.calibration.name.lower(),
        "m0_magnet_status": frame.m0_magnet_status,
        "m1_magnet_status": frame.m1_magnet_status,
        "bus_voltage_v": round(frame.bus_voltage_mv * 0.001, 3) if bus_voltage_valid else None,
        "cmd_speed_mps": round(frame.cmd_speed_mps, 3),
        "cmd_yaw_rate_radps": round(frame.cmd_yaw_rate_radps, 3),
        "pitch_offset_rad": round(frame.pitch_offset_rad, 4),
        "slow_dt_us": frame.slow_dt_us,
        "imu_failures": frame.imu_failures,
        "m0_failures": frame.m0_failures,
        "m1_failures": frame.m1_failures,
        "telemetry_dropped": frame.telemetry_dropped,
    }


def reply_frame_to_dict(frame: ReplyTelemetryFrame, segment_id: int = 0) -> Dict[str, Any]:
    return {
        "segment_id": segment_id,
        "boot_session": frame.boot_session,
        "sequence": frame.sequence,
        "timestamp_us": frame.timestamp_us,
        "stage": "result" if frame.is_final_result else "accepted",
        "request_id": frame.request_id,
        "action": frame.action.name.lower(),
        "code": frame.code.name.lower(),
        "reason": frame.reason.name.lower(),
        "mode": frame.mode.name.lower(),
        "fault": frame.fault.name.lower(),
        "owner": frame.owner.name.lower(),
        "telemetry_mode": frame.telemetry_mode.name.lower(),
        "owner_session": frame.owner_session,
        "ready": frame.ready,
        "output_enabled": frame.output_enabled,
        "ref_speed_mps": round(frame.ref_speed_mps, 3),
        "ref_yaw_rate_radps": round(frame.ref_yaw_rate_radps, 3),
        "pitch_offset_rad": round(frame.pitch_offset_rad, 4),
    }


class CobsLogRecorder:
    """Appends raw COBS wire bytes directly to disk without altering framing or timestamps."""

    def __init__(self, path: Union[str, Path]) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fp = self.path.open("wb")
        self.bytes_written = 0

    def write_bytes(self, data: bytes) -> None:
        if self._fp and data:
            self._fp.write(data)
            self._fp.flush()
            self.bytes_written += len(data)

    def close(self) -> None:
        if self._fp is not None:
            self._fp.close()
            self._fp = None

    def __enter__(self) -> "CobsLogRecorder":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()


def decode_cobs_bytes(raw_bytes: bytes, source_label: str = "REPLAY") -> Dict[str, Any]:
    """Decodes a raw COBS stream into a structured, read-only session dictionary."""
    decoder = TelemetryDecoder()
    tracker = TelemetryLinkTracker()
    fast_frames: List[Dict[str, Any]] = []
    system_frames: List[Dict[str, Any]] = []
    replies: List[Dict[str, Any]] = []
    notices: List[Dict[str, Any]] = []

    for pkt in decoder.feed_bytes(raw_bytes):
        if pkt.event not in (
            DecodeEvent.FAST_STATE,
            DecodeEvent.SYSTEM_HEALTH,
            DecodeEvent.COMMAND_REPLY,
            DecodeEvent.EVENT_NOTICE,
        ):
            continue
        chk = tracker.observe(pkt.header)
        if not chk.accept:
            continue
        if pkt.event == DecodeEvent.FAST_STATE and pkt.fast is not None:
            fast_frames.append(fast_frame_to_dict(pkt.fast, chk.segment_id))
        elif pkt.event == DecodeEvent.SYSTEM_HEALTH and pkt.system is not None:
            system_frames.append(system_frame_to_dict(pkt.system, chk.segment_id))
        elif pkt.event == DecodeEvent.COMMAND_REPLY and pkt.reply is not None:
            replies.append(reply_frame_to_dict(pkt.reply, chk.segment_id))
        elif pkt.event == DecodeEvent.EVENT_NOTICE:
            notices.append(
                {
                    "segment_id": chk.segment_id,
                    "timestamp_us": pkt.header.timestamp_us,
                    "text": pkt.notice_text,
                }
            )

    return {
        "source_mode": source_label,
        "readonly": source_label != "LIVE",
        "wire_bytes": len(raw_bytes),
        "stats": {
            "packets_ok": decoder.stats.packets_ok,
            "crc_errors": decoder.stats.crc_errors,
            "framing_errors": decoder.stats.framing_errors,
            "unsupported_versions": decoder.stats.unsupported_versions,
            "unknown_topics": decoder.stats.unknown_topics,
            "accepted_packets": tracker.stats.accepted_packets,
            "dropped_packets": tracker.stats.dropped_packets,
            "out_of_order_packets": tracker.stats.out_of_order_packets,
            "session_resets": tracker.stats.session_resets,
            "segments": tracker.stats.current_segment + (1 if tracker.stats.accepted_packets > 0 else 0),
        },
        "fast_frames": fast_frames,
        "system_frames": system_frames,
        "replies": replies,
        "notices": notices,
    }


def decode_cobs_file(path: Union[str, Path], source_label: str = "REPLAY") -> Dict[str, Any]:
    raw = Path(path).read_bytes()
    session = decode_cobs_bytes(raw, source_label=source_label)
    session["file_name"] = Path(path).name
    return session


def export_session_csv(session: Dict[str, Any], csv_path: Union[str, Path]) -> None:
    """Exports FastState timeline to CSV, writing empty cells for unmeasured/uncalibrated channels."""
    fieldnames = [
        "segment_id",
        "boot_session",
        "sequence",
        "timestamp_us",
        "body_calibrated",
        "vehicle_state_valid",
        "control_enabled",
        "motor_current_valid",
        "imu_age_us",
        "encoder_age_us",
        "accel_x_mps2",
        "accel_y_mps2",
        "accel_z_mps2",
        "gyro_x_radps",
        "gyro_y_radps",
        "gyro_z_radps",
        "roll_rad",
        "pitch_rad",
        "m0_angle_rad",
        "m1_angle_rad",
        "m0_speed_radps",
        "m1_speed_radps",
        "position_m",
        "speed_mps",
        "left_torque_nm",
        "right_torque_nm",
        "left_iq_a",
        "right_iq_a",
    ]
    out_path = Path(csv_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    bool_cols = {"body_calibrated", "vehicle_state_valid", "control_enabled", "motor_current_valid"}
    with out_path.open("w", newline="", encoding="utf-8") as fp:
        writer = csv.DictWriter(fp, fieldnames=fieldnames)
        writer.writeheader()
        for row in session.get("fast_frames", []):
            out_row: Dict[str, Any] = {}
            for k in fieldnames:
                val: Optional[Any] = row.get(k)
                if k in bool_cols:
                    out_row[k] = "1" if val else "0"
                elif val is None:
                    out_row[k] = ""
                else:
                    out_row[k] = val
            writer.writerow(out_row)
