#include "robot/telemetry_protocol.hpp"

#include <cmath>
#include <cstring>

namespace robot
{
namespace
{

inline constexpr std::size_t kFastPayloadSize = 68;
inline constexpr std::size_t kSystemPayloadSize = 28;
inline constexpr std::size_t kReplyPayloadSize = 22;
inline constexpr std::size_t kCrcSize = 2;
inline constexpr std::size_t kMaxRawFrameSize =
    kTelemetryHeaderSize + kTelemetryMaxPayloadSize + kCrcSize;
inline constexpr TimeUs kRebootRollbackThresholdUs = 500000ULL;

class ByteWriter
{
public:
    ByteWriter(std::uint8_t *data, std::size_t capacity) : data_(data), capacity_(capacity) {}

    void u8(std::uint8_t value)
    {
        if (size_ < capacity_)
        {
            data_[size_++] = value;
        }
        else
        {
            overflow_ = true;
        }
    }

    void u16(std::uint16_t value)
    {
        u8(static_cast<std::uint8_t>(value & 0xFFu));
        u8(static_cast<std::uint8_t>((value >> 8u) & 0xFFu));
    }

    void i16(std::int16_t value)
    {
        u16(static_cast<std::uint16_t>(value));
    }

    void u32(std::uint32_t value)
    {
        u8(static_cast<std::uint8_t>(value & 0xFFu));
        u8(static_cast<std::uint8_t>((value >> 8u) & 0xFFu));
        u8(static_cast<std::uint8_t>((value >> 16u) & 0xFFu));
        u8(static_cast<std::uint8_t>((value >> 24u) & 0xFFu));
    }

    void u64(std::uint64_t value)
    {
        for (unsigned shift = 0; shift < 64; shift += 8)
        {
            u8(static_cast<std::uint8_t>((value >> shift) & 0xFFu));
        }
    }

    void f32(float value)
    {
        std::uint32_t bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        u32(bits);
    }

    void bytes(const std::uint8_t *src, std::size_t length)
    {
        for (std::size_t i = 0; i < length; ++i)
        {
            u8(src[i]);
        }
    }

    std::size_t size() const
    {
        return size_;
    }

    bool ok() const
    {
        return !overflow_;
    }

private:
    std::uint8_t *data_ = nullptr;
    std::size_t capacity_ = 0;
    std::size_t size_ = 0;
    bool overflow_ = false;
};

class ByteReader
{
public:
    ByteReader(const std::uint8_t *data, std::size_t size) : data_(data), size_(size) {}

    std::uint8_t u8()
    {
        if (offset_ >= size_)
        {
            underflow_ = true;
            return 0;
        }
        return data_[offset_++];
    }

    std::uint16_t u16()
    {
        const std::uint16_t b0 = u8();
        const std::uint16_t b1 = u8();
        return static_cast<std::uint16_t>(b0 | static_cast<std::uint16_t>(b1 << 8u));
    }

    std::int16_t i16()
    {
        return static_cast<std::int16_t>(u16());
    }

    std::uint32_t u32()
    {
        const std::uint32_t b0 = u8();
        const std::uint32_t b1 = u8();
        const std::uint32_t b2 = u8();
        const std::uint32_t b3 = u8();
        return b0 | (b1 << 8u) | (b2 << 16u) | (b3 << 24u);
    }

    std::uint64_t u64()
    {
        std::uint64_t out = 0;
        for (unsigned shift = 0; shift < 64; shift += 8)
        {
            out |= static_cast<std::uint64_t>(u8()) << shift;
        }
        return out;
    }

    float f32()
    {
        const std::uint32_t bits = u32();
        float out = 0.0f;
        std::memcpy(&out, &bits, sizeof(out));
        return out;
    }

    bool ok() const
    {
        return !underflow_;
    }

    std::size_t remaining() const
    {
        return (offset_ <= size_) ? (size_ - offset_) : 0;
    }

private:
    const std::uint8_t *data_ = nullptr;
    std::size_t size_ = 0;
    std::size_t offset_ = 0;
    bool underflow_ = false;
};

std::int16_t quantize_i16(float value, float scale)
{
    if (!std::isfinite(value))
    {
        return 0;
    }
    const float scaled = std::round(value * scale);
    if (scaled >= 32767.0f)
    {
        return 32767;
    }
    if (scaled <= -32768.0f)
    {
        return -32768;
    }
    return static_cast<std::int16_t>(scaled);
}

void write_header(ByteWriter &w, TelemetryTopic topic, std::uint8_t flags,
                  std::uint8_t payload_length, std::uint16_t boot_session, std::uint16_t sequence,
                  TimeUs timestamp_us)
{
    w.u8(kTelemetryProtocolVersion);
    w.u8(static_cast<std::uint8_t>(topic));
    w.u8(flags);
    w.u8(payload_length);
    w.u16(boot_session);
    w.u16(sequence);
    w.u64(timestamp_us);
}

// COBS encoder with trailing 0x00 frame delimiter.
// All raw frames in this protocol are <= 146 bytes (< 254 single COBS code block),
// while the loop handles general 0xFF code blocks safely as well.
std::size_t cobs_frame_with_crc(std::uint8_t *raw, std::size_t raw_without_crc_size,
                                std::uint8_t *wire, std::size_t wire_capacity)
{
    if (wire == nullptr || raw_without_crc_size + kCrcSize > kMaxRawFrameSize)
    {
        return 0;
    }

    const std::uint16_t crc = crc16_ccitt(raw, raw_without_crc_size);
    raw[raw_without_crc_size] = static_cast<std::uint8_t>(crc & 0xFFu);
    raw[raw_without_crc_size + 1] = static_cast<std::uint8_t>((crc >> 8u) & 0xFFu);
    const std::size_t raw_len = raw_without_crc_size + kCrcSize;

    // Worst-case COBS size: raw_len + ceil(raw_len / 254) + 1 delimiter.
    const std::size_t min_needed = raw_len + (raw_len / 254u) + 2u;
    if (wire_capacity < min_needed)
    {
        return 0;
    }

    std::size_t write_idx = 1;
    std::size_t code_idx = 0;
    std::uint8_t code = 1;

    for (std::size_t i = 0; i < raw_len; ++i)
    {
        if (raw[i] == 0)
        {
            wire[code_idx] = code;
            code_idx = write_idx++;
            code = 1;
        }
        else
        {
            wire[write_idx++] = raw[i];
            ++code;
            if (code == 0xFFu && (i + 1 < raw_len))
            {
                wire[code_idx] = code;
                code_idx = write_idx++;
                code = 1;
            }
        }
    }

    wire[code_idx] = code;
    wire[write_idx++] = 0x00;
    return write_idx;
}

bool cobs_decode(const std::uint8_t *encoded, std::size_t encoded_len, std::uint8_t *decoded,
                 std::size_t decoded_capacity, std::size_t &decoded_len)
{
    decoded_len = 0;
    if (encoded_len == 0)
    {
        return false;
    }

    std::size_t read_idx = 0;
    std::size_t write_idx = 0;

    while (read_idx < encoded_len)
    {
        const std::uint8_t code = encoded[read_idx++];
        if (code == 0)
        {
            return false;
        }
        const std::size_t copy_count = static_cast<std::size_t>(code - 1u);
        if (read_idx + copy_count > encoded_len)
        {
            return false;
        }
        if (write_idx + copy_count > decoded_capacity)
        {
            return false;
        }
        for (std::size_t i = 0; i < copy_count; ++i)
        {
            if (encoded[read_idx + i] == 0)
            {
                return false;
            }
            decoded[write_idx++] = encoded[read_idx + i];
        }
        read_idx += copy_count;
        if (code < 0xFFu && read_idx < encoded_len)
        {
            if (write_idx >= decoded_capacity)
            {
                return false;
            }
            decoded[write_idx++] = 0x00;
        }
    }

    decoded_len = write_idx;
    return true;
}

bool valid_mode(std::uint8_t v)
{
    return v <= static_cast<std::uint8_t>(Mode::Fault);
}

bool valid_fault(std::uint8_t v)
{
    return v <= static_cast<std::uint8_t>(Fault::Calibration);
}

bool valid_source(std::uint8_t v)
{
    return v <= static_cast<std::uint8_t>(Source::Wifi);
}

bool valid_calibration(std::uint8_t v)
{
    return v <= static_cast<std::uint8_t>(CalibrationState::Failed);
}

bool valid_action(std::uint8_t v)
{
    return v <= static_cast<std::uint8_t>(Action::Reset);
}

bool valid_result_code(std::uint8_t v)
{
    return v <= static_cast<std::uint8_t>(ResultCode::Rejected);
}

bool valid_reason(std::uint8_t v)
{
    return v <= static_cast<std::uint8_t>(Reason::InvalidMode);
}

bool valid_telemetry_mode(std::uint8_t v)
{
    return v <= static_cast<std::uint8_t>(TelemetryMode::Binary);
}

int topic_index(TelemetryTopic topic)
{
    switch (topic)
    {
    case TelemetryTopic::FastState:
        return 0;
    case TelemetryTopic::SystemHealth:
        return 1;
    case TelemetryTopic::CommandReply:
        return 2;
    case TelemetryTopic::EventNotice:
        return 3;
    }
    return -1;
}

} // namespace

// CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, refin=false, refout=false, xorout=0x0000.
std::uint16_t crc16_ccitt(const std::uint8_t *data, std::size_t length)
{
    std::uint16_t crc = 0xFFFFu;
    if (data == nullptr)
    {
        return crc;
    }
    for (std::size_t i = 0; i < length; ++i)
    {
        crc ^= static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[i]) << 8u);
        for (unsigned bit = 0; bit < 8; ++bit)
        {
            if ((crc & 0x8000u) != 0)
            {
                crc = static_cast<std::uint16_t>((crc << 1u) ^ 0x1021u);
            }
            else
            {
                crc = static_cast<std::uint16_t>(crc << 1u);
            }
        }
    }
    return crc;
}

std::size_t encode_fast_telemetry(const FastTelemetryFrame &frame, std::uint8_t *wire,
                                  std::size_t capacity)
{
    std::uint8_t raw[kMaxRawFrameSize] = {};
    ByteWriter w(raw, kTelemetryHeaderSize + kFastPayloadSize);
    write_header(w, TelemetryTopic::FastState, frame.flags, kFastPayloadSize, frame.boot_session,
                 frame.sequence, frame.timestamp_us);
    w.u16(frame.imu_age_us);
    w.u16(frame.encoder_age_us);
    w.f32(frame.acceleration_mps2.x);
    w.f32(frame.acceleration_mps2.y);
    w.f32(frame.acceleration_mps2.z);
    w.f32(frame.gyro_radps.x);
    w.f32(frame.gyro_radps.y);
    w.f32(frame.gyro_radps.z);
    w.f32(frame.roll_rad);
    w.f32(frame.pitch_rad);
    w.f32(frame.m0_angle_rad);
    w.f32(frame.m1_angle_rad);
    w.f32(frame.m0_speed_radps);
    w.f32(frame.m1_speed_radps);
    w.f32(frame.position_m);
    w.f32(frame.speed_mps);
    w.i16(quantize_i16(frame.left_torque_nm, 10000.0f));
    w.i16(quantize_i16(frame.right_torque_nm, 10000.0f));
    w.i16(quantize_i16(frame.left_iq_a, 1000.0f));
    w.i16(quantize_i16(frame.right_iq_a, 1000.0f));
    if (!w.ok() || w.size() != kTelemetryHeaderSize + kFastPayloadSize)
    {
        return 0;
    }
    return cobs_frame_with_crc(raw, w.size(), wire, capacity);
}

std::size_t encode_system_telemetry(const SystemTelemetryFrame &frame, std::uint8_t *wire,
                                    std::size_t capacity)
{
    std::uint8_t raw[kMaxRawFrameSize] = {};
    ByteWriter w(raw, kTelemetryHeaderSize + kSystemPayloadSize);
    write_header(w, TelemetryTopic::SystemHealth, frame.flags, kSystemPayloadSize,
                 frame.boot_session, frame.sequence, frame.timestamp_us);
    w.u8(static_cast<std::uint8_t>(frame.mode));
    w.u8(static_cast<std::uint8_t>(frame.fault));
    w.u8(static_cast<std::uint8_t>(frame.owner));
    w.u8(static_cast<std::uint8_t>(frame.calibration));
    w.u8(frame.m0_magnet_status);
    w.u8(frame.m1_magnet_status);
    w.u16(frame.bus_voltage_mv);
    w.i16(quantize_i16(frame.cmd_speed_mps, 1000.0f));
    w.i16(quantize_i16(frame.cmd_yaw_rate_radps, 1000.0f));
    w.i16(quantize_i16(frame.pitch_offset_rad, 10000.0f));
    w.u16(frame.slow_dt_us);
    w.u32(frame.imu_failures);
    w.u16(frame.m0_failures);
    w.u16(frame.m1_failures);
    w.u32(frame.telemetry_dropped);
    if (!w.ok() || w.size() != kTelemetryHeaderSize + kSystemPayloadSize)
    {
        return 0;
    }
    return cobs_frame_with_crc(raw, w.size(), wire, capacity);
}

std::size_t encode_reply_telemetry(const ReplyTelemetryFrame &frame, std::uint8_t *wire,
                                   std::size_t capacity)
{
    std::uint8_t flags = 0;
    if (frame.is_final_result)
    {
        flags |= reply_flags::kFinalResult;
    }
    if (frame.result.code == ResultCode::Applied)
    {
        flags |= reply_flags::kApplied;
    }
    if (frame.result.snapshot.ready)
    {
        flags |= reply_flags::kReady;
    }
    if (frame.result.snapshot.motors.enabled)
    {
        flags |= reply_flags::kOutputEnabled;
    }

    std::uint8_t raw[kMaxRawFrameSize] = {};
    ByteWriter w(raw, kTelemetryHeaderSize + kReplyPayloadSize);
    write_header(w, TelemetryTopic::CommandReply, flags, kReplyPayloadSize, frame.boot_session,
                 frame.sequence, frame.timestamp_us);
    w.u32(frame.result.request_id);
    w.u8(static_cast<std::uint8_t>(frame.action));
    w.u8(static_cast<std::uint8_t>(frame.result.code));
    w.u8(static_cast<std::uint8_t>(frame.result.reason));
    w.u8(static_cast<std::uint8_t>(frame.result.snapshot.mode));
    w.u8(static_cast<std::uint8_t>(frame.result.snapshot.fault));
    w.u8(static_cast<std::uint8_t>(frame.result.snapshot.owner));
    w.u8(static_cast<std::uint8_t>(frame.result.snapshot.telemetry_mode));
    w.u8(0);
    w.u32(frame.result.snapshot.owner_session);
    w.i16(quantize_i16(frame.result.snapshot.reference.speed_mps, 1000.0f));
    w.i16(quantize_i16(frame.result.snapshot.reference.yaw_rate_radps, 1000.0f));
    w.i16(quantize_i16(frame.result.snapshot.pitch_offset_rad, 10000.0f));
    if (!w.ok() || w.size() != kTelemetryHeaderSize + kReplyPayloadSize)
    {
        return 0;
    }
    return cobs_frame_with_crc(raw, w.size(), wire, capacity);
}

std::size_t encode_notice_telemetry(std::uint16_t boot_session, std::uint16_t sequence,
                                    TimeUs timestamp_us, std::string_view text, std::uint8_t *wire,
                                    std::size_t capacity)
{
    if (text.size() > kTelemetryMaxPayloadSize)
    {
        return 0;
    }
    std::uint8_t raw[kMaxRawFrameSize] = {};
    ByteWriter w(raw, kTelemetryHeaderSize + text.size());
    write_header(w, TelemetryTopic::EventNotice, 0, static_cast<std::uint8_t>(text.size()),
                 boot_session, sequence, timestamp_us);
    w.bytes(reinterpret_cast<const std::uint8_t *>(text.data()), text.size());
    if (!w.ok() || w.size() != kTelemetryHeaderSize + text.size())
    {
        return 0;
    }
    return cobs_frame_with_crc(raw, w.size(), wire, capacity);
}

void TelemetryDecoder::reset()
{
    size_ = 0;
    overflow_ = false;
}

DecodedPacket TelemetryDecoder::feed(std::uint8_t byte)
{
    DecodedPacket out;

    if (byte != 0x00)
    {
        if (!overflow_)
        {
            if (size_ < sizeof(buffer_))
            {
                buffer_[size_++] = byte;
            }
            else
            {
                overflow_ = true;
            }
        }
        return out;
    }

    // 0x00 delimiter arrived. Ignore empty idle delimiters cleanly.
    if (size_ == 0 && !overflow_)
    {
        return out;
    }

    const bool had_overflow = overflow_;
    const std::size_t encoded_len = size_;
    size_ = 0;
    overflow_ = false;

    if (had_overflow)
    {
        ++stats_.framing_errors;
        out.event = DecodeEvent::FramingError;
        return out;
    }

    std::uint8_t raw[kMaxRawFrameSize] = {};
    std::size_t raw_len = 0;
    if (!cobs_decode(buffer_, encoded_len, raw, sizeof(raw), raw_len) ||
        raw_len < kTelemetryHeaderSize + kCrcSize)
    {
        ++stats_.framing_errors;
        out.event = DecodeEvent::FramingError;
        return out;
    }

    const std::size_t body_len = raw_len - kCrcSize;
    const std::uint16_t expected_crc = static_cast<std::uint16_t>(
        raw[body_len] | (static_cast<std::uint16_t>(raw[body_len + 1]) << 8u));
    const std::uint16_t actual_crc = crc16_ccitt(raw, body_len);
    if (actual_crc != expected_crc)
    {
        ++stats_.crc_errors;
        out.event = DecodeEvent::CrcError;
        return out;
    }

    ByteReader r(raw, body_len);
    const std::uint8_t version = r.u8();
    const std::uint8_t raw_topic = r.u8();
    const std::uint8_t flags = r.u8();
    const std::uint8_t payload_length = r.u8();
    const std::uint16_t boot_session = r.u16();
    const std::uint16_t sequence = r.u16();
    const TimeUs timestamp_us = r.u64();

    out.header.version = version;
    out.header.flags = flags;
    out.header.payload_length = payload_length;
    out.header.boot_session = boot_session;
    out.header.sequence = sequence;
    out.header.timestamp_us = timestamp_us;

    if (version != kTelemetryProtocolVersion)
    {
        ++stats_.unsupported_versions;
        out.event = DecodeEvent::UnsupportedVersion;
        return out;
    }

    if (r.remaining() != payload_length)
    {
        ++stats_.framing_errors;
        out.event = DecodeEvent::FramingError;
        return out;
    }

    switch (raw_topic)
    {
    case static_cast<std::uint8_t>(TelemetryTopic::FastState):
    {
        if (payload_length != kFastPayloadSize)
        {
            ++stats_.framing_errors;
            out.event = DecodeEvent::FramingError;
            return out;
        }
        out.header.topic = TelemetryTopic::FastState;
        out.fast.boot_session = boot_session;
        out.fast.sequence = sequence;
        out.fast.timestamp_us = timestamp_us;
        out.fast.flags = flags;
        out.fast.imu_age_us = r.u16();
        out.fast.encoder_age_us = r.u16();
        out.fast.acceleration_mps2.x = r.f32();
        out.fast.acceleration_mps2.y = r.f32();
        out.fast.acceleration_mps2.z = r.f32();
        out.fast.gyro_radps.x = r.f32();
        out.fast.gyro_radps.y = r.f32();
        out.fast.gyro_radps.z = r.f32();
        out.fast.roll_rad = r.f32();
        out.fast.pitch_rad = r.f32();
        out.fast.m0_angle_rad = r.f32();
        out.fast.m1_angle_rad = r.f32();
        out.fast.m0_speed_radps = r.f32();
        out.fast.m1_speed_radps = r.f32();
        out.fast.position_m = r.f32();
        out.fast.speed_mps = r.f32();
        out.fast.left_torque_nm = static_cast<float>(r.i16()) * 0.0001f;
        out.fast.right_torque_nm = static_cast<float>(r.i16()) * 0.0001f;
        out.fast.left_iq_a = static_cast<float>(r.i16()) * 0.001f;
        out.fast.right_iq_a = static_cast<float>(r.i16()) * 0.001f;
        if (!r.ok() || r.remaining() != 0)
        {
            ++stats_.framing_errors;
            out.event = DecodeEvent::FramingError;
            return out;
        }
        ++stats_.packets_ok;
        out.event = DecodeEvent::FastState;
        return out;
    }

    case static_cast<std::uint8_t>(TelemetryTopic::SystemHealth):
    {
        if (payload_length != kSystemPayloadSize)
        {
            ++stats_.framing_errors;
            out.event = DecodeEvent::FramingError;
            return out;
        }
        const std::uint8_t mode_raw = r.u8();
        const std::uint8_t fault_raw = r.u8();
        const std::uint8_t owner_raw = r.u8();
        const std::uint8_t cal_raw = r.u8();
        if (!valid_mode(mode_raw) || !valid_fault(fault_raw) || !valid_source(owner_raw) ||
            !valid_calibration(cal_raw))
        {
            ++stats_.framing_errors;
            out.event = DecodeEvent::FramingError;
            return out;
        }
        out.header.topic = TelemetryTopic::SystemHealth;
        out.system.boot_session = boot_session;
        out.system.sequence = sequence;
        out.system.timestamp_us = timestamp_us;
        out.system.flags = flags;
        out.system.mode = static_cast<Mode>(mode_raw);
        out.system.fault = static_cast<Fault>(fault_raw);
        out.system.owner = static_cast<Source>(owner_raw);
        out.system.calibration = static_cast<CalibrationState>(cal_raw);
        out.system.m0_magnet_status = r.u8();
        out.system.m1_magnet_status = r.u8();
        out.system.bus_voltage_mv = r.u16();
        out.system.cmd_speed_mps = static_cast<float>(r.i16()) * 0.001f;
        out.system.cmd_yaw_rate_radps = static_cast<float>(r.i16()) * 0.001f;
        out.system.pitch_offset_rad = static_cast<float>(r.i16()) * 0.0001f;
        out.system.slow_dt_us = r.u16();
        out.system.imu_failures = r.u32();
        out.system.m0_failures = r.u16();
        out.system.m1_failures = r.u16();
        out.system.telemetry_dropped = r.u32();
        if (!r.ok() || r.remaining() != 0)
        {
            ++stats_.framing_errors;
            out.event = DecodeEvent::FramingError;
            return out;
        }
        ++stats_.packets_ok;
        out.event = DecodeEvent::SystemHealth;
        return out;
    }

    case static_cast<std::uint8_t>(TelemetryTopic::CommandReply):
    {
        if (payload_length != kReplyPayloadSize)
        {
            ++stats_.framing_errors;
            out.event = DecodeEvent::FramingError;
            return out;
        }
        const std::uint32_t req_id = r.u32();
        const std::uint8_t action_raw = r.u8();
        const std::uint8_t code_raw = r.u8();
        const std::uint8_t reason_raw = r.u8();
        const std::uint8_t mode_raw = r.u8();
        const std::uint8_t fault_raw = r.u8();
        const std::uint8_t owner_raw = r.u8();
        const std::uint8_t tel_raw = r.u8();
        (void)r.u8(); // reserved
        if (!valid_action(action_raw) || !valid_result_code(code_raw) ||
            !valid_reason(reason_raw) || !valid_mode(mode_raw) || !valid_fault(fault_raw) ||
            !valid_source(owner_raw) || !valid_telemetry_mode(tel_raw))
        {
            ++stats_.framing_errors;
            out.event = DecodeEvent::FramingError;
            return out;
        }
        out.header.topic = TelemetryTopic::CommandReply;
        out.reply.boot_session = boot_session;
        out.reply.sequence = sequence;
        out.reply.timestamp_us = timestamp_us;
        out.reply.is_final_result = (flags & reply_flags::kFinalResult) != 0;
        out.reply.action = static_cast<Action>(action_raw);
        out.reply.result.request_id = req_id;
        out.reply.result.code = static_cast<ResultCode>(code_raw);
        out.reply.result.reason = static_cast<Reason>(reason_raw);
        out.reply.result.snapshot.mode = static_cast<Mode>(mode_raw);
        out.reply.result.snapshot.fault = static_cast<Fault>(fault_raw);
        out.reply.result.snapshot.owner = static_cast<Source>(owner_raw);
        out.reply.result.snapshot.telemetry_mode = static_cast<TelemetryMode>(tel_raw);
        out.reply.result.snapshot.owner_session = r.u32();
        out.reply.result.snapshot.reference.speed_mps = static_cast<float>(r.i16()) * 0.001f;
        out.reply.result.snapshot.reference.yaw_rate_radps = static_cast<float>(r.i16()) * 0.001f;
        out.reply.result.snapshot.pitch_offset_rad = static_cast<float>(r.i16()) * 0.0001f;
        out.reply.result.snapshot.ready = (flags & reply_flags::kReady) != 0;
        out.reply.result.snapshot.motors.enabled = (flags & reply_flags::kOutputEnabled) != 0;
        out.reply.result.snapshot.updated_us = timestamp_us;
        if (!r.ok() || r.remaining() != 0)
        {
            ++stats_.framing_errors;
            out.event = DecodeEvent::FramingError;
            return out;
        }
        ++stats_.packets_ok;
        out.event = DecodeEvent::CommandReply;
        return out;
    }

    case static_cast<std::uint8_t>(TelemetryTopic::EventNotice):
    {
        if (payload_length > kTelemetryMaxPayloadSize)
        {
            ++stats_.framing_errors;
            out.event = DecodeEvent::FramingError;
            return out;
        }
        out.header.topic = TelemetryTopic::EventNotice;
        out.notice.boot_session = boot_session;
        out.notice.sequence = sequence;
        out.notice.timestamp_us = timestamp_us;
        out.notice.length = payload_length;
        for (std::uint8_t i = 0; i < payload_length; ++i)
        {
            out.notice.text[i] = static_cast<char>(r.u8());
        }
        out.notice.text[payload_length] = '\0';
        if (!r.ok() || r.remaining() != 0)
        {
            ++stats_.framing_errors;
            out.event = DecodeEvent::FramingError;
            return out;
        }
        ++stats_.packets_ok;
        out.event = DecodeEvent::EventNotice;
        return out;
    }

    default:
        ++stats_.unknown_topics;
        out.event = DecodeEvent::UnknownTopic;
        return out;
    }
}

void TelemetryLinkTracker::reset()
{
    has_session_ = false;
    boot_session_ = 0;
    latest_device_us_ = 0;
    for (auto &cursor : topics_)
    {
        cursor = {};
    }
    stats_ = {};
}

LinkCheck TelemetryLinkTracker::observe(const TelemetryHeader &header)
{
    LinkCheck out;
    const int idx = topic_index(header.topic);
    if (idx < 0)
    {
        out.segment_id = stats_.current_segment;
        return out;
    }

    if (!has_session_)
    {
        has_session_ = true;
        boot_session_ = header.boot_session;
        latest_device_us_ = header.timestamp_us;
        topics_[idx] = {true, header.sequence, header.timestamp_us};
        ++stats_.accepted_packets;
        out.accept = true;
        out.segment_id = stats_.current_segment;
        return out;
    }

    const bool boot_id_changed = (header.boot_session != boot_session_);
    const bool clock_rolled_back =
        (latest_device_us_ > kRebootRollbackThresholdUs) &&
        (header.timestamp_us + kRebootRollbackThresholdUs < latest_device_us_);

    if (boot_id_changed || clock_rolled_back)
    {
        ++stats_.session_resets;
        ++stats_.current_segment;
        boot_session_ = header.boot_session;
        latest_device_us_ = header.timestamp_us;
        for (auto &cursor : topics_)
        {
            cursor = {};
        }
        topics_[idx] = {true, header.sequence, header.timestamp_us};
        ++stats_.accepted_packets;
        out.accept = true;
        out.session_reset = true;
        out.segment_id = stats_.current_segment;
        return out;
    }

    out.segment_id = stats_.current_segment;
    auto &cursor = topics_[idx];
    if (!cursor.seeded)
    {
        cursor = {true, header.sequence, header.timestamp_us};
        if (header.timestamp_us > latest_device_us_)
        {
            latest_device_us_ = header.timestamp_us;
        }
        ++stats_.accepted_packets;
        out.accept = true;
        return out;
    }

    const std::uint16_t delta = static_cast<std::uint16_t>(header.sequence - cursor.last_sequence);
    if (delta == 0 || delta >= 0x8000u || header.timestamp_us < cursor.last_timestamp_us)
    {
        ++stats_.out_of_order_packets;
        return out;
    }

    const std::uint32_t dropped = static_cast<std::uint32_t>(delta - 1u);
    stats_.dropped_packets += dropped;
    ++stats_.accepted_packets;
    cursor.last_sequence = header.sequence;
    cursor.last_timestamp_us = header.timestamp_us;
    if (header.timestamp_us > latest_device_us_)
    {
        latest_device_us_ = header.timestamp_us;
    }

    out.accept = true;
    out.dropped_before = dropped;
    return out;
}

} // namespace robot
