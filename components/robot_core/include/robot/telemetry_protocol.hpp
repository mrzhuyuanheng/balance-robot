#pragma once

#include "robot/motors.hpp"
#include "robot/types.hpp"
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace robot
{

inline constexpr std::uint8_t kTelemetryProtocolVersion = 1;
inline constexpr std::size_t kTelemetryHeaderSize = 16;
inline constexpr std::size_t kTelemetryMaxPayloadSize = 128;
// Raw unencoded max: 16B header + 128B payload + 2B CRC16 = 146B (< 254B single COBS block).
// COBS adds exactly 1 overhead byte + 1 trailing 0x00 delimiter = 148B worst-case wire frame.
inline constexpr std::size_t kTelemetryMaxWireSize = 160;

enum class TelemetryTopic : std::uint8_t
{
    FastState = 0x01,
    SystemHealth = 0x02,
    CommandReply = 0x03,
    EventNotice = 0x04
};

// Explicit validity flags in PacketHeader::flags so unmeasured sensors (e.g.
// NullMotors current or unmeasured bus voltage) are never mistaken for 0.0 SI values.
namespace fast_flags
{
inline constexpr std::uint8_t kImuValid = 1u << 0;
inline constexpr std::uint8_t kAttitudeValid = 1u << 1;
inline constexpr std::uint8_t kBodyCalibrated = 1u << 2;
inline constexpr std::uint8_t kM0Valid = 1u << 3;
inline constexpr std::uint8_t kM1Valid = 1u << 4;
inline constexpr std::uint8_t kVehicleStateValid = 1u << 5;
inline constexpr std::uint8_t kControlEnabled = 1u << 6;
inline constexpr std::uint8_t kMotorCurrentValid = 1u << 7;
} // namespace fast_flags

namespace sys_flags
{
inline constexpr std::uint8_t kBusesInit = 1u << 0;
inline constexpr std::uint8_t kImuEndpointInit = 1u << 1;
inline constexpr std::uint8_t kM0EndpointInit = 1u << 2;
inline constexpr std::uint8_t kM1EndpointInit = 1u << 3;
inline constexpr std::uint8_t kImuChipInit = 1u << 4;
inline constexpr std::uint8_t kImuBiasCalibrated = 1u << 5;
inline constexpr std::uint8_t kMotorsReady = 1u << 6;
inline constexpr std::uint8_t kBusVoltageValid = 1u << 7;
} // namespace sys_flags

namespace reply_flags
{
inline constexpr std::uint8_t kFinalResult = 1u << 0;
inline constexpr std::uint8_t kApplied = 1u << 1;
inline constexpr std::uint8_t kReady = 1u << 2;
inline constexpr std::uint8_t kOutputEnabled = 1u << 3;
} // namespace reply_flags

struct TelemetryHeader
{
    std::uint8_t version = kTelemetryProtocolVersion;
    TelemetryTopic topic = TelemetryTopic::FastState;
    std::uint8_t flags = 0;
    std::uint8_t payload_length = 0;
    std::uint16_t boot_session = 0;
    std::uint16_t sequence = 0;
    TimeUs timestamp_us = 0;
};

// High-rate motion/sensor/control snapshot (68B payload -> 88B on wire incl. COBS+CRC16).
// At 50 Hz uses 4,400 B/s (~38.2% of 115200 8N1); at 100 Hz uses 8,800 B/s (~76.4%).
struct FastTelemetryFrame
{
    std::uint16_t boot_session = 1;
    std::uint16_t sequence = 0;
    TimeUs timestamp_us = 0;
    std::uint8_t flags = 0;
    std::uint16_t imu_age_us = 0;     // Preserves cross-channel capture skew vs timestamp_us.
    std::uint16_t encoder_age_us = 0; // timestamp_us - min(m0_us, m1_us), saturated to 65535.
    Vector3 acceleration_mps2;
    Vector3 gyro_radps;
    float roll_rad = 0;
    float pitch_rad = 0;
    float m0_angle_rad = 0;
    float m1_angle_rad = 0;
    float m0_speed_radps = 0;
    float m1_speed_radps = 0;
    float position_m = 0;
    float speed_mps = 0;
    float left_torque_nm = 0;  // Encoded as int16 in 0.1 mN*m units (+/-3.2767 N*m).
    float right_torque_nm = 0; // Encoded as int16 in 0.1 mN*m units.
    float left_iq_a = 0;       // Encoded as int16 in 1 mA units (+/-32.767 A).
    float right_iq_a = 0;      // Encoded as int16 in 1 mA units.
};

// Low-rate supervisor, sensor health and backpressure report (28B payload -> 48B on wire).
struct SystemTelemetryFrame
{
    std::uint16_t boot_session = 1;
    std::uint16_t sequence = 0;
    TimeUs timestamp_us = 0;
    std::uint8_t flags = 0;
    Mode mode = Mode::Boot;
    Fault fault = Fault::None;
    Source owner = Source::None;
    CalibrationState calibration = CalibrationState::Unavailable;
    std::uint8_t m0_magnet_status = 0;
    std::uint8_t m1_magnet_status = 0;
    std::uint16_t bus_voltage_mv = 0;
    float cmd_speed_mps = 0;      // Encoded as int16 mm/s.
    float cmd_yaw_rate_radps = 0; // Encoded as int16 mrad/s.
    float pitch_offset_rad = 0;   // Encoded as int16 0.1 mrad.
    std::uint16_t slow_dt_us = 0; // Latest outer control period in microseconds.
    std::uint32_t imu_failures = 0;
    std::uint16_t m0_failures = 0;
    std::uint16_t m1_failures = 0;
    std::uint32_t telemetry_dropped = 0;
};

// Binary-mode command acknowledgment / final result frame (22B payload -> 42B on wire).
struct ReplyTelemetryFrame
{
    std::uint16_t boot_session = 1;
    std::uint16_t sequence = 0;
    TimeUs timestamp_us = 0;
    bool is_final_result = true;
    Action action = Action::Status;
    Result result;
};

struct NoticeTelemetryFrame
{
    std::uint16_t boot_session = 1;
    std::uint16_t sequence = 0;
    TimeUs timestamp_us = 0;
    char text[kTelemetryMaxPayloadSize + 1] = {};
    std::uint8_t length = 0;
};

std::uint16_t crc16_ccitt(const std::uint8_t *data, std::size_t length);

// Returns exact wire byte count (including trailing 0x00 delimiter), or 0 on buffer overflow.
std::size_t encode_fast_telemetry(const FastTelemetryFrame &frame, std::uint8_t *wire,
                                  std::size_t capacity);
std::size_t encode_system_telemetry(const SystemTelemetryFrame &frame, std::uint8_t *wire,
                                    std::size_t capacity);
std::size_t encode_reply_telemetry(const ReplyTelemetryFrame &frame, std::uint8_t *wire,
                                   std::size_t capacity);
std::size_t encode_notice_telemetry(std::uint16_t boot_session, std::uint16_t sequence,
                                    TimeUs timestamp_us, std::string_view text, std::uint8_t *wire,
                                    std::size_t capacity);

enum class DecodeEvent
{
    None,
    FastState,
    SystemHealth,
    CommandReply,
    EventNotice,
    FramingError,
    CrcError,
    UnsupportedVersion,
    UnknownTopic
};

struct DecodedPacket
{
    DecodeEvent event = DecodeEvent::None;
    TelemetryHeader header;
    FastTelemetryFrame fast;
    SystemTelemetryFrame system;
    ReplyTelemetryFrame reply;
    NoticeTelemetryFrame notice;
};

struct DecoderStats
{
    std::uint32_t packets_ok = 0;
    std::uint32_t framing_errors = 0;
    std::uint32_t crc_errors = 0;
    std::uint32_t unsupported_versions = 0;
    std::uint32_t unknown_topics = 0;
};

// Streaming byte-by-byte COBS + CRC16 decoder. Safe against arbitrary fragmentation,
// coalesced bursts, bit flips, oversized garbage and transport discontinuities.
class TelemetryDecoder
{
public:
    DecodedPacket feed(std::uint8_t byte);
    void reset();

    const DecoderStats &stats() const
    {
        return stats_;
    }

private:
    std::uint8_t buffer_[kTelemetryMaxWireSize] = {};
    std::size_t size_ = 0;
    bool overflow_ = false;
    DecoderStats stats_;
};

struct LinkCheck
{
    bool accept = false;
    bool session_reset = false;
    std::uint32_t dropped_before = 0;
    std::uint32_t segment_id = 0;
};

struct LinkStats
{
    std::uint32_t accepted_packets = 0;
    std::uint32_t dropped_packets = 0;
    std::uint32_t out_of_order_packets = 0;
    std::uint32_t session_resets = 0;
    std::uint32_t current_segment = 0;
};

// Tracks device boot session, per-topic wrapping uint16 sequence numbers, and monotonic
// timestamps so PC tools detect dropped packets, reject out-of-order/duplicate frames,
// and split timeline segments cleanly across MCU reboots without cross-reboot interpolation.
class TelemetryLinkTracker
{
public:
    void reset();
    LinkCheck observe(const TelemetryHeader &header);

    const LinkStats &stats() const
    {
        return stats_;
    }

private:
    struct TopicCursor
    {
        bool seeded = false;
        std::uint16_t last_sequence = 0;
        TimeUs last_timestamp_us = 0;
    };

    bool has_session_ = false;
    std::uint16_t boot_session_ = 0;
    TimeUs latest_device_us_ = 0;
    TopicCursor topics_[4];
    LinkStats stats_;
};

} // namespace robot
