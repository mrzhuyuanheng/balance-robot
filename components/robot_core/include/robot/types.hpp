#pragma once

#include <cstdint>

namespace robot
{

// All clocks use local monotonic microseconds, never phone wall-clock time.
using TimeUs = std::uint64_t;

enum class Source
{
    None,
    Serial,
    Gamepad,
    PhoneBluetooth,
    Wifi
};
enum class Mode
{
    Boot,
    Standby,
    Calibrating,
    Balancing,
    Fault
};
enum class Fault
{
    None,
    Emergency,
    InvalidState,
    InvalidControl,
    Timing,
    Tilt,
    Calibration
};
enum class Action
{
    Help,
    Status,
    Acquire,
    Release,
    Drive,
    Stop,
    SetParam,
    SetTelemetry,
    Calibrate,
    Arm,
    Disarm,
    Emergency,
    Reset
};

enum class TelemetryMode
{
    Off,
    Text,
    Binary
};

enum class TuningParam
{
    None,
    PitchOffsetRad,
    MaxTiltRad,
    WheelTorqueLimitNm,
    PitchKp,
    PitchKd,
    SpeedKp,
    SpeedKi,
    YawKp,
    MaxPitchRad,
    MaxIntegralPitchRad,
    LqrK0,
    LqrK1,
    LqrK2,
    LqrK3
};
enum class ResultCode
{
    Applied,
    Rejected
};
enum class Reason
{
    Ok,
    InvalidArgument,
    Busy,
    NotOwner,
    Stale,
    NotReady,
    Faulted,
    InvalidMode
};

struct Vector3
{
    float x = 0;
    float y = 0;
    float z = 0;
};

struct ImuSample
{
    Vector3 acceleration_mps2;
    Vector3 gyro_radps;
    TimeUs captured_us = 0;
    bool valid = false;
};

struct EncoderSample
{
    float angle_rad = 0; // Native single-turn angle [0,2pi), not wheel odometry.
    std::uint8_t magnet_status = 0;
    TimeUs captured_us = 0;
    bool valid = false;
};

struct WheelFeedback
{
    float left_angle_rad = 0;
    float right_angle_rad = 0;
    float left_speed_radps = 0;
    float right_speed_radps = 0;
    float left_iq_a = 0;
    float right_iq_a = 0;
    TimeUs captured_us = 0;
    bool valid = false;
};

struct RobotState
{
    float position_m = 0;
    float speed_mps = 0;
    float pitch_rad = 0;
    float pitch_rate_radps = 0;
    float yaw_rate_radps = 0;
    TimeUs captured_us = 0;
    bool valid = false;
};

struct MotionReference
{
    float speed_mps = 0;
    float yaw_rate_radps = 0;
};

struct CommandContext
{
    Source source = Source::None;
    std::uint32_t session = 0;
    std::uint32_t sequence = 0;
    std::uint32_t request_id = 0;
    TimeUs received_us = 0;
};

struct Request
{
    Action action = Action::Status;
    CommandContext context;
    MotionReference reference;
    TuningParam param = TuningParam::None;
    float param_value = 0;
    TelemetryMode telemetry_mode = TelemetryMode::Text;
};

struct ControlOutput
{
    float common_nm = 0;
    float differential_nm = 0;
    bool valid = false;
};

struct MotorCommand
{
    float left_nm = 0;
    float right_nm = 0;
    bool enabled = false;
};

struct Snapshot
{
    Mode mode = Mode::Boot;
    Fault fault = Fault::None;
    Source owner = Source::None;
    std::uint32_t owner_session = 0;
    MotionReference reference;
    RobotState state;
    MotorCommand motors;
    float pitch_offset_rad = 0;
    TelemetryMode telemetry_mode = TelemetryMode::Text;
    bool ready = false;
    TimeUs updated_us = 0;
};

struct Result
{
    std::uint32_t request_id = 0;
    ResultCode code = ResultCode::Rejected;
    Reason reason = Reason::InvalidArgument;
    Snapshot snapshot;
};

} // namespace robot
