#include "robot/telemetry_protocol.hpp"
#include "sitl_harness.hpp"
#include "test_support.hpp"

#include <cmath>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace
{

// Helper to craft a raw COBS+CRC16 wire frame with arbitrary header/payload for negative tests.
std::vector<std::uint8_t> craft_raw_wire_frame(std::uint8_t version, std::uint8_t topic,
                                               std::uint8_t flags, std::uint16_t boot_session,
                                               std::uint16_t sequence, robot::TimeUs timestamp_us,
                                               const std::vector<std::uint8_t> &payload)
{
    std::vector<std::uint8_t> raw;
    raw.reserve(robot::kTelemetryHeaderSize + payload.size() + 2);
    raw.push_back(version);
    raw.push_back(topic);
    raw.push_back(flags);
    raw.push_back(static_cast<std::uint8_t>(payload.size()));
    raw.push_back(static_cast<std::uint8_t>(boot_session & 0xFFu));
    raw.push_back(static_cast<std::uint8_t>((boot_session >> 8u) & 0xFFu));
    raw.push_back(static_cast<std::uint8_t>(sequence & 0xFFu));
    raw.push_back(static_cast<std::uint8_t>((sequence >> 8u) & 0xFFu));
    for (unsigned shift = 0; shift < 64; shift += 8)
    {
        raw.push_back(static_cast<std::uint8_t>((timestamp_us >> shift) & 0xFFu));
    }
    raw.insert(raw.end(), payload.begin(), payload.end());
    const std::uint16_t crc = robot::crc16_ccitt(raw.data(), raw.size());
    raw.push_back(static_cast<std::uint8_t>(crc & 0xFFu));
    raw.push_back(static_cast<std::uint8_t>((crc >> 8u) & 0xFFu));

    // Minimal COBS encoder (< 254 bytes).
    std::vector<std::uint8_t> wire;
    wire.reserve(raw.size() + 2);
    wire.push_back(0);
    std::size_t code_idx = 0;
    std::uint8_t code = 1;
    for (std::uint8_t byte : raw)
    {
        if (byte == 0)
        {
            wire[code_idx] = code;
            code_idx = wire.size();
            wire.push_back(0);
            code = 1;
        }
        else
        {
            wire.push_back(byte);
            ++code;
        }
    }
    wire[code_idx] = code;
    wire.push_back(0x00);
    return wire;
}

robot::FastTelemetryFrame sample_fast_frame(std::uint16_t seq = 42, robot::TimeUs ts = 123456789ULL)
{
    robot::FastTelemetryFrame f;
    f.boot_session = 0x5A3Cu;
    f.sequence = seq;
    f.timestamp_us = ts;
    f.flags = robot::fast_flags::kImuValid | robot::fast_flags::kAttitudeValid |
              robot::fast_flags::kBodyCalibrated | robot::fast_flags::kM0Valid |
              robot::fast_flags::kM1Valid | robot::fast_flags::kVehicleStateValid |
              robot::fast_flags::kControlEnabled | robot::fast_flags::kMotorCurrentValid;
    f.imu_age_us = 350;
    f.encoder_age_us = 120;
    f.acceleration_mps2 = {0.42f, -0.18f, 9.79f};
    f.gyro_radps = {-0.03f, 0.51f, 0.12f};
    f.roll_rad = 0.015f;
    f.pitch_rad = -0.062f;
    f.m0_angle_rad = 1.234f;
    f.m1_angle_rad = 5.678f;
    f.m0_speed_radps = -8.25f;
    f.m1_speed_radps = 8.40f;
    f.position_m = 0.184f;
    f.speed_mps = 0.275f;
    f.left_torque_nm = -0.0845f;
    f.right_torque_nm = 0.0912f;
    f.left_iq_a = -1.425f;
    f.right_iq_a = 1.538f;
    return f;
}

robot::SystemTelemetryFrame sample_system_frame(std::uint16_t seq = 7,
                                                robot::TimeUs ts = 123500000ULL)
{
    robot::SystemTelemetryFrame s;
    s.boot_session = 0x5A3Cu;
    s.sequence = seq;
    s.timestamp_us = ts;
    s.flags = robot::sys_flags::kBusesInit | robot::sys_flags::kImuEndpointInit |
              robot::sys_flags::kM0EndpointInit | robot::sys_flags::kM1EndpointInit |
              robot::sys_flags::kImuChipInit | robot::sys_flags::kImuBiasCalibrated |
              robot::sys_flags::kMotorsReady; // kBusVoltageValid intentionally left 0!
    s.mode = robot::Mode::Balancing;
    s.fault = robot::Fault::None;
    s.owner = robot::Source::Serial;
    s.calibration = robot::CalibrationState::Ready;
    s.m0_magnet_status = 0x20;
    s.m1_magnet_status = 0x28;
    s.bus_voltage_mv = 0;
    s.cmd_speed_mps = 0.25f;
    s.cmd_yaw_rate_radps = -0.45f;
    s.pitch_offset_rad = -0.0125f;
    s.slow_dt_us = 5004;
    s.imu_failures = 3;
    s.m0_failures = 1;
    s.m1_failures = 2;
    s.telemetry_dropped = 19;
    return s;
}

void test_wire_budget_and_roundtrip()
{
    // Standard CRC-16/CCITT-FALSE vector: "123456789" -> 0x29B1.
    const auto *check_str = reinterpret_cast<const std::uint8_t *>("123456789");
    CHECK(robot::crc16_ccitt(check_str, 9) == 0x29B1u);

    std::uint8_t wire[robot::kTelemetryMaxWireSize] = {};

    // 1. FastTelemetryFrame: exact 88B on wire -> 4,400 B/s at 50 Hz (38.2% of 115200 8N1).
    const auto fast_in = sample_fast_frame();
    CHECK(robot::encode_fast_telemetry(fast_in, wire, 87) == 0);
    const std::size_t fast_len = robot::encode_fast_telemetry(fast_in, wire, sizeof(wire));
    CHECK(fast_len == 88);
    for (std::size_t i = 0; i + 1 < fast_len; ++i)
    {
        CHECK(wire[i] != 0x00);
    }
    CHECK(wire[fast_len - 1] == 0x00);

    // Even an all-zero FastTelemetryFrame (many embedded 0x00 bytes) encodes to exact 88B.
    std::uint8_t zero_wire[robot::kTelemetryMaxWireSize] = {};
    const std::size_t zero_len =
        robot::encode_fast_telemetry(robot::FastTelemetryFrame{}, zero_wire, sizeof(zero_wire));
    CHECK(zero_len == 88);
    for (std::size_t i = 0; i + 1 < zero_len; ++i)
    {
        CHECK(zero_wire[i] != 0x00);
    }
    CHECK(zero_wire[zero_len - 1] == 0x00);

    robot::TelemetryDecoder decoder;
    robot::DecodedPacket pkt;
    for (std::size_t i = 0; i < fast_len; ++i)
    {
        pkt = decoder.feed(wire[i]);
        if (i + 1 < fast_len)
        {
            CHECK(pkt.event == robot::DecodeEvent::None);
        }
    }
    CHECK(pkt.event == robot::DecodeEvent::FastState);
    CHECK(pkt.header.version == robot::kTelemetryProtocolVersion);
    CHECK(pkt.header.topic == robot::TelemetryTopic::FastState);
    CHECK(pkt.fast.boot_session == fast_in.boot_session);
    CHECK(pkt.fast.sequence == fast_in.sequence);
    CHECK(pkt.fast.timestamp_us == fast_in.timestamp_us);
    CHECK(pkt.fast.flags == fast_in.flags);
    CHECK(pkt.fast.imu_age_us == fast_in.imu_age_us);
    CHECK(pkt.fast.encoder_age_us == fast_in.encoder_age_us);
    CHECK(near(pkt.fast.acceleration_mps2.x, fast_in.acceleration_mps2.x));
    CHECK(near(pkt.fast.acceleration_mps2.y, fast_in.acceleration_mps2.y));
    CHECK(near(pkt.fast.acceleration_mps2.z, fast_in.acceleration_mps2.z));
    CHECK(near(pkt.fast.gyro_radps.x, fast_in.gyro_radps.x));
    CHECK(near(pkt.fast.gyro_radps.y, fast_in.gyro_radps.y));
    CHECK(near(pkt.fast.gyro_radps.z, fast_in.gyro_radps.z));
    CHECK(near(pkt.fast.roll_rad, fast_in.roll_rad));
    CHECK(near(pkt.fast.pitch_rad, fast_in.pitch_rad));
    CHECK(near(pkt.fast.m0_angle_rad, fast_in.m0_angle_rad));
    CHECK(near(pkt.fast.m1_angle_rad, fast_in.m1_angle_rad));
    CHECK(near(pkt.fast.m0_speed_radps, fast_in.m0_speed_radps));
    CHECK(near(pkt.fast.m1_speed_radps, fast_in.m1_speed_radps));
    CHECK(near(pkt.fast.position_m, fast_in.position_m));
    CHECK(near(pkt.fast.speed_mps, fast_in.speed_mps));
    CHECK(std::fabs(pkt.fast.left_torque_nm - fast_in.left_torque_nm) <= 0.00011f);
    CHECK(std::fabs(pkt.fast.right_torque_nm - fast_in.right_torque_nm) <= 0.00011f);
    CHECK(std::fabs(pkt.fast.left_iq_a - fast_in.left_iq_a) <= 0.0011f);
    CHECK(std::fabs(pkt.fast.right_iq_a - fast_in.right_iq_a) <= 0.0011f);

    // 2. SystemTelemetryFrame: exact 48B on wire -> 240 B/s at 5 Hz.
    // Combined 50 Hz Fast + 5 Hz System = 4,640 B/s = 40.28% of 11,520 B/s (115200 8N1).
    const auto sys_in = sample_system_frame();
    CHECK(robot::encode_system_telemetry(sys_in, wire, 47) == 0);
    const std::size_t sys_len = robot::encode_system_telemetry(sys_in, wire, sizeof(wire));
    CHECK(sys_len == 48);
    const std::size_t bytes_per_sec = fast_len * 50 + sys_len * 5;
    CHECK(bytes_per_sec == 4640);
    CHECK(bytes_per_sec < 11520 / 2);

    for (std::size_t i = 0; i < sys_len; ++i)
    {
        pkt = decoder.feed(wire[i]);
    }
    CHECK(pkt.event == robot::DecodeEvent::SystemHealth);
    CHECK(pkt.system.boot_session == sys_in.boot_session);
    CHECK(pkt.system.sequence == sys_in.sequence);
    CHECK(pkt.system.timestamp_us == sys_in.timestamp_us);
    CHECK(pkt.system.flags == sys_in.flags);
    CHECK((pkt.system.flags & robot::sys_flags::kBusVoltageValid) == 0);
    CHECK(pkt.system.mode == sys_in.mode);
    CHECK(pkt.system.fault == sys_in.fault);
    CHECK(pkt.system.owner == sys_in.owner);
    CHECK(pkt.system.calibration == sys_in.calibration);
    CHECK(pkt.system.m0_magnet_status == sys_in.m0_magnet_status);
    CHECK(pkt.system.m1_magnet_status == sys_in.m1_magnet_status);
    CHECK(std::fabs(pkt.system.cmd_speed_mps - sys_in.cmd_speed_mps) <= 0.0011f);
    CHECK(std::fabs(pkt.system.cmd_yaw_rate_radps - sys_in.cmd_yaw_rate_radps) <= 0.0011f);
    CHECK(std::fabs(pkt.system.pitch_offset_rad - sys_in.pitch_offset_rad) <= 0.00011f);
    CHECK(pkt.system.slow_dt_us == sys_in.slow_dt_us);
    CHECK(pkt.system.imu_failures == sys_in.imu_failures);
    CHECK(pkt.system.m0_failures == sys_in.m0_failures);
    CHECK(pkt.system.m1_failures == sys_in.m1_failures);
    CHECK(pkt.system.telemetry_dropped == sys_in.telemetry_dropped);

    // 3. ReplyTelemetryFrame: exact 42B on wire.
    robot::ReplyTelemetryFrame reply_in;
    reply_in.boot_session = 0x5A3Cu;
    reply_in.sequence = 11;
    reply_in.timestamp_us = 222333444ULL;
    reply_in.is_final_result = true;
    reply_in.action = robot::Action::Drive;
    reply_in.result.request_id = 99;
    reply_in.result.code = robot::ResultCode::Applied;
    reply_in.result.reason = robot::Reason::Ok;
    reply_in.result.snapshot.mode = robot::Mode::Balancing;
    reply_in.result.snapshot.fault = robot::Fault::None;
    reply_in.result.snapshot.owner = robot::Source::Serial;
    reply_in.result.snapshot.owner_session = 7;
    reply_in.result.snapshot.telemetry_mode = robot::TelemetryMode::Binary;
    reply_in.result.snapshot.ready = true;
    reply_in.result.snapshot.motors.enabled = true;
    reply_in.result.snapshot.reference = {0.32f, -0.15f};

    CHECK(robot::encode_reply_telemetry(reply_in, wire, 41) == 0);
    const std::size_t reply_len = robot::encode_reply_telemetry(reply_in, wire, sizeof(wire));
    CHECK(reply_len == 42);
    for (std::size_t i = 0; i < reply_len; ++i)
    {
        pkt = decoder.feed(wire[i]);
    }
    CHECK(pkt.event == robot::DecodeEvent::CommandReply);
    CHECK(pkt.reply.is_final_result);
    CHECK(pkt.reply.action == robot::Action::Drive);
    CHECK(pkt.reply.result.request_id == 99);
    CHECK(pkt.reply.result.code == robot::ResultCode::Applied);
    CHECK(pkt.reply.result.reason == robot::Reason::Ok);
    CHECK(pkt.reply.result.snapshot.mode == robot::Mode::Balancing);
    CHECK(pkt.reply.result.snapshot.owner == robot::Source::Serial);
    CHECK(pkt.reply.result.snapshot.owner_session == 7);
    CHECK(pkt.reply.result.snapshot.telemetry_mode == robot::TelemetryMode::Binary);
    CHECK(pkt.reply.result.snapshot.ready);
    CHECK(pkt.reply.result.snapshot.motors.enabled);
    CHECK(std::fabs(pkt.reply.result.snapshot.reference.speed_mps - 0.32f) <= 0.0011f);
    CHECK(std::fabs(pkt.reply.result.snapshot.reference.yaw_rate_radps - (-0.15f)) <= 0.0011f);

    // 4. NoticeTelemetryFrame: variable length up to 128B.
    const std::string_view msg = "notice line_overflow";
    const std::size_t notice_len =
        robot::encode_notice_telemetry(0x5A3Cu, 3, 987654ULL, msg, wire, sizeof(wire));
    CHECK(notice_len == 16 + msg.size() + 2 + 2);
    for (std::size_t i = 0; i < notice_len; ++i)
    {
        pkt = decoder.feed(wire[i]);
    }
    CHECK(pkt.event == robot::DecodeEvent::EventNotice);
    CHECK(pkt.notice.length == msg.size());
    CHECK(std::string_view(pkt.notice.text, pkt.notice.length) == msg);

    const std::string too_long(robot::kTelemetryMaxPayloadSize + 1, 'x');
    CHECK(robot::encode_notice_telemetry(1, 1, 100, too_long, wire, sizeof(wire)) == 0);
}

void test_fragmentation_and_coalescing()
{
    std::vector<std::uint8_t> stream;
    std::uint8_t buf[robot::kTelemetryMaxWireSize] = {};

    std::size_t n = robot::encode_fast_telemetry(sample_fast_frame(1, 10000), buf, sizeof(buf));
    CHECK(n == 88);
    stream.insert(stream.end(), buf, buf + n);

    n = robot::encode_system_telemetry(sample_system_frame(1, 10000), buf, sizeof(buf));
    CHECK(n == 48);
    stream.insert(stream.end(), buf, buf + n);

    robot::ReplyTelemetryFrame rep;
    rep.boot_session = 0x5A3Cu;
    rep.sequence = 1;
    rep.timestamp_us = 12000;
    rep.is_final_result = false;
    rep.action = robot::Action::Acquire;
    rep.result.request_id = 5;
    rep.result.code = robot::ResultCode::Applied;
    rep.result.reason = robot::Reason::Ok;
    n = robot::encode_reply_telemetry(rep, buf, sizeof(buf));
    CHECK(n == 42);
    stream.insert(stream.end(), buf, buf + n);

    n = robot::encode_notice_telemetry(0x5A3Cu, 1, 15000, "notice rx_ready", buf, sizeof(buf));
    CHECK(n > 0);
    stream.insert(stream.end(), buf, buf + n);

    // Feed 1 byte at a time vs 7-byte arbitrary chunks and compare decoded sequence.
    robot::TelemetryDecoder single_byte_decoder;
    robot::TelemetryDecoder chunked_decoder;
    std::vector<robot::DecodeEvent> events_a;
    std::vector<robot::DecodeEvent> events_b;

    for (std::uint8_t b : stream)
    {
        const auto pkt = single_byte_decoder.feed(b);
        if (pkt.event != robot::DecodeEvent::None)
        {
            events_a.push_back(pkt.event);
        }
    }

    for (std::size_t offset = 0; offset < stream.size(); offset += 7)
    {
        const std::size_t end = (offset + 7 < stream.size()) ? (offset + 7) : stream.size();
        for (std::size_t i = offset; i < end; ++i)
        {
            const auto pkt = chunked_decoder.feed(stream[i]);
            if (pkt.event != robot::DecodeEvent::None)
            {
                events_b.push_back(pkt.event);
            }
        }
    }

    CHECK(events_a.size() == 4);
    CHECK(events_a == events_b);
    CHECK(events_a[0] == robot::DecodeEvent::FastState);
    CHECK(events_a[1] == robot::DecodeEvent::SystemHealth);
    CHECK(events_a[2] == robot::DecodeEvent::CommandReply);
    CHECK(events_a[3] == robot::DecodeEvent::EventNotice);
    CHECK(single_byte_decoder.stats().packets_ok == 4);
    CHECK(single_byte_decoder.stats().crc_errors == 0);
    CHECK(single_byte_decoder.stats().framing_errors == 0);
}

void test_corruption_and_resync()
{
    robot::TelemetryDecoder decoder;
    std::uint8_t fast_wire[robot::kTelemetryMaxWireSize] = {};
    std::uint8_t sys_wire[robot::kTelemetryMaxWireSize] = {};
    const std::size_t fast_len =
        robot::encode_fast_telemetry(sample_fast_frame(10, 50000), fast_wire, sizeof(fast_wire));
    const std::size_t sys_len =
        robot::encode_system_telemetry(sample_system_frame(2, 55000), sys_wire, sizeof(sys_wire));
    CHECK(fast_len == 88);
    CHECK(sys_len == 48);

    // Leading idle 0x00 delimiters should be ignored silently.
    CHECK(decoder.feed(0x00).event == robot::DecodeEvent::None);
    CHECK(decoder.feed(0x00).event == robot::DecodeEvent::None);
    CHECK(decoder.stats().framing_errors == 0);

    // 1. Bit flip inside payload -> CrcError, then immediate recovery on next valid frame.
    std::vector<std::uint8_t> corrupted(fast_wire, fast_wire + fast_len);
    corrupted[25] ^= 0x04u;
    if (corrupted[25] == 0x00)
    {
        corrupted[25] = 0x01u;
    }
    robot::DecodedPacket pkt;
    for (std::uint8_t b : corrupted)
    {
        pkt = decoder.feed(b);
    }
    CHECK(pkt.event == robot::DecodeEvent::CrcError);
    CHECK(decoder.stats().crc_errors == 1);

    for (std::size_t i = 0; i < sys_len; ++i)
    {
        pkt = decoder.feed(sys_wire[i]);
    }
    CHECK(pkt.event == robot::DecodeEvent::SystemHealth);
    CHECK(decoder.stats().packets_ok == 1);

    // 2. Invalid COBS jump past delimiter -> FramingError.
    const std::uint8_t bad_cobs[] = {0x10, 0x11, 0x22, 0x00};
    for (std::uint8_t b : bad_cobs)
    {
        pkt = decoder.feed(b);
    }
    CHECK(pkt.event == robot::DecodeEvent::FramingError);
    CHECK(decoder.stats().framing_errors == 1);

    // 3. Truncated valid COBS (< header + CRC16) -> FramingError.
    const std::uint8_t truncated[] = {0x04, 0x01, 0x01, 0x01, 0x00};
    for (std::uint8_t b : truncated)
    {
        pkt = decoder.feed(b);
    }
    CHECK(pkt.event == robot::DecodeEvent::FramingError);
    CHECK(decoder.stats().framing_errors == 2);

    // 4. Oversized garbage (> kTelemetryMaxWireSize) -> FramingError without memory corruption,
    // followed immediately by clean resynchronization.
    for (std::size_t i = 0; i < robot::kTelemetryMaxWireSize + 50; ++i)
    {
        CHECK(decoder.feed(0x55).event == robot::DecodeEvent::None);
    }
    pkt = decoder.feed(0x00);
    CHECK(pkt.event == robot::DecodeEvent::FramingError);
    CHECK(decoder.stats().framing_errors == 3);

    for (std::size_t i = 0; i < fast_len; ++i)
    {
        pkt = decoder.feed(fast_wire[i]);
    }
    CHECK(pkt.event == robot::DecodeEvent::FastState);
    CHECK(decoder.stats().packets_ok == 2);

    // 5. Unsupported protocol version -> UnsupportedVersion.
    const auto bad_ver =
        craft_raw_wire_frame(99, 0x01, 0, 1, 1, 1000, std::vector<std::uint8_t>(68, 0));
    for (std::uint8_t b : bad_ver)
    {
        pkt = decoder.feed(b);
    }
    CHECK(pkt.event == robot::DecodeEvent::UnsupportedVersion);
    CHECK(decoder.stats().unsupported_versions == 1);

    // 6. Unknown topic -> UnknownTopic.
    const auto bad_topic =
        craft_raw_wire_frame(robot::kTelemetryProtocolVersion, 0x7F, 0, 1, 1, 1000, {1, 2, 3, 4});
    for (std::uint8_t b : bad_topic)
    {
        pkt = decoder.feed(b);
    }
    CHECK(pkt.event == robot::DecodeEvent::UnknownTopic);
    CHECK(decoder.stats().unknown_topics == 1);

    // 7. Known topic with wrong payload length -> FramingError.
    const auto wrong_len =
        craft_raw_wire_frame(robot::kTelemetryProtocolVersion, 0x01, 0, 1, 1, 1000, {1, 2, 3});
    for (std::uint8_t b : wrong_len)
    {
        pkt = decoder.feed(b);
    }
    CHECK(pkt.event == robot::DecodeEvent::FramingError);

    // 8. Transport disconnect mid-frame -> reset() discards partial bytes cleanly.
    for (std::size_t i = 0; i < 20; ++i)
    {
        CHECK(decoder.feed(fast_wire[i]).event == robot::DecodeEvent::None);
    }
    decoder.reset();
    for (std::size_t i = 0; i < sys_len; ++i)
    {
        pkt = decoder.feed(sys_wire[i]);
    }
    CHECK(pkt.event == robot::DecodeEvent::SystemHealth);
}

void test_link_drop_reorder_reboot()
{
    robot::TelemetryLinkTracker tracker;

    auto make_hdr =
        [](robot::TelemetryTopic topic, std::uint16_t boot, std::uint16_t seq, robot::TimeUs ts)
    {
        robot::TelemetryHeader h;
        h.version = robot::kTelemetryProtocolVersion;
        h.topic = topic;
        h.boot_session = boot;
        h.sequence = seq;
        h.timestamp_us = ts;
        return h;
    };

    // Initial packet seeds session 0x1111 on segment 0.
    auto chk = tracker.observe(make_hdr(robot::TelemetryTopic::FastState, 0x1111, 0, 20000));
    CHECK(chk.accept);
    CHECK(!chk.session_reset);
    CHECK(chk.dropped_before == 0);
    CHECK(chk.segment_id == 0);

    // Sequential packet on FastState.
    chk = tracker.observe(make_hdr(robot::TelemetryTopic::FastState, 0x1111, 1, 40000));
    CHECK(chk.accept);
    CHECK(chk.dropped_before == 0);

    // Gap: seq 1 -> seq 4 means packets 2 and 3 were dropped.
    chk = tracker.observe(make_hdr(robot::TelemetryTopic::FastState, 0x1111, 4, 100000));
    CHECK(chk.accept);
    CHECK(chk.dropped_before == 2);
    CHECK(tracker.stats().dropped_packets == 2);

    // Independent sequence counter on SystemHealth starts at 0 without false drops.
    chk = tracker.observe(make_hdr(robot::TelemetryTopic::SystemHealth, 0x1111, 0, 100000));
    CHECK(chk.accept);
    CHECK(chk.dropped_before == 0);

    // Duplicate (seq=4) and out-of-order (seq=3) on FastState must be rejected.
    chk = tracker.observe(make_hdr(robot::TelemetryTopic::FastState, 0x1111, 4, 100000));
    CHECK(!chk.accept);
    chk = tracker.observe(make_hdr(robot::TelemetryTopic::FastState, 0x1111, 3, 80000));
    CHECK(!chk.accept);
    CHECK(tracker.stats().out_of_order_packets == 2);

    // uint16 sequence wraparound on SystemHealth: 0 -> 65535 would be backwards, so step via 30000,
    // 60000, 65535, 0, 2.
    CHECK(tracker.observe(make_hdr(robot::TelemetryTopic::SystemHealth, 0x1111, 30000, 200000))
              .accept);
    CHECK(tracker.observe(make_hdr(robot::TelemetryTopic::SystemHealth, 0x1111, 60000, 300000))
              .accept);
    CHECK(tracker.observe(make_hdr(robot::TelemetryTopic::SystemHealth, 0x1111, 65535, 400000))
              .accept);
    chk = tracker.observe(make_hdr(robot::TelemetryTopic::SystemHealth, 0x1111, 0, 600000));
    CHECK(chk.accept);
    CHECK(chk.dropped_before == 0);
    chk = tracker.observe(make_hdr(robot::TelemetryTopic::SystemHealth, 0x1111, 2, 1000000));
    CHECK(chk.accept);
    CHECK(chk.dropped_before == 1);

    // MCU reboot with a new boot_session opens segment 1 and resets topic cursors.
    chk = tracker.observe(make_hdr(robot::TelemetryTopic::FastState, 0x2222, 0, 15000));
    CHECK(chk.accept);
    CHECK(chk.session_reset);
    CHECK(chk.segment_id == 1);
    CHECK(chk.dropped_before == 0);
    CHECK(tracker.stats().session_resets == 1);

    // Advance clock to 2.0 s, then simulate reboot with same boot_session id but monotonic clock
    // rolling back near 0 -> must also trigger session_reset to segment 2.
    CHECK(tracker.observe(make_hdr(robot::TelemetryTopic::FastState, 0x2222, 1, 2000000)).accept);
    chk = tracker.observe(make_hdr(robot::TelemetryTopic::FastState, 0x2222, 0, 10000));
    CHECK(chk.accept);
    CHECK(chk.session_reset);
    CHECK(chk.segment_id == 2);
    CHECK(tracker.stats().session_resets == 2);
}

void test_sitl_binary_stream()
{
    robot::sim::SitlHarness sim(robot::sim::StrategyKind::Lqr);

    // Hold against kickstand at +6 deg during stationary IMU & motor calibration.
    sim.plant().reset(0.10472, true);
    CHECK(sim.send_command("calibrate").code == robot::ResultCode::Applied);
    sim.advance_ms(850, 0.0, false);
    CHECK(sim.imu_calibrated());

    const auto k = robot::sim::design_discrete_lqr(sim.plant().params(), 0.005f);
    CHECK(sim.send_command("set torque_limit 0.12").code == robot::ResultCode::Applied);
    CHECK(sim.send_command("set max_tilt 0.65").code == robot::ResultCode::Applied);
    CHECK(sim.send_command("set yaw_kp 0.025").code == robot::ResultCode::Applied);
    for (unsigned i = 0; i < 4; ++i)
    {
        char cmd[64];
        std::snprintf(cmd, sizeof(cmd), "set lqr_k%u %.6f", i, static_cast<double>(k[i]));
        CHECK(sim.send_command(cmd).code == robot::ResultCode::Applied);
    }

    // Switch live runtime output to binary mode via serial command before arming!
    CHECK(sim.binary_wire().empty());
    const auto tel_on = sim.send_command("telemetry binary");
    CHECK(tel_on.code == robot::ResultCode::Applied);
    CHECK(tel_on.snapshot.telemetry_mode == robot::TelemetryMode::Binary);

    sim.plant().release_hold();
    const auto arm = sim.send_command("arm");
    CHECK(arm.code == robot::ResultCode::Applied);
    const auto acq = sim.send_command("acquire");
    CHECK(acq.code == robot::ResultCode::Applied);
    sim.advance_ms(1000, 0.0, true);
    CHECK(sim.frames().size() == 200);

    // 1.0 s wire output: 3 commands * 2 replies (accepted + final = 6 * 42B) + 50 * 88B + 5 * 48B
    // = 4,892 bytes (< 42.5% of 115200 8N1 capacity).
    const auto &wire_stream = sim.binary_wire();
    CHECK(wire_stream.size() == 50 * 88 + 5 * 48 + 6 * 42);
    CHECK(wire_stream.size() < 11520 / 2);

    // Decode & track link integrity on the receiver side.
    robot::TelemetryDecoder decoder;
    robot::TelemetryLinkTracker link;
    unsigned rx_fast = 0;
    unsigned rx_sys = 0;
    unsigned rx_reply = 0;
    float final_pitch_rad = 1.0f;

    for (std::uint8_t byte : wire_stream)
    {
        const auto pkt = decoder.feed(byte);
        if (pkt.event == robot::DecodeEvent::None)
        {
            continue;
        }
        CHECK(pkt.event == robot::DecodeEvent::FastState ||
              pkt.event == robot::DecodeEvent::SystemHealth ||
              pkt.event == robot::DecodeEvent::CommandReply);
        const auto chk = link.observe(pkt.header);
        CHECK(chk.accept);
        CHECK(!chk.session_reset);
        CHECK(chk.dropped_before == 0);
        if (pkt.event == robot::DecodeEvent::FastState)
        {
            ++rx_fast;
            CHECK((pkt.fast.flags & robot::fast_flags::kBodyCalibrated) != 0);
            CHECK((pkt.fast.flags & robot::fast_flags::kVehicleStateValid) != 0);
            CHECK((pkt.fast.flags & robot::fast_flags::kControlEnabled) != 0);
            final_pitch_rad = pkt.fast.pitch_rad;
        }
        else if (pkt.event == robot::DecodeEvent::SystemHealth)
        {
            ++rx_sys;
            CHECK(pkt.system.mode == robot::Mode::Balancing);
            CHECK((pkt.system.flags & robot::sys_flags::kBusVoltageValid) == 0);
        }
        else if (pkt.event == robot::DecodeEvent::CommandReply)
        {
            ++rx_reply;
        }
    }

    CHECK(rx_fast == 50);
    CHECK(rx_sys == 5);
    CHECK(rx_reply == 6);
    CHECK(decoder.stats().crc_errors == 0);
    CHECK(decoder.stats().framing_errors == 0);
    CHECK(link.stats().dropped_packets == 0);
    CHECK(link.stats().out_of_order_packets == 0);
    CHECK(std::fabs(final_pitch_rad) < 0.02f);

    // Switching back to text mode immediately stops binary packet emission without breaking
    // balance.
    const std::size_t frozen_bytes = sim.binary_wire().size();
    const auto tel_text = sim.send_command("telemetry text");
    CHECK(tel_text.code == robot::ResultCode::Applied);
    CHECK(tel_text.snapshot.telemetry_mode == robot::TelemetryMode::Text);
    sim.advance_ms(100, 0.0, true);
    CHECK(sim.binary_wire().size() == frozen_bytes);
    CHECK(sim.snapshot().mode == robot::Mode::Balancing);
}

} // namespace

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        return 2;
    }
    const std::string_view name = argv[1];
    if (name == "wire_budget_and_roundtrip")
    {
        test_wire_budget_and_roundtrip();
    }
    else if (name == "fragmentation_and_coalescing")
    {
        test_fragmentation_and_coalescing();
    }
    else if (name == "corruption_and_resync")
    {
        test_corruption_and_resync();
    }
    else if (name == "link_drop_reorder_reboot")
    {
        test_link_drop_reorder_reboot();
    }
    else if (name == "sitl_binary_stream")
    {
        test_sitl_binary_stream();
    }
    else
    {
        return 2;
    }
    return 0;
}
