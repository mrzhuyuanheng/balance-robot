#include "robot/idf_channels.hpp"
#include "robot/line_protocol.hpp"
#include "robot/diagnostic_protocol.hpp"
#include "robot/protocol.hpp"
#include "robot/telemetry_protocol.hpp"
#include "sdkconfig.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include <cstdio>
#include <cstring>

namespace robot
{
namespace
{
#if CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS
constexpr TelemetryMode initial_wire_mode = TelemetryMode::Text;
#else
constexpr TelemetryMode initial_wire_mode = TelemetryMode::Off;
#endif

TimeUs console_now_us()
{
    return static_cast<TimeUs>(esp_timer_get_time());
}

void send_text(ByteTransport &transport, const char *text)
{
    // Only this low-priority task may wait for UART TX buffer space.
    transport.write(text);
}

void post_text(ConsoleChannels &channels, const char *text)
{
    TextFrame frame;
    std::snprintf(frame.text, sizeof(frame.text), "%s", text);
    xQueueSend(channels.text, &frame, 0); // Notices may drop; never delays RX.
}

void send_text_reply(ByteTransport &transport, const CommandReply &reply)
{
    char frame[768];
    if (reply.action != Action::Emergency)
    {
        std::snprintf(frame, sizeof(frame), "accepted id=%lu\n",
                      static_cast<unsigned long>(reply.result.request_id));
        send_text(transport, frame);
    }
    if (format_result(reply.result, frame, sizeof(frame)))
    {
        send_text(transport, frame);
    }
    else
    {
        std::snprintf(frame, sizeof(frame), "result id=%lu failed reason=frame_size\n",
                      static_cast<unsigned long>(reply.result.request_id));
        send_text(transport, frame);
    }
    if (reply.action == Action::Help)
    {
        send_text(transport, help_text());
    }
}

void send_binary_notice(ByteTransport &transport, std::uint16_t boot_session,
                        std::uint16_t &notice_seq, const char *text)
{
    std::size_t len = std::strlen(text);
    while (len > 0 && (text[len - 1] == '\n' || text[len - 1] == '\r'))
    {
        --len;
    }
    if (len > kTelemetryMaxPayloadSize)
    {
        len = kTelemetryMaxPayloadSize;
    }
    std::uint8_t wire[kTelemetryMaxWireSize] = {};
    const std::size_t wire_len =
        encode_notice_telemetry(boot_session, notice_seq++, console_now_us(),
                                std::string_view(text, len), wire, sizeof(wire));
    if (wire_len > 0)
    {
        transport.write_bytes(wire, wire_len);
    }
}

void send_binary_reply(ByteTransport &transport, std::uint16_t boot_session,
                       std::uint16_t &reply_seq, std::uint16_t &notice_seq,
                       const CommandReply &reply)
{
    std::uint8_t wire[kTelemetryMaxWireSize] = {};
    const TimeUs ts =
        reply.result.snapshot.updated_us != 0 ? reply.result.snapshot.updated_us : console_now_us();

    if (reply.action != Action::Emergency)
    {
        ReplyTelemetryFrame ack;
        ack.boot_session = boot_session;
        ack.sequence = reply_seq++;
        ack.timestamp_us = ts;
        ack.is_final_result = false;
        ack.action = reply.action;
        ack.result = reply.result;
        const std::size_t n = encode_reply_telemetry(ack, wire, sizeof(wire));
        if (n > 0)
        {
            transport.write_bytes(wire, n);
        }
    }

    ReplyTelemetryFrame fin;
    fin.boot_session = boot_session;
    fin.sequence = reply_seq++;
    fin.timestamp_us = ts;
    fin.is_final_result = true;
    fin.action = reply.action;
    fin.result = reply.result;
    const std::size_t n = encode_reply_telemetry(fin, wire, sizeof(wire));
    if (n > 0)
    {
        transport.write_bytes(wire, n);
    }

    if (reply.action == Action::Help)
    {
        send_binary_notice(
            transport, boot_session, notice_seq,
            "cmds: help status acquire release drive stop set telemetry calibrate arm disarm "
            "emergency reset");
    }
}

void send_diagnostics(ByteTransport &transport, const DiagnosticFrame &frame)
{
    char text[1024];
    if (format_diagnostics(frame, console_now_us(), text, sizeof(text)))
    {
        transport.write(text);
    }
}

void transmit_task(void *argument)
{
    auto &channels = *static_cast<ConsoleChannels *>(argument);
    auto &transport = *channels.transport;
    TelemetryMode wire_mode = initial_wire_mode;
    std::uint16_t reply_seq = 0;
    std::uint16_t notice_seq = 0;

#if CONFIG_ROBOT_V4_BENCH_FOC
    send_text(transport,
              "\nevent board=dengfoc_v4 physical_outputs=bench_calibration_only uart=115200\n");
#else
    send_text(transport, "\nevent board=dengfoc_v4 physical_outputs=disabled uart=115200\n");
#endif
#if CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS
    send_text(
        transport,
        "event sensors=bmi160,as5600 coordinates=native calibration=none state=unavailable\n");
#endif
    send_text(transport, help_text());

    while (true)
    {
        CommandReply reply;
        if (xQueueReceive(channels.emergency_reply, &reply, 0) == pdTRUE)
        {
            wire_mode = reply.result.snapshot.telemetry_mode;
            if (wire_mode == TelemetryMode::Binary)
            {
                send_binary_reply(transport, channels.boot_session, reply_seq, notice_seq, reply);
            }
            else
            {
                send_text_reply(transport, reply);
            }
        }
        // Always drain command replies before telemetry so high-rate streams never starve control
        // acknowledgments.
        for (unsigned i = 0; i < 8 && xQueueReceive(channels.replies, &reply, 0) == pdTRUE; ++i)
        {
            wire_mode = reply.result.snapshot.telemetry_mode;
            if (wire_mode == TelemetryMode::Binary)
            {
                send_binary_reply(transport, channels.boot_session, reply_seq, notice_seq, reply);
            }
            else
            {
                send_text_reply(transport, reply);
            }
            xSemaphoreGive(channels.reply_slots);
        }
        TextFrame notice;
        for (unsigned i = 0; i < 8 && xQueueReceive(channels.text, &notice, 0) == pdTRUE; ++i)
        {
            if (wire_mode == TelemetryMode::Binary)
            {
                send_binary_notice(transport, channels.boot_session, notice_seq, notice.text);
            }
            else
            {
                send_text(transport, notice.text);
            }
        }
        DiagnosticFrame diagnostics;
        if (xQueueReceive(channels.diagnostics, &diagnostics, 0) == pdTRUE &&
            wire_mode == TelemetryMode::Text)
        {
            send_diagnostics(transport, diagnostics);
        }
        SystemTelemetryFrame sys_frame;
        if (xQueueReceive(channels.system_telemetry, &sys_frame, 0) == pdTRUE &&
            wire_mode == TelemetryMode::Binary)
        {
            std::uint8_t wire[kTelemetryMaxWireSize] = {};
            const std::size_t n = encode_system_telemetry(sys_frame, wire, sizeof(wire));
            if (n > 0)
            {
                transport.write_bytes(wire, n);
            }
        }
        FastTelemetryFrame fast_frame;
        for (unsigned i = 0;
             i < 4 && xQueueReceive(channels.fast_telemetry, &fast_frame, 0) == pdTRUE; ++i)
        {
            if (wire_mode == TelemetryMode::Binary)
            {
                std::uint8_t wire[kTelemetryMaxWireSize] = {};
                const std::size_t n = encode_fast_telemetry(fast_frame, wire, sizeof(wire));
                if (n > 0)
                {
                    transport.write_bytes(wire, n);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void receive_task(void *argument)
{
    auto &channels = *static_cast<ConsoleChannels *>(argument);
    QueueRequestSink sink(channels);
    LineProtocol protocol(sink, Source::Serial, 1);
    while (true)
    {
        std::uint8_t bytes[64];
        const int count = channels.transport->read(bytes, sizeof(bytes), 10);
        if (count < 0)
        {
            protocol.reset_input(); // Never join bytes across a transport error.
            vTaskDelay(1);
            continue;
        }
        for (int index = 0; index < count; ++index)
        {
            const auto result = protocol.feed(static_cast<char>(bytes[index]),
                                              static_cast<TimeUs>(esp_timer_get_time()));
            if (result.code == IngressCode::Rejected)
            {
                char frame[128];
                std::snprintf(frame, sizeof(frame), "result id=%lu rejected reason=%s\n",
                              static_cast<unsigned long>(result.request_id), result.error);
                post_text(channels, frame);
            }
        }
    }
}

} // namespace

void start_console(ConsoleChannels &channels)
{
    // Pin serial tasks to CPU0 so CPU1 exclusively runs the 1kHz/200Hz control owner.
    const auto tx =
        xTaskCreatePinnedToCore(transmit_task, "robot_tx", 4096, &channels, 2, nullptr, 0);
    const auto rx =
        xTaskCreatePinnedToCore(receive_task, "robot_rx", 4096, &channels, 4, nullptr, 0);
    ESP_ERROR_CHECK(tx == pdPASS && rx == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
} // namespace robot
