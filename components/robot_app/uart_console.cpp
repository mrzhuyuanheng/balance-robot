#include "robot/idf_channels.hpp"
#include "robot/line_protocol.hpp"
#include "robot/diagnostic_protocol.hpp"
#include "robot/protocol.hpp"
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

void send_reply(ByteTransport &transport, const CommandReply &reply)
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

void send_diagnostics(ByteTransport &transport, const DiagnosticFrame &frame)
{
    char text[1024];
    if (format_diagnostics(frame, static_cast<TimeUs>(esp_timer_get_time()), text, sizeof(text)))
    {
        transport.write(text);
    }
}

void transmit_task(void *argument)
{
    auto &channels = *static_cast<ConsoleChannels *>(argument);
    auto &transport = *channels.transport;
    send_text(transport, "\nevent board=dengfoc_v4 physical_outputs=disabled uart=115200\n");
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
            send_reply(transport, reply);
        }
        // Bound work per iteration so notices and diagnostics cannot starve.
        for (unsigned i = 0; i < 8 && xQueueReceive(channels.replies, &reply, 0) == pdTRUE; ++i)
        {
            send_reply(transport, reply);
            xSemaphoreGive(channels.reply_slots);
        }
        TextFrame notice;
        for (unsigned i = 0; i < 8 && xQueueReceive(channels.text, &notice, 0) == pdTRUE; ++i)
        {
            send_text(transport, notice.text);
        }
        DiagnosticFrame diagnostics;
        if (xQueueReceive(channels.diagnostics, &diagnostics, 0) == pdTRUE)
        {
            send_diagnostics(transport, diagnostics);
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
