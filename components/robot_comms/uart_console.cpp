#include "robot/idf_channels.hpp"
#include "robot/line_buffer.hpp"
#include "robot/protocol.hpp"
#include "driver/uart.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include <cstdio>
#include <cstring>

namespace robot
{
namespace
{
constexpr uart_port_t port = UART_NUM_0;

void send_text(const char *text)
{
    // Only this low-priority task may wait for UART TX buffer space.
    uart_write_bytes(port, text, std::strlen(text));
}

void console_task(void *argument)
{
    auto &channels = *static_cast<ConsoleChannels *>(argument);
    QueueRequestSink sink(channels);
    LineBuffer<> lines;
    std::uint32_t id = 0;
    send_text("\nevent demo=esp32 physical_outputs=disabled uart=115200\n");
    send_text(help_text());

    while (true)
    {
        CommandReply reply;
        while (xQueueReceive(channels.replies, &reply, 0) == pdTRUE)
        {
            char frame[768];
            if (format_result(reply.result, frame, sizeof(frame)))
            {
                send_text(frame);
            }
            else
            {
                std::snprintf(frame, sizeof(frame), "result id=%lu failed reason=frame_size\n",
                              static_cast<unsigned long>(reply.result.request_id));
                send_text(frame);
            }
            if (reply.action == Action::Help)
            {
                send_text(help_text());
            }
            xSemaphoreGive(channels.reply_slots);
        }

        std::uint8_t bytes[64];
        const int count = uart_read_bytes(port, bytes, sizeof(bytes), pdMS_TO_TICKS(10));
        for (int index = 0; index < count; ++index)
        {
            const auto event = lines.feed(static_cast<char>(bytes[index]));
            if (event == LineEvent::None)
            {
                continue;
            }
            if (id == UINT32_MAX)
            {
                send_text("result rejected reason=session_exhausted\n");
                continue;
            }
            ++id;
            char frame[128];
            if (event == LineEvent::Overflow)
            {
                std::snprintf(frame, sizeof(frame), "result id=%lu rejected reason=line_too_long\n",
                              static_cast<unsigned long>(id));
                send_text(frame);
                continue;
            }

            const CommandContext context{Source::Serial, 1, id, id,
                                         static_cast<TimeUs>(esp_timer_get_time())};
            const auto parsed = parse_request(lines.line(), context);
            if (!parsed.ok)
            {
                std::snprintf(frame, sizeof(frame), "result id=%lu rejected reason=%s\n",
                              static_cast<unsigned long>(id), parsed.error);
            }
            else if (!sink.submit(parsed.request))
            {
                std::snprintf(frame, sizeof(frame), "result id=%lu rejected reason=busy\n",
                              static_cast<unsigned long>(id));
            }
            else
            {
                std::snprintf(frame, sizeof(frame), "accepted id=%lu\n",
                              static_cast<unsigned long>(id));
            }
            send_text(frame);
        }
    }
}
} // namespace

void start_uart_console(ConsoleChannels &channels)
{
    uart_config_t config = {};
    config.baud_rate = 115200;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_param_config(port, &config));
    ESP_ERROR_CHECK(uart_driver_install(port, 1024, 1024, 0, nullptr, 0));
    const auto created = xTaskCreate(console_task, "robot_uart", 8192, &channels, 3, nullptr);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
} // namespace robot
