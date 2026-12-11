#include "robot/idf_app.hpp"
#include "robot/demo_robot.hpp"
#include "robot/idf_channels.hpp"
#include "esp_timer.h"
#include "esp_check.h"
#include "freertos/task.h"
#include <cstdlib>
#include <type_traits>

namespace robot
{
namespace
{
// Demo scheduler only. Physical FOC/estimation periods have not been selected.
constexpr unsigned period_ms = 10;
constexpr unsigned request_capacity = 4;
constexpr unsigned reply_capacity = 8;
ConsoleChannels channels;

static_assert(std::is_trivially_copyable<Request>::value, "FreeRTOS queues copy values");
static_assert(std::is_trivially_copyable<CommandReply>::value, "Replies cannot own pointers");

void application_task(void *argument)
{
    auto &channels = *static_cast<ConsoleChannels *>(argument);
    DemoRobot demo;
    auto last_wake = xTaskGetTickCount();
    TimeUs previous = static_cast<TimeUs>(esp_timer_get_time());
    while (true)
    {
        const auto now = static_cast<TimeUs>(esp_timer_get_time());
        const float dt_s = static_cast<float>(now - previous) * 1e-6f;
        previous = now;
        demo.tick(dt_s, now);

        // 每轮只处理有界数量的管理请求；应用任务不等待串口发送。
        for (unsigned count = 0; count < request_capacity; ++count)
        {
            Request request;
            if (xQueueReceive(channels.requests, &request, 0) != pdTRUE)
            {
                break;
            }
            const CommandReply reply{
                demo.handle(request, static_cast<TimeUs>(esp_timer_get_time())), request.action};
            // 必须执行发送，不能把有副作用的操作放在可关闭的 assert 内。
            if (xQueueSend(channels.replies, &reply, 0) != pdTRUE)
            {
                std::abort(); // 已预留结果槽，失败代表内部额度不变量被破坏。
            }
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(period_ms));
    }
}
} // namespace

void start_demo_app()
{
    channels.requests = xQueueCreate(request_capacity, sizeof(Request));
    channels.replies = xQueueCreate(reply_capacity, sizeof(CommandReply));
    channels.reply_slots = xSemaphoreCreateCounting(reply_capacity, reply_capacity);
    ESP_ERROR_CHECK(channels.requests && channels.replies && channels.reply_slots ? ESP_OK
                                                                                  : ESP_ERR_NO_MEM);
    const auto created = xTaskCreate(application_task, "robot_app", 6144, &channels, 8, nullptr);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    start_uart_console(channels);
}
} // namespace robot
