#pragma once

#include "robot/request_sink.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

namespace robot
{

struct CommandReply
{
    Result result;
    Action action;
};

struct ConsoleChannels
{
    QueueHandle_t requests = nullptr;
    QueueHandle_t replies = nullptr;
    SemaphoreHandle_t reply_slots = nullptr;
};

// Reserve a reply slot before enqueueing. Accepted requests cannot lose results
// or force the application task to block while waiting for a slow transport.
class QueueRequestSink final : public RequestSink
{
public:
    explicit QueueRequestSink(ConsoleChannels &channels) : channels_(channels) {}

    bool submit(const Request &request) override
    {
        if (xSemaphoreTake(channels_.reply_slots, 0) != pdTRUE)
        {
            return false;
        }
        if (xQueueSend(channels_.requests, &request, 0) == pdTRUE)
        {
            return true;
        }
        xSemaphoreGive(channels_.reply_slots);
        return false;
    }

private:
    ConsoleChannels &channels_;
};

void start_uart_console(ConsoleChannels &channels);
} // namespace robot
