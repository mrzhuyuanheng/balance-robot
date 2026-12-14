#pragma once

#include "robot/request_sink.hpp"
#include "robot/emergency_stop.hpp"
#include "robot/readonly_sensors.hpp"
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

struct QueuedRequest
{
    Request request;
    std::uint32_t generation;
};

struct TextFrame
{
    char text[192] = {};
};

struct DiagnosticFrame
{
    SensorDiagnostics sensors;
    TimeUs published_us = 0;
    bool buses_initialized = false;
};

struct ConsoleChannels
{
    QueueHandle_t requests = nullptr;
    QueueHandle_t replies = nullptr;
    SemaphoreHandle_t reply_slots = nullptr;
    QueueHandle_t text = nullptr;              // Best-effort RX notices, never safety events.
    QueueHandle_t emergency_request = nullptr; // Overwrite mailbox, latest id.
    QueueHandle_t emergency_reply = nullptr;
    QueueHandle_t diagnostics = nullptr;
    EmergencyStop *stop = nullptr;
};

// Normal commands reserve final reply capacity. Emergency revokes first and
// bypasses BOTH this queue and reply credits. Latest emergency reply may merge.
class QueueRequestSink final : public RequestSink
{
public:
    explicit QueueRequestSink(ConsoleChannels &channels) : channels_(channels) {}

    bool submit(const Request &request) override
    {
        if (request.action == Action::Emergency)
        {
            channels_.stop->trigger();
            xQueueOverwrite(channels_.emergency_request, &request);
            return true;
        }
        // Capture before touching capacities; later emergencies stale this work.
        const QueuedRequest queued{request, channels_.stop->generation()};
        if (xSemaphoreTake(channels_.reply_slots, 0) != pdTRUE)
        {
            return false;
        }
        if (xQueueSend(channels_.requests, &queued, 0) == pdTRUE)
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
