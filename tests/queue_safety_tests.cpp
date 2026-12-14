#include "robot/idf_channels.hpp"
#include "test_support.hpp"

// Exercise the production sink against full queue AND exhausted reply credits.
// These doubles model capacity only, not FreeRTOS scheduling or serial latency.
unsigned queue_attempts = 0;
unsigned slot_attempts = 0;
unsigned returned_slots = 0;
unsigned mailboxes = 0;
unsigned disables = 0;
bool slot_available = false;
bool queue_available = false;
robot::QueuedRequest last{};

int xSemaphoreTake(SemaphoreHandle_t, unsigned)
{
    ++slot_attempts;
    return slot_available;
}

int xSemaphoreGive(SemaphoreHandle_t)
{
    ++returned_slots;
    return 1;
}

int xQueueSend(QueueHandle_t, const void *item, unsigned)
{
    ++queue_attempts;
    last = *static_cast<const robot::QueuedRequest *>(item);
    return queue_available;
}

int xQueueOverwrite(QueueHandle_t, const void *)
{
    ++mailboxes;
    return 1;
}

int main()
{
    robot::EmergencyStop stop([](void *) { ++disables; }, nullptr);
    robot::ConsoleChannels channels;
    channels.stop = &stop;
    robot::QueueRequestSink sink(channels);
    robot::Request request;
    request.action = robot::Action::Arm;
    CHECK(!sink.submit(request));
    CHECK(slot_attempts == 1 && queue_attempts == 0);
    slot_available = true;
    CHECK(!sink.submit(request)); // Queue saturated, credit returned.
    CHECK(queue_attempts == 1);
    CHECK(returned_slots == 1);
    slot_available = false;
    request.action = robot::Action::Emergency;
    CHECK(sink.submit(request));
    CHECK(disables == 1 && stop.latched() && mailboxes == 1);
    CHECK(slot_attempts == 2 && queue_attempts == 1);
    request.action = robot::Action::Arm;
    queue_available = slot_available = true;
    CHECK(sink.submit(request));
    CHECK(last.generation == stop.generation());
    stop.trigger();
    CHECK(last.generation != stop.generation());
}
