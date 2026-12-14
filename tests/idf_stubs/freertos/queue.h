#pragma once
using QueueHandle_t = void *;
int xQueueOverwrite(QueueHandle_t, const void *);
int xQueueSend(QueueHandle_t, const void *, unsigned);
