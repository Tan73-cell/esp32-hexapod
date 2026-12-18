#pragma once
extern TickType_t ticks;
#define xTaskGetTickCount() ticks
#define xTaskDelayUntil(p,t) (ticks = (*(p) += (t)))
#define vTaskDelay(t) ((void)(ticks += (t)))
#define xTaskCreate(fn,name,stack,arg,priority,h) ((void)(fn), pdPASS)
#define vTaskDelete(h) ((void)(h))
