/*
 * Drop-in FreeRTOS OSAL port template.
 * Switch CMakeLists.txt `-DTARGET_PORT=MCU` and link against FreeRTOS kernel
 * (or RT-Thread by swapping these ~40 lines with rt_thread_* / rt_mutex_*).
 * ctrl_core.c and proto.c remain 100% untouched.
 */

#include "osal.h"

#if defined(USE_FREERTOS)
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

uint32_t osal_now_ms(void) {
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

void osal_sleep_ms(uint32_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms));
}

int osal_thread_create(osal_thread_t *out, osal_task_fn_t fn, void *arg,
                       const char *name, uint32_t stack_bytes, int priority) {
    TaskHandle_t handle = NULL;
    uint32_t words = stack_bytes / sizeof(StackType_t);
    BaseType_t ok = xTaskCreate(fn, name, (configSTACK_DEPTH_TYPE)words, arg,
                                (UBaseType_t)priority, &handle);
    if (ok != pdPASS) return -1;
    if (out) *out = handle;
    return 0;
}

int osal_thread_join(osal_thread_t th) {
    (void)th;
    return 0;
}

int osal_mutex_init(osal_mutex_t *out) {
    SemaphoreHandle_t m = xSemaphoreCreateMutex();
    if (!m) return -1;
    *out = m;
    return 0;
}

void osal_mutex_destroy(osal_mutex_t mtx) {
    if (mtx) vSemaphoreDelete((SemaphoreHandle_t)mtx);
}

void osal_mutex_lock(osal_mutex_t mtx) {
    if (mtx) xSemaphoreTake((SemaphoreHandle_t)mtx, portMAX_DELAY);
}

void osal_mutex_unlock(osal_mutex_t mtx) {
    if (mtx) xSemaphoreGive((SemaphoreHandle_t)mtx);
}
#endif
