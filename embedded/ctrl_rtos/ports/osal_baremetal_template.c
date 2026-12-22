/*
 * Minimal OSAL compile/runtime template for a Loongson board.
 *
 * Replace the weak board hooks with the timer and scheduler implementation
 * supplied by the selected 2K0300 SDK. The control core does not depend on
 * these hooks being provided by a particular RTOS.
 */

#include "osal.h"

__attribute__((weak)) uint32_t board_millis(void) {
    return 0U;
}

uint32_t osal_now_ms(void) {
    return board_millis();
}

void osal_sleep_ms(uint32_t ms) {
    (void)ms;
    /* The SDK/RTOS port should yield or delay here. */
}

int osal_thread_create(osal_thread_t *out, osal_task_fn_t fn, void *arg,
                       const char *name, uint32_t stack_bytes, int priority) {
    (void)out;
    (void)fn;
    (void)arg;
    (void)name;
    (void)stack_bytes;
    (void)priority;
    return -1;
}

int osal_thread_join(osal_thread_t th) {
    (void)th;
    return 0;
}

int osal_mutex_init(osal_mutex_t *out) {
    if (out) *out = (osal_mutex_t)0;
    return 0;
}

void osal_mutex_destroy(osal_mutex_t mtx) {
    (void)mtx;
}

void osal_mutex_lock(osal_mutex_t mtx) {
    (void)mtx;
}

void osal_mutex_unlock(osal_mutex_t mtx) {
    (void)mtx;
}
