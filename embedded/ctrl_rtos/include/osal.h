#ifndef OSAL_H_
#define OSAL_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*osal_task_fn_t)(void *arg);
typedef void *osal_thread_t;
typedef void *osal_mutex_t;

uint32_t osal_now_ms(void);
void osal_sleep_ms(uint32_t ms);

int osal_thread_create(osal_thread_t *out, osal_task_fn_t fn, void *arg,
                       const char *name, uint32_t stack_bytes, int priority);
int osal_thread_join(osal_thread_t th);

int osal_mutex_init(osal_mutex_t *out);
void osal_mutex_destroy(osal_mutex_t mtx);
void osal_mutex_lock(osal_mutex_t mtx);
void osal_mutex_unlock(osal_mutex_t mtx);

#ifdef __cplusplus
}
#endif

#endif /* OSAL_H_ */
