#define _POSIX_C_SOURCE 200809L

#include "osal.h"

#include <pthread.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

struct osal_thread_ctx {
    osal_task_fn_t fn;
    void *arg;
};

static void *thread_trampoline(void *p) {
    struct osal_thread_ctx *ctx = (struct osal_thread_ctx *)p;
    osal_task_fn_t fn = ctx->fn;
    void *arg = ctx->arg;
    free(ctx);
    fn(arg);
    return NULL;
}

uint32_t osal_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L));
}

void osal_sleep_ms(uint32_t ms) {
    struct timespec req;
    req.tv_sec = (time_t)(ms / 1000U);
    req.tv_nsec = (long)(ms % 1000U) * 1000000L;
    nanosleep(&req, NULL);
}

int osal_thread_create(osal_thread_t *out, osal_task_fn_t fn, void *arg,
                       const char *name, uint32_t stack_bytes, int priority) {
    (void)name;
    (void)stack_bytes;
    (void)priority;
    if (!out || !fn) return -1;

    struct osal_thread_ctx *ctx = (struct osal_thread_ctx *)malloc(sizeof(*ctx));
    if (!ctx) return -1;
    ctx->fn = fn;
    ctx->arg = arg;

    pthread_t *th = (pthread_t *)malloc(sizeof(*th));
    if (!th) {
        free(ctx);
        return -1;
    }
    if (pthread_create(th, NULL, thread_trampoline, ctx) != 0) {
        free(ctx);
        free(th);
        return -1;
    }
    *out = th;
    return 0;
}

int osal_thread_join(osal_thread_t th) {
    if (!th) return -1;
    pthread_t *pt = (pthread_t *)th;
    int rc = pthread_join(*pt, NULL);
    free(pt);
    return rc;
}

int osal_mutex_init(osal_mutex_t *out) {
    if (!out) return -1;
    pthread_mutex_t *m = (pthread_mutex_t *)malloc(sizeof(*m));
    if (!m) return -1;
    if (pthread_mutex_init(m, NULL) != 0) {
        free(m);
        return -1;
    }
    *out = m;
    return 0;
}

void osal_mutex_destroy(osal_mutex_t mtx) {
    if (!mtx) return;
    pthread_mutex_t *m = (pthread_mutex_t *)mtx;
    pthread_mutex_destroy(m);
    free(m);
}

void osal_mutex_lock(osal_mutex_t mtx) {
    if (mtx) pthread_mutex_lock((pthread_mutex_t *)mtx);
}

void osal_mutex_unlock(osal_mutex_t mtx) {
    if (mtx) pthread_mutex_unlock((pthread_mutex_t *)mtx);
}
