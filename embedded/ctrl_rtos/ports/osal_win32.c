#define WIN32_LEAN_AND_MEAN

#include "osal.h"

#include <process.h>
#include <stdlib.h>
#include <windows.h>

struct osal_thread_ctx {
    osal_task_fn_t fn;
    void *arg;
};

static unsigned __stdcall thread_trampoline(void *p) {
    struct osal_thread_ctx *ctx = (struct osal_thread_ctx *)p;
    osal_task_fn_t fn = ctx->fn;
    void *arg = ctx->arg;
    free(ctx);
    fn(arg);
    return 0;
}

uint32_t osal_now_ms(void) {
    return (uint32_t)GetTickCount64();
}

void osal_sleep_ms(uint32_t ms) {
    Sleep((DWORD)ms);
}

int osal_thread_create(osal_thread_t *out, osal_task_fn_t fn, void *arg,
                       const char *name, uint32_t stack_bytes, int priority) {
    (void)name;
    (void)priority;
    if (!out || !fn) return -1;

    struct osal_thread_ctx *ctx = (struct osal_thread_ctx *)malloc(sizeof(*ctx));
    if (!ctx) return -1;
    ctx->fn = fn;
    ctx->arg = arg;

    uintptr_t h = _beginthreadex(NULL, stack_bytes, thread_trampoline, ctx, 0, NULL);
    if (h == 0) {
        free(ctx);
        return -1;
    }
    *out = (HANDLE)h;
    return 0;
}

int osal_thread_join(osal_thread_t th) {
    if (!th) return -1;
    HANDLE h = (HANDLE)th;
    DWORD rc = WaitForSingleObject(h, INFINITE);
    CloseHandle(h);
    return (rc == WAIT_OBJECT_0) ? 0 : -1;
}

int osal_mutex_init(osal_mutex_t *out) {
    if (!out) return -1;
    CRITICAL_SECTION *cs = (CRITICAL_SECTION *)malloc(sizeof(*cs));
    if (!cs) return -1;
    InitializeCriticalSection(cs);
    *out = cs;
    return 0;
}

void osal_mutex_destroy(osal_mutex_t mtx) {
    if (!mtx) return;
    CRITICAL_SECTION *cs = (CRITICAL_SECTION *)mtx;
    DeleteCriticalSection(cs);
    free(cs);
}

void osal_mutex_lock(osal_mutex_t mtx) {
    if (mtx) EnterCriticalSection((CRITICAL_SECTION *)mtx);
}

void osal_mutex_unlock(osal_mutex_t mtx) {
    if (mtx) LeaveCriticalSection((CRITICAL_SECTION *)mtx);
}
