#include "par.h"

#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PAR_STACK 24576

struct par {
    TaskHandle_t worker;
    TaskHandle_t caller;
    par_fn_t fn;
    void *ctx;
};

static void worker_task(void *arg)
{
    par_t *p = arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        p->fn(p->ctx, 1, 2);
        xTaskNotifyGive(p->caller);
    }
}

par_t *par_create(int worker_core)
{
    par_t *p = calloc(1, sizeof(*p));
    if (!p) return NULL;
    // Above the bench task so it starts as soon as it is notified.
    if (xTaskCreatePinnedToCore(worker_task, "par", PAR_STACK, p, 10, &p->worker, worker_core) != pdPASS) {
        free(p);
        return NULL;
    }
    return p;
}

void par_run(par_t *p, par_fn_t fn, void *ctx)
{
    if (!p) {
        fn(ctx, 0, 1);
        return;
    }
    p->fn = fn;
    p->ctx = ctx;
    p->caller = xTaskGetCurrentTaskHandle();
    xTaskNotifyGive(p->worker);
    fn(ctx, 0, 2);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}
