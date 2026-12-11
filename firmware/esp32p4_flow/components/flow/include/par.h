// Splits one frame's work across both cores: the calling core runs part 0 and a worker task
// pinned to the other core runs part 1.
#pragma once

#include <stdbool.h>

typedef void (*par_fn_t)(void *ctx, int part, int nparts);

typedef struct par par_t;

// Starts the worker on worker_core. NULL if it can't.
par_t *par_create(int worker_core);
// Runs fn(ctx, part, nparts) for every part and returns when all are done.
// With par == NULL it runs fn(ctx, 0, 1) on the calling core.
void par_run(par_t *par, par_fn_t fn, void *ctx);
