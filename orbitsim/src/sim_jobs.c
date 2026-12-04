#define _POSIX_C_SOURCE 200809L

#include "sim_jobs.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>

static void *sim_job_worker_main(void *arg) {
    SimJobWorkerCtx *ctx = (SimJobWorkerCtx *)arg;
    SimJobSystem *js = ctx->js;
    const uint32_t tid = ctx->thread_idx;
    uint64_t seen_gen = 0;

    pthread_mutex_lock(&js->mutex);
    for (;;) {
        if (js->pfor_gen != seen_gen) {
            seen_gen = js->pfor_gen;
            SimJobRangeFn fn = js->pfor_fn;
            void *ud = js->pfor_user;
            uint32_t cnt = js->pfor_count;
            uint32_t chk = js->pfor_chunk;
            pthread_mutex_unlock(&js->mutex);

            for (;;) {
                uint32_t start = atomic_fetch_add_explicit(&js->pfor_cursor, chk, memory_order_relaxed);
                if (start >= cnt) break;
                uint32_t end = start + chk;
                if (end > cnt) end = cnt;
                fn(start, end, tid, ud);
            }

            pthread_mutex_lock(&js->mutex);
            if (js->pfor_workers_left > 0) {
                js->pfor_workers_left--;
                if (js->pfor_workers_left == 0) {
                    pthread_cond_signal(&js->done_cond);
                }
            }
            continue;
        }

        if (js->q_count > 0) {
            SimJobTaskItem item = js->queue[js->q_head];
            js->q_head = (js->q_head + 1U) % SIM_JOBS_QUEUE_CAP;
            js->q_count--;
            js->inflight_tasks++;
            pthread_mutex_unlock(&js->mutex);

            item.fn(item.user_data, tid);
            atomic_fetch_add_explicit(&js->tasks_completed, 1, memory_order_relaxed);

            pthread_mutex_lock(&js->mutex);
            js->inflight_tasks--;
            if (js->q_count == 0 && js->inflight_tasks == 0) {
                pthread_cond_signal(&js->done_cond);
            }
            continue;
        }

        if (js->shutting_down) {
            pthread_mutex_unlock(&js->mutex);
            return NULL;
        }

        /* Sleep passively with zero CPU spin until work arrives or shutdown */
        pthread_cond_wait(&js->wake_cond, &js->mutex);
    }
}

uint32_t sim_jobs_detect_cores(void) {
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    if (n < (long)SIM_JOBS_MIN_THREADS) return SIM_JOBS_MIN_THREADS;
    if (n > (long)SIM_JOBS_MAX_THREADS) return SIM_JOBS_MAX_THREADS;
    return (uint32_t)n;
}

bool sim_jobs_init(SimJobSystem *js, uint32_t requested_threads) {
    if (!js) return false;
    memset(js, 0, sizeof(*js));

    uint32_t total = (requested_threads == 0) ? sim_jobs_detect_cores() : requested_threads;
    if (total < SIM_JOBS_MIN_THREADS) total = SIM_JOBS_MIN_THREADS;
    if (total > SIM_JOBS_MAX_THREADS) total = SIM_JOBS_MAX_THREADS;

    if (pthread_mutex_init(&js->mutex, NULL) != 0) return false;
    if (pthread_cond_init(&js->wake_cond, NULL) != 0) {
        pthread_mutex_destroy(&js->mutex);
        return false;
    }
    if (pthread_cond_init(&js->done_cond, NULL) != 0) {
        pthread_cond_destroy(&js->wake_cond);
        pthread_mutex_destroy(&js->mutex);
        return false;
    }

    atomic_init(&js->pfor_cursor, 0U);
    atomic_init(&js->batches_completed, 0U);
    atomic_init(&js->tasks_completed, 0U);

    js->total_threads = total;
    js->worker_count = total - 1U;
    js->initialized = true;

    for (uint32_t i = 0; i < js->worker_count; ++i) {
        js->worker_ctx[i].js = js;
        js->worker_ctx[i].thread_idx = i + 1U;
        if (pthread_create(&js->workers[i], NULL, sim_job_worker_main, &js->worker_ctx[i]) != 0) {
            pthread_mutex_lock(&js->mutex);
            js->shutting_down = true;
            pthread_cond_broadcast(&js->wake_cond);
            pthread_mutex_unlock(&js->mutex);
            for (uint32_t j = 0; j < i; ++j) {
                pthread_join(js->workers[j], NULL);
            }
            pthread_cond_destroy(&js->done_cond);
            pthread_cond_destroy(&js->wake_cond);
            pthread_mutex_destroy(&js->mutex);
            memset(js, 0, sizeof(*js));
            return false;
        }
    }

    fprintf(stdout, "[SimJobs] Thread pool ready: %u lanes (main + %u workers)\n",
            js->total_threads, js->worker_count);
    return true;
}

void sim_jobs_shutdown(SimJobSystem *js) {
    if (!js || !js->initialized) return;

    sim_jobs_wait_idle(js);

    pthread_mutex_lock(&js->mutex);
    js->shutting_down = true;
    pthread_cond_broadcast(&js->wake_cond);
    pthread_mutex_unlock(&js->mutex);

    for (uint32_t i = 0; i < js->worker_count; ++i) {
        pthread_join(js->workers[i], NULL);
    }

    pthread_cond_destroy(&js->done_cond);
    pthread_cond_destroy(&js->wake_cond);
    pthread_mutex_destroy(&js->mutex);
    memset(js, 0, sizeof(*js));
}

uint32_t sim_jobs_thread_count(const SimJobSystem *js) {
    if (!js || !js->initialized) return 1U;
    return js->total_threads;
}

void sim_jobs_parallel_for(SimJobSystem *js,
                           uint32_t count,
                           uint32_t min_chunk,
                           SimJobRangeFn fn,
                           void *user_data) {
    if (count == 0 || !fn) return;

    if (!js || !js->initialized || js->worker_count == 0) {
        fn(0U, count, 0U, user_data);
        return;
    }

    uint32_t chunk = min_chunk;
    if (chunk == 0) {
        chunk = count / (js->total_threads * 4U);
        if (chunk == 0) chunk = 1U;
    }

    /* Small workload fast-path: skip mutex & wake overhead */
    if (count <= chunk) {
        fn(0U, count, 0U, user_data);
        atomic_fetch_add_explicit(&js->batches_completed, 1, memory_order_relaxed);
        return;
    }

    pthread_mutex_lock(&js->mutex);
    js->pfor_fn = fn;
    js->pfor_user = user_data;
    js->pfor_count = count;
    js->pfor_chunk = chunk;
    atomic_store_explicit(&js->pfor_cursor, 0U, memory_order_relaxed);
    js->pfor_workers_left = js->worker_count;
    js->pfor_gen++;
    pthread_cond_broadcast(&js->wake_cond);
    pthread_mutex_unlock(&js->mutex);

    /* Main thread executes chunks as lane 0 alongside background workers */
    for (;;) {
        uint32_t start = atomic_fetch_add_explicit(&js->pfor_cursor, chunk, memory_order_relaxed);
        if (start >= count) break;
        uint32_t end = start + chunk;
        if (end > count) end = count;
        fn(start, end, 0U, user_data);
    }

    /* Block passively until all workers complete the current generation */
    pthread_mutex_lock(&js->mutex);
    while (js->pfor_workers_left > 0) {
        pthread_cond_wait(&js->done_cond, &js->mutex);
    }
    pthread_mutex_unlock(&js->mutex);

    atomic_fetch_add_explicit(&js->batches_completed, 1, memory_order_relaxed);
}

bool sim_jobs_submit(SimJobSystem *js, SimJobTaskFn fn, void *user_data) {
    if (!fn) return false;
    if (!js || !js->initialized || js->worker_count == 0) {
        fn(user_data, 0U);
        return true;
    }

    pthread_mutex_lock(&js->mutex);
    if (js->shutting_down || js->q_count >= SIM_JOBS_QUEUE_CAP) {
        pthread_mutex_unlock(&js->mutex);
        return false;
    }
    js->queue[js->q_tail].fn = fn;
    js->queue[js->q_tail].user_data = user_data;
    js->q_tail = (js->q_tail + 1U) % SIM_JOBS_QUEUE_CAP;
    js->q_count++;
    pthread_cond_signal(&js->wake_cond);
    pthread_mutex_unlock(&js->mutex);
    return true;
}

void sim_jobs_wait_idle(SimJobSystem *js) {
    if (!js || !js->initialized) return;

    pthread_mutex_lock(&js->mutex);
    for (;;) {
        if (js->q_count > 0) {
            /* Main thread helps drain queued tasks instead of stalling */
            SimJobTaskItem item = js->queue[js->q_head];
            js->q_head = (js->q_head + 1U) % SIM_JOBS_QUEUE_CAP;
            js->q_count--;
            pthread_mutex_unlock(&js->mutex);

            item.fn(item.user_data, 0U);
            atomic_fetch_add_explicit(&js->tasks_completed, 1, memory_order_relaxed);

            pthread_mutex_lock(&js->mutex);
            continue;
        }
        if (js->inflight_tasks == 0) {
            break;
        }
        pthread_cond_wait(&js->done_cond, &js->mutex);
    }
    pthread_mutex_unlock(&js->mutex);
}
