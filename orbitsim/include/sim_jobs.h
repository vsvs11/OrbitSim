#ifndef SIM_JOBS_H
#define SIM_JOBS_H

#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

#define SIM_JOBS_MIN_THREADS 2U
#define SIM_JOBS_MAX_THREADS 16U
#define SIM_JOBS_QUEUE_CAP   256U

/* Parallel-for chunk callback: processes range [start, end) on thread_idx (0 = main thread) */
typedef void (*SimJobRangeFn)(uint32_t start, uint32_t end, uint32_t thread_idx, void *user_data);

/* Asynchronous single task callback */
typedef void (*SimJobTaskFn)(void *user_data, uint32_t thread_idx);

typedef struct {
    SimJobTaskFn fn;
    void *user_data;
} SimJobTaskItem;

struct SimJobSystem;

typedef struct {
    struct SimJobSystem *js;
    uint32_t thread_idx;
} SimJobWorkerCtx;

typedef struct SimJobSystem {
    pthread_t workers[SIM_JOBS_MAX_THREADS];
    SimJobWorkerCtx worker_ctx[SIM_JOBS_MAX_THREADS];
    uint32_t worker_count;   /* Background worker threads (total_threads - 1) */
    uint32_t total_threads;  /* Total parallel lanes including main thread [2..16] */
    bool initialized;

    pthread_mutex_t mutex;
    pthread_cond_t wake_cond;
    pthread_cond_t done_cond;
    bool shutting_down;

    /* Synchronous zero-allocation parallel_for batch */
    uint64_t pfor_gen;
    SimJobRangeFn pfor_fn;
    void *pfor_user;
    uint32_t pfor_count;
    uint32_t pfor_chunk;
    uint32_t pfor_workers_left;
    atomic_uint pfor_cursor;

    /* Fixed-capacity ring buffer for asynchronous tasks (zero frame-loop malloc) */
    SimJobTaskItem queue[SIM_JOBS_QUEUE_CAP];
    uint32_t q_head;
    uint32_t q_tail;
    uint32_t q_count;
    uint32_t inflight_tasks;

    /* Lock-free diagnostics */
    atomic_uint_fast64_t batches_completed;
    atomic_uint_fast64_t tasks_completed;
} SimJobSystem;

/* Detects logical CPU cores via sysconf(_SC_NPROCESSORS_ONLN), clamped to [2, 16] */
uint32_t sim_jobs_detect_cores(void);

/* Initializes thread pool (requested_threads == 0 => auto-detect CPU cores) */
bool sim_jobs_init(SimJobSystem *js, uint32_t requested_threads);

/* Gracefully drains pending tasks, wakes sleeping threads, joins and destroys pool */
void sim_jobs_shutdown(SimJobSystem *js);

/* Returns total active execution lanes (main + background workers) */
uint32_t sim_jobs_thread_count(const SimJobSystem *js);

/* Splits [0, count) across all lanes (main + workers); sleeps with zero spin-lock on sync */
void sim_jobs_parallel_for(SimJobSystem *js,
                           uint32_t count,
                           uint32_t min_chunk,
                           SimJobRangeFn fn,
                           void *user_data);

/* Enqueues an asynchronous task for background workers (returns false if queue is full) */
bool sim_jobs_submit(SimJobSystem *js, SimJobTaskFn fn, void *user_data);

/* Main thread helps drain remaining queued tasks and blocks until all async tasks finish */
void sim_jobs_wait_idle(SimJobSystem *js);

#endif /* SIM_JOBS_H */
