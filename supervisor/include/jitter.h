/*
 * Tick lateness histogram shared by the QNX and POSIX builds: how late each control tick runs
 * compared with its ideal time. 10 us buckets up to 10 ms, then one overflow bucket.
 */
#ifndef QMS_JITTER_H
#define QMS_JITTER_H

#include <stdint.h>
#include <string.h>

#define JIT_BUCKET_NS 10000u
#define JIT_BUCKETS 1001

typedef struct {
    uint32_t count[JIT_BUCKETS];
    uint64_t n;
    uint32_t max_ns;
} Jitter;

static inline void jit_reset(Jitter *j) { memset(j, 0, sizeof *j); }

static inline void jit_add(Jitter *j, uint64_t late_ns)
{
    uint64_t b = late_ns / JIT_BUCKET_NS;
    j->count[b < JIT_BUCKETS - 1 ? b : JIT_BUCKETS - 1]++;
    j->n++;
    if (late_ns > j->max_ns)
        j->max_ns = late_ns > UINT32_MAX ? UINT32_MAX : (uint32_t)late_ns;
}

/* Upper edge of the bucket holding the given fraction (0.5 = median), in ns. */
static inline uint32_t jit_quantile(const Jitter *j, double q)
{
    uint64_t want = (uint64_t)(q * (double)j->n), seen = 0;
    for (unsigned b = 0; b < JIT_BUCKETS; b++) {
        seen += j->count[b];
        if (seen > want)
            return (b + 1) * JIT_BUCKET_NS;
    }
    return j->max_ns;
}

/* Ticks later than the given threshold. */
static inline uint64_t jit_over(const Jitter *j, uint32_t ns)
{
    uint64_t over = 0;
    for (unsigned b = ns / JIT_BUCKET_NS; b < JIT_BUCKETS; b++)
        over += j->count[b];
    return over;
}

#endif
