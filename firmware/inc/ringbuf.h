/**
 * @file    ringbuf.h
 * @brief   Single-producer / single-consumer ring buffer (safe between ISR and main loop).
 *          The size must be a power of 2.
 */
#ifndef RINGBUF_H
#define RINGBUF_H
#include <stdint.h>
#include <stddef.h>

typedef struct {
    uint8_t *buf;
    uint32_t size;               /* power of 2     */
    volatile uint32_t head;      /* write */
    volatile uint32_t tail;      /* read */
} ringbuf_t;

static inline void   rb_init(ringbuf_t *r, uint8_t *b, uint32_t sz) { r->buf = b; r->size = sz; r->head = r->tail = 0; }
static inline size_t rb_used(const ringbuf_t *r) { return (size_t)(r->head - r->tail); }
static inline size_t rb_free(const ringbuf_t *r) { return r->size - rb_used(r); }

static inline int rb_put(ringbuf_t *r, uint8_t b)
{
    if (rb_free(r) == 0) return 0;
    r->buf[r->head & (r->size - 1)] = b;
    __asm volatile ("" ::: "memory");
    r->head++;
    return 1;
}

static inline int rb_get(ringbuf_t *r, uint8_t *b)
{
    if (rb_used(r) == 0) return 0;
    *b = r->buf[r->tail & (r->size - 1)];
    __asm volatile ("" ::: "memory");
    r->tail++;
    return 1;
}

#endif
