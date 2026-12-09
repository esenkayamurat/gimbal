/* Tek üretici, tek tüketicili bayt kuyruğu. Üretici ve tüketici farklı bağlamlarda
 * (ör. USB kesmesi ve ana döngü) güvenle çalışır; kilit gerektirmez. */
#ifndef BYTE_RING_H
#define BYTE_RING_H

#include <stddef.h>
#include <stdint.h>

#define BYTE_RING_SIZE 1024u /* 2'nin kuvveti olmalı */

typedef struct {
    volatile uint16_t head;
    volatile uint16_t tail;
    uint8_t data[BYTE_RING_SIZE];
} byte_ring_t;

static inline void byte_ring_init(byte_ring_t *r)
{
    r->head = 0;
    r->tail = 0;
}

static inline size_t byte_ring_used(const byte_ring_t *r)
{
    return (uint16_t)(r->head - r->tail);
}

static inline size_t byte_ring_free(const byte_ring_t *r)
{
    return BYTE_RING_SIZE - byte_ring_used(r);
}

/* Yer yoksa hiçbir şey yazmaz ve 0 döndürür; çerçeveler yarım kalmaz. */
static inline size_t byte_ring_write(byte_ring_t *r, const uint8_t *in, size_t length)
{
    uint16_t head = r->head;
    if (length > byte_ring_free(r)) {
        return 0;
    }
    for (size_t i = 0; i < length; i++) {
        r->data[head & (BYTE_RING_SIZE - 1u)] = in[i];
        head++;
    }
    r->head = head;
    return length;
}

static inline size_t byte_ring_read(byte_ring_t *r, uint8_t *out, size_t capacity)
{
    uint16_t tail = r->tail;
    size_t count = byte_ring_used(r);
    if (count > capacity) {
        count = capacity;
    }
    for (size_t i = 0; i < count; i++) {
        out[i] = r->data[tail & (BYTE_RING_SIZE - 1u)];
        tail++;
    }
    r->tail = tail;
    return count;
}

#endif
