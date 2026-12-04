#include "ring_buffer.h"
#include "esp_attr.h"
#include <stddef.h>

void RingBuffer_Init(RingBuffer_t *rb)
{
    if (!rb) return;
    rb->head = 0;
    rb->tail = 0;
}

bool RingBuffer_Put(RingBuffer_t *rb, uint8_t byte)
{
    if (!rb) return false;
    uint16_t next_head = (uint16_t)((rb->head + 1U) % RING_BUFFER_SIZE);
    if (next_head == rb->tail) return false; /* Buffer lleno */

    rb->buffer[rb->head] = byte;
    rb->head = next_head;
    return true;
}

bool RingBuffer_Get(RingBuffer_t *rb, uint8_t *byte)
{
    if (!rb || !byte || rb->head == rb->tail) return false; /* Buffer vacío */

    *byte = rb->buffer[rb->tail];
    rb->tail = (uint16_t)((rb->tail + 1U) % RING_BUFFER_SIZE);
    return true;
}

uint16_t RingBuffer_Available(const RingBuffer_t *rb)
{
    if (!rb) return 0;
    if (rb->head >= rb->tail) return (uint16_t)(rb->head - rb->tail);
    return (uint16_t)(RING_BUFFER_SIZE - rb->tail + rb->head);
}

void JitterRB_Init(JitterRingBuffer_t *rb)
{
    if (!rb) return;
    rb->head = 0;
    rb->tail = 0;
    rb->total_pushed = 0;
    rb->total_popped = 0;
    rb->overruns = 0;
}

bool IRAM_ATTR JitterRB_PushISR(JitterRingBuffer_t *rb, int32_t jitter_ns)
{
    if (!rb) return false;

    /* Enmascarado rápido potencia de 2 dentro de la ISR */
    uint32_t next_head = (rb->head + 1U) & JITTER_RB_MASK;
    if (next_head == rb->tail) {
        rb->overruns++;
        return false;
    }

    rb->samples[rb->head] = jitter_ns;
    rb->head = next_head;
    rb->total_pushed++;
    return true;
}

bool JitterRB_Pop(JitterRingBuffer_t *rb, int32_t *out_jitter_ns)
{
    if (!rb || !out_jitter_ns || rb->head == rb->tail) return false;

    *out_jitter_ns = rb->samples[rb->tail];
    rb->tail = (rb->tail + 1U) & JITTER_RB_MASK;
    rb->total_popped++;
    return true;
}

void JitterRB_GetStats(const JitterRingBuffer_t *rb, JitterRBStats_t *out_stats)
{
    if (!rb || !out_stats) return;
    uint32_t used = (rb->head - rb->tail) & JITTER_RB_MASK;
    out_stats->capacity = JITTER_RB_CAPACITY - 1U;
    out_stats->used = used;
    out_stats->free = (JITTER_RB_CAPACITY - 1U) - used;
    out_stats->total_pushed = rb->total_pushed;
    out_stats->total_popped = rb->total_popped;
    out_stats->overruns = rb->overruns;
}
