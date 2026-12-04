#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdint.h>
#include <stdbool.h>

#define RING_BUFFER_SIZE    128U    /* Capacidad FIFO de recepción UART */
#define JITTER_RB_CAPACITY  256U    /* Tamaño potencia de 2 para buffer en ISR */
#define JITTER_RB_MASK      (JITTER_RB_CAPACITY - 1U)

/* Buffer circular de bytes para CLI no bloqueante */
typedef struct {
    uint8_t buffer[RING_BUFFER_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} RingBuffer_t;

/* Buffer circular SPSC para muestras de jitter a 25 kHz (ns) */
typedef struct {
    int32_t samples[JITTER_RB_CAPACITY];
    volatile uint32_t head;
    volatile uint32_t tail;
    volatile uint32_t total_pushed;
    volatile uint32_t total_popped;
    volatile uint32_t overruns;
} JitterRingBuffer_t;

typedef struct {
    uint32_t capacity;
    uint32_t used;
    uint32_t free;
    uint32_t total_pushed;
    uint32_t total_popped;
    uint32_t overruns;
} JitterRBStats_t;

void     RingBuffer_Init(RingBuffer_t *rb);
bool     RingBuffer_Put(RingBuffer_t *rb, uint8_t byte);
bool     RingBuffer_Get(RingBuffer_t *rb, uint8_t *byte);
uint16_t RingBuffer_Available(const RingBuffer_t *rb);

void     JitterRB_Init(JitterRingBuffer_t *rb);
bool     JitterRB_PushISR(JitterRingBuffer_t *rb, int32_t jitter_ns);
bool     JitterRB_Pop(JitterRingBuffer_t *rb, int32_t *out_jitter_ns);
void     JitterRB_GetStats(const JitterRingBuffer_t *rb, JitterRBStats_t *out_stats);

#endif /* RING_BUFFER_H */
