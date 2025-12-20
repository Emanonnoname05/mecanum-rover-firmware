#ifndef ROVER_RING_BUFFER_H
#define ROVER_RING_BUFFER_H

#include <stddef.h>
#include <stdint.h>

#define RB_CAPACITY 512U

/**
 * @brief 单生产者(UART IDLE+DMA 中断) - 单消费者(FreeRTOS 解析任务) 无锁环形队列
 */
typedef struct {
    uint8_t buf[RB_CAPACITY];
    volatile uint16_t head;
    volatile uint16_t tail;
} ring_buffer_t;

void rb_init(ring_buffer_t *rb);
size_t rb_push_block(ring_buffer_t *rb, const uint8_t *data, size_t len);
int rb_pop_byte(ring_buffer_t *rb, uint8_t *out);

#endif /* ROVER_RING_BUFFER_H */
