#include "ring_buffer.h"

void rb_init(ring_buffer_t *rb) {
    if (rb == NULL) return;
    rb->head = 0U;
    rb->tail = 0U;
}

size_t rb_push_block(ring_buffer_t *rb, const uint8_t *data, size_t len) {
    if (rb == NULL || data == NULL) return 0U;
    size_t pushed = 0U;
    for (size_t i = 0; i < len; i++) {
        uint16_t next_head = (uint16_t)((rb->head + 1U) % RB_CAPACITY);
        if (next_head == rb->tail) {
            break; /* 队列满，保护旧帧不被踩踏 */
        }
        rb->buf[rb->head] = data[i];
        rb->head = next_head;
        pushed++;
    }
    return pushed;
}

int rb_pop_byte(ring_buffer_t *rb, uint8_t *out) {
    if (rb == NULL || out == NULL || rb->head == rb->tail) {
        return -1;
    }
    *out = rb->buf[rb->tail];
    rb->tail = (uint16_t)((rb->tail + 1U) % RB_CAPACITY);
    return 0;
}
