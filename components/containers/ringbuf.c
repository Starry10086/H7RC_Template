#include "components/containers/ringbuf.h"
#include <string.h>

static inline uint32_t rb_calc_used(uint32_t h, uint32_t t, uint32_t size2) {
    return (h >= t) ? (h - t) : (size2 + h - t);
}

static inline uint32_t rb_advance(uint32_t idx, uint32_t len, uint32_t size2) {
    uint32_t rem = size2 - idx;
    return (len >= rem) ? (len - rem) : (idx + len);
}

static inline void rb_copy_in(RingBuf_t* rb, uint32_t h, const uint8_t* data, uint32_t len) {
    uint32_t phy_h = (h >= rb->size) ? (h - rb->size) : h;
    uint32_t first_part = rb->size - phy_h;

    if (len <= first_part) {
        memcpy(&rb->buf[phy_h], data, len);
    } else {
        memcpy(&rb->buf[phy_h], data, first_part);
        memcpy(&rb->buf[0], data + first_part, len - first_part);
    }
}

static inline void rb_copy_out(const RingBuf_t* rb, uint32_t t, uint8_t* out, uint32_t len) {
    uint32_t phy_t = (t >= rb->size) ? (t - rb->size) : t;
    uint32_t first_part = rb->size - phy_t;

    if (len <= first_part) {
        memcpy(out, &rb->buf[phy_t], len);
    } else {
        memcpy(out, &rb->buf[phy_t], first_part);
        memcpy(out + first_part, &rb->buf[0], len - first_part);
    }
}

bool RingBuf_Init(RingBuf_t* rb, uint8_t* pool, uint32_t size) {
    if (rb == NULL || pool == NULL || size == 0U || size > (UINT32_MAX / 2U)) {
        return false;
    }

    rb->buf = pool;
    rb->size = size;
    rb->size2 = size * 2U;
    atomic_init(&rb->head, 0U);
    atomic_init(&rb->tail, 0U);
    return true;
}

uint32_t RingBuf_Put(RingBuf_t* rb, const uint8_t* data, uint32_t len) {
    if (rb == NULL || data == NULL || len == 0U) {
        return 0U;
    }

    uint32_t h = atomic_load_explicit(&rb->head, memory_order_relaxed);
    uint32_t t = atomic_load_explicit(&rb->tail, memory_order_acquire);

    uint32_t free_space = rb->size - rb_calc_used(h, t, rb->size2);
    if (len > free_space) {
        len = free_space;
    }
    if (len == 0U) {
        return 0U;
    }

    rb_copy_in(rb, h, data, len);
    atomic_store_explicit(&rb->head, rb_advance(h, len, rb->size2), memory_order_release);
    return len;
}

bool RingBuf_PutExact(RingBuf_t* rb, const uint8_t* data, uint32_t len) {
    if (rb == NULL || data == NULL || len == 0U) {
        return false;
    }

    uint32_t h = atomic_load_explicit(&rb->head, memory_order_relaxed);
    uint32_t t = atomic_load_explicit(&rb->tail, memory_order_acquire);

    uint32_t free_space = rb->size - rb_calc_used(h, t, rb->size2);
    if (len > free_space) {
        return false;
    }

    rb_copy_in(rb, h, data, len);
    atomic_store_explicit(&rb->head, rb_advance(h, len, rb->size2), memory_order_release);
    return true;
}

uint32_t RingBuf_Read(RingBuf_t* rb, uint8_t* out, uint32_t len) {
    if (rb == NULL || out == NULL || len == 0U) {
        return 0U;
    }

    uint32_t h = atomic_load_explicit(&rb->head, memory_order_acquire);
    uint32_t t = atomic_load_explicit(&rb->tail, memory_order_relaxed);

    uint32_t used = rb_calc_used(h, t, rb->size2);
    if (len > used) {
        len = used;
    }
    if (len == 0U) {
        return 0U;
    }

    rb_copy_out(rb, t, out, len);
    atomic_store_explicit(&rb->tail, rb_advance(t, len, rb->size2), memory_order_release);
    return len;
}

bool RingBuf_ReadExact(RingBuf_t* rb, uint8_t* out, uint32_t len) {
    if (rb == NULL || out == NULL || len == 0U) {
        return false;
    }

    uint32_t h = atomic_load_explicit(&rb->head, memory_order_acquire);
    uint32_t t = atomic_load_explicit(&rb->tail, memory_order_relaxed);

    if (rb_calc_used(h, t, rb->size2) < len) {
        return false;
    }

    rb_copy_out(rb, t, out, len);
    atomic_store_explicit(&rb->tail, rb_advance(t, len, rb->size2), memory_order_release);
    return true;
}

uint32_t RingBuf_Peek(RingBuf_t* rb, uint8_t* out, uint32_t len) {
    if (rb == NULL || out == NULL || len == 0U) {
        return 0U;
    }

    uint32_t h = atomic_load_explicit(&rb->head, memory_order_acquire);
    uint32_t t = atomic_load_explicit(&rb->tail, memory_order_relaxed);

    uint32_t used = rb_calc_used(h, t, rb->size2);
    if (len > used) {
        len = used;
    }
    if (len == 0U) {
        return 0U;
    }

    rb_copy_out(rb, t, out, len);
    return len;
}

uint32_t RingBuf_Used(const RingBuf_t* rb) {
    if (rb == NULL) {
        return 0U;
    }
    uint32_t h = atomic_load_explicit(&rb->head, memory_order_acquire);
    uint32_t t = atomic_load_explicit(&rb->tail, memory_order_acquire);
    return rb_calc_used(h, t, rb->size2);
}

uint32_t RingBuf_Free(const RingBuf_t* rb) {
    if (rb == NULL) {
        return 0U;
    }
    return rb->size - RingBuf_Used(rb);
}

// 只能在消费者侧调用（不可与 RingBuf_Read 并发），可与生产者中断安全并发
void RingBuf_Clear(RingBuf_t* rb) {
    if (rb == NULL) {
        return;
    }
    uint32_t h = atomic_load_explicit(&rb->head, memory_order_acquire);
    atomic_store_explicit(&rb->tail, h, memory_order_release);
}
