#ifndef RINGBUF_H
#define RINGBUF_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
    #include <atomic>
    typedef std::atomic<uint32_t> rb_atomic_u32_t;
    static_assert(sizeof(rb_atomic_u32_t) == sizeof(uint32_t),
                  "atomic uint32_t size mismatch");
    static_assert(alignof(rb_atomic_u32_t) == alignof(uint32_t),
                  "atomic uint32_t alignment mismatch");
#else
    #include <stdatomic.h>
    typedef _Atomic uint32_t rb_atomic_u32_t;
    _Static_assert(sizeof(rb_atomic_u32_t) == sizeof(uint32_t),
                   "atomic uint32_t size mismatch");
    _Static_assert(_Alignof(rb_atomic_u32_t) == _Alignof(uint32_t),
                   "atomic uint32_t alignment mismatch");
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t* buf;
    uint32_t size;
    uint32_t size2;
    rb_atomic_u32_t head;
    rb_atomic_u32_t tail;
} RingBuf_t;

bool     RingBuf_Init(RingBuf_t* rb, uint8_t* pool, uint32_t size);
uint32_t RingBuf_Put(RingBuf_t* rb, const uint8_t* data, uint32_t len);
bool     RingBuf_PutExact(RingBuf_t* rb, const uint8_t* data, uint32_t len);
uint32_t RingBuf_Read(RingBuf_t* rb, uint8_t* out, uint32_t len);
bool     RingBuf_ReadExact(RingBuf_t* rb, uint8_t* out, uint32_t len);
uint32_t RingBuf_Peek(RingBuf_t* rb, uint8_t* out, uint32_t len);
void     RingBuf_Clear(RingBuf_t* rb);
uint32_t RingBuf_Used(const RingBuf_t* rb);
uint32_t RingBuf_Free(const RingBuf_t* rb);

#ifdef __cplusplus
}
#endif

#endif // RINGBUF_H
