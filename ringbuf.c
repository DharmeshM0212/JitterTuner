#include "ringbuf.h"

void rb_init(ringbuf_t *rb) {
    rb->cap = RB_CAP;
    rb->rd = 0;
    rb->wr = 0;
    rb->count = 0;
    rb->min_count = RB_CAP;  
    rb->max_count = 0;
    rb->pushes = 0;
    rb->pops = 0;
    rb->drops = 0;
}

bool rb_push(ringbuf_t *rb, const frame_t *f) {
    if (rb->count == rb->cap) { rb->drops++; return false; }
    rb->buf[rb->wr] = *f;
    rb->wr = (rb->wr + 1) % rb->cap;
    rb->count++;
    if (rb->count > rb->max_count) rb->max_count = rb->count;
    rb->pushes++;
    return true;
}

bool rb_pop(ringbuf_t *rb, frame_t *out) {
    if (rb->count == 0) { return false; }
    *out = rb->buf[rb->rd];
    rb->rd = (rb->rd + 1) % rb->cap;
    rb->count--;
    if (rb->count < rb->min_count) rb->min_count = rb->count;
    rb->pops++;
    return true;
}
