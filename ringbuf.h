#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifndef RB_FRAME_SAMPLES
#define RB_FRAME_SAMPLES 256   
#endif

#ifndef RB_CAP
#define RB_CAP 8               
#endif

typedef struct {
    int16_t  samples[RB_FRAME_SAMPLES];
    uint32_t seq;              
} frame_t;

typedef struct {
    frame_t  buf[RB_CAP];
    int      cap;              
    int      rd;               
    int      wr;               
    int      count;            
    int      min_count;        
    int      max_count;        
    uint64_t pushes;
    uint64_t pops;
    uint64_t drops;            
} ringbuf_t;

void rb_init(ringbuf_t *rb);
bool rb_push(ringbuf_t *rb, const frame_t *f); 
bool rb_pop (ringbuf_t *rb, frame_t *out);     
static inline int rb_count(const ringbuf_t *rb) { return rb->count; }
