#include "ring_buffer.h"
void ring_buffer_init(ring_buffer_t *rb,uint8_t *s,size_t c){rb->data=s;rb->capacity=c;rb->head=rb->tail=0U;}
bool ring_buffer_push(ring_buffer_t *rb,uint8_t v){size_t n=(rb->head+1U)%rb->capacity;if(n==rb->tail)return false;rb->data[rb->head]=v;rb->head=n;return true;}
bool ring_buffer_pop(ring_buffer_t *rb,uint8_t *v){if(rb->head==rb->tail)return false;*v=rb->data[rb->tail];rb->tail=(rb->tail+1U)%rb->capacity;return true;}
size_t ring_buffer_count(const ring_buffer_t *rb){return (rb->head+rb->capacity-rb->tail)%rb->capacity;}
