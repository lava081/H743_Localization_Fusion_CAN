#ifndef RING_BUFFER_H
#define RING_BUFFER_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef struct { uint8_t *data; size_t capacity; volatile size_t head, tail; } ring_buffer_t;
void ring_buffer_init(ring_buffer_t *rb, uint8_t *storage, size_t capacity);
bool ring_buffer_push(ring_buffer_t *rb, uint8_t value);
bool ring_buffer_pop(ring_buffer_t *rb, uint8_t *value);
size_t ring_buffer_count(const ring_buffer_t *rb);
#endif
