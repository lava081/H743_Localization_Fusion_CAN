#ifndef FUSION_AIDING_H
#define FUSION_AIDING_H
#include "fusion_types.h"
/* Policy levels describe observation use, not a measured accuracy guarantee. */
enum { FUSION_AID_NONE=0, FUSION_AID_WEAK=1, FUSION_AID_NORMAL=2, FUSION_AID_STRONG=3 };
typedef struct {
  uint8_t level, target, promotion_count, seen;
  uint32_t epoch_ms, promotion_ms;
} fusion_aiding_t;
void fusion_aiding_observe(fusion_aiding_t *state, const gnss_sample_t *sample,
                          uint8_t usable, uint8_t initializing);
uint32_t fusion_aiding_interval(uint8_t level);
/* Consume a fresh admitted target in the 100Hz pipeline. At most 10ms of
 * elapsed budget per call; no backlog, age renewal or observation counting. */
void fusion_aiding_correct(uint8_t level, uint32_t elapsed_ms, float east, float north,
                           float *prediction_east, float *prediction_north);
#endif
