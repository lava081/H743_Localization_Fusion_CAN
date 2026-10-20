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
/* Correct a continuous prediction once per admitted observation. */
void fusion_aiding_correct(uint8_t level, float elapsed_s, float east, float north,
                           float *prediction_east, float *prediction_north);
#endif
