#ifndef NAVIGATION_TEXT_H
#define NAVIGATION_TEXT_H
#include "fusion_pipeline.h"
#include "fusion_output.h"
#include "yb_mra02.h"
#include <stddef.h>
#define NAVIGATION_TEXT_CAPACITY 1024U
int navigation_text_format(char *line,size_t capacity,uint32_t now,
    const fusion_nav_diag_t *nav,const fusion_frame_t *frame,const WheelSpeedData *wheel,
    const FusionPose_t *pose,const yb_mra02_stats_t *imu_stats,uint32_t debug_mask);
#endif
