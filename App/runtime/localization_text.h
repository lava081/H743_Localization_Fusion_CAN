#ifndef LOCALIZATION_TEXT_H
#define LOCALIZATION_TEXT_H
#include "fusion_output.h"
#include <stddef.h>
void localization_fmt_fixed(char *buf, size_t capacity, double value, int decimals);
int localization_text_format(char *line, size_t capacity, const FusionPose_t *pose,
                             float dual_deg, uint8_t dual_valid, float fused_deg);
#endif
