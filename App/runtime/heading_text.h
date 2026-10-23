#ifndef HEADING_TEXT_H
#define HEADING_TEXT_H
#include <stddef.h>
#include <stdint.h>
#define HEADING_TEXT_CAPACITY 512U
int heading_text_format(char *line,size_t capacity,uint32_t ts,uint32_t seq,
    float imu,float dual,uint8_t dual_valid,uint8_t dual_carr,uint32_t dual_age,
    float error,float fused,const char *source);
#endif
