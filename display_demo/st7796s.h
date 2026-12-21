#ifndef DISPLAY_DEMO_ST7796S_H
#define DISPLAY_DEMO_ST7796S_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t digits[12]; /* Four ordered groups, with numeric digits 1 through 6. */
    uint16_t correct_pick_count,correct_place_count;
    bool task_valid; /* False displays an empty task code. */
} St7796sMatch;

bool St7796s_Init(void);
bool St7796s_Show(const St7796sMatch *match);
#endif
