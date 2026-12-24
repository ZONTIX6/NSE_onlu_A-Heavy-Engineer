#pragma once
#include "main.h"
#include "robot_def.h"
#include <stddef.h>

/* 仅登记已在板级配置为输入、且已核对极性的引脚。空表不会驱动任何电源或伪造许可。
 * 数字输入写法见下方注释。ADC/总线传感器可重载 HeavyHardwareInterlockUpdate。
 */
typedef struct
{
    size_t offset;
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState active;
} InterlockPin;

#define INTERLOCK_PIN(field, port, pin, level) {offsetof(Heavy_Interlock_Input_s, field), port, pin, level}
static const InterlockPin interlock_pins[] = {
    // INTERLOCK_PIN(seat_left, LEFT_GPIO_Port, LEFT_Pin, GPIO_PIN_SET),
    {0, NULL, 0, GPIO_PIN_RESET}
};
#undef INTERLOCK_PIN

static inline void ReadInterlockPins(Heavy_Interlock_Input_s *sample)
{
    for (const InterlockPin *p = interlock_pins; p->port; ++p)
        ((uint8_t *)sample)[p->offset] = HAL_GPIO_ReadPin(p->port, p->pin) == p->active;
}
