#include "stm32f4xx_hal.h"
#include "st7796s.h"

/* Display bench image. HAL uses the reset HSI clock and SysTick. */
void SysTick_Handler(void) { HAL_IncTick(); }
void _init(void) {}
void _fini(void) {}

/* Available to the debugger after successful host-side SPI writes. */
volatile bool g_display_spi_ok;

int main(void) {
    HAL_Init();
    const St7796sMatch example={
        .digits={4,5,2,3,2,1,2,5,4,3,1,2},
        .correct_pick_count=10,
        .correct_place_count=11,
        .task_valid=true
    };

    while(!g_display_spi_ok) {
        g_display_spi_ok=St7796s_Init() && St7796s_Show(&example);
        if(!g_display_spi_ok) HAL_Delay(1000);
    }
    for(;;) __WFI();
}
