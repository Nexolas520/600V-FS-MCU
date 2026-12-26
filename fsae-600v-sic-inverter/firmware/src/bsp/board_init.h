/**
 * @file board_init.h
 * @brief TMS320F280049CPMS Board Support Package (BSP) peripheral initialization.
 */

#ifndef BOARD_INIT_H
#define BOARD_INIT_H

#include <stdint.h>

/**
 * @brief Initialize clocks (20 MHz XTAL -> 100 MHz PLL), GPIO pinmux, ePWM1-3,
 *        simultaneous ADC-A/B/C, CMPSS1-4 window trips, eQEP1/eCAP, SPI-A, CAN-A,
 *        SCI-A, buffered DAC-A/B, and 1 kHz CPU Timer0.
 *
 * Guarantees safe power-up state:
 *   - DRV_EN_CMD = 0, SAFE_LATCH_RST = 0, DISCH_CMD = 0
 *   - ePWM1-3 initially tripped via software one-shot TZ force until safety SM arms
 *   - Clears GPAAMSEL on GPIO22 (WDT_WDI) and GPIO23 (DISCH_CMD) per SPRS945H
 */
void BSP_InitAll(void);

#endif /* BOARD_INIT_H */
