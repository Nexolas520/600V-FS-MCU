/**
 * @file board_pinmap.h
 * @brief Locked 64-pin TMS320F280049CPMS GPIO, AIO, ADC & CMPSS Pin Map.
 *
 * Verified 1-to-1 against:
 *   - docs/02_pinmux_and_signals.csv (TI SPRS945H Rev. H, March 2026)
 *   - hardware/kicad/control_board/01_mcu_f280049c.kicad_sch
 */

#ifndef BOARD_PINMAP_H
#define BOARD_PINMAP_H

/* ============================================================================
 * 1. 3-Phase Complementary ePWM Outputs (Board 3 -> SN74HCS541 -> J1 -> Board 2)
 * ============================================================================ */
#define PIN_PWM_UH                      (0U)    /* Pin 52: GPIO0  / EPWM1_A */
#define PIN_PWM_UL                      (1U)    /* Pin 51: GPIO1  / EPWM1_B */
#define PIN_PWM_VH                      (2U)    /* Pin 50: GPIO2  / EPWM2_A */
#define PIN_PWM_VL                      (3U)    /* Pin 49: GPIO3  / EPWM2_B */
#define PIN_PWM_WH                      (4U)    /* Pin 48: GPIO4  / EPWM3_A */
#define PIN_PWM_WL                      (5U)    /* Pin 61: GPIO5  / EPWM3_B */

/* ============================================================================
 * 2. Hardware Safety Interlock, Watchdog & Gate Driver Control
 * ============================================================================ */
#define PIN_TZ_HW_FLT_N                 (10U)   /* Pin 63: GPIO10 / InputXBAR1 -> TZ1 */
#define PIN_DRV_EN_CMD                  (11U)   /* Pin 31: GPIO11 / Out (10k PD)      */
#define PIN_SAFE_LATCH_RST              (12U)   /* Pin 30: GPIO12 / Out (10k PD)      */
#define PIN_WDT_WDI                     (22U)   /* Pin 56: GPIO22 / Out (clear GPAAMSEL) */
#define PIN_DISCH_CMD                   (23U)   /* Pin 54: GPIO23 / Out (clear GPAAMSEL) */
#define PIN_GD_TEMP_APWM                (8U)    /* Pin 47: GPIO8  / InputXBAR4 -> eCAP4  */

/* Slow Active-Low / Status Inputs on Analog I/O (AIO) Digital Channels */
#define PIN_AIO_GD_RDY_ALL              (237U)  /* Pin 12: C0/PGA1_IN  -> AIO237 */
#define PIN_AIO_SDC_SENSE_N             (244U)  /* Pin 13: C2/PGA3_IN  -> AIO244 */
#define PIN_AIO_LEM_OCD_STAT_N          (245U)  /* Pin 19: C3/PGA4_IN  -> AIO245 */
#define PIN_AIO_RES_FLT_N               (242U)  /* Pin 8:  B3/VDAC     -> AIO242 */

/* ============================================================================
 * 3. Dual-Mode Position Interface (Emrax Resolver eQEP1 OR QS Motor 3-Ch Hall)
 * ============================================================================ */
#define PIN_POS_A_HALL_U                (6U)    /* Pin 64: GPIO6  / EQEP1_A or Hall U */
#define PIN_POS_B_HALL_V                (7U)    /* Pin 57: GPIO7  / EQEP1_B or Hall V */
#define PIN_POS_I_HALL_W                (13U)   /* Pin 29: GPIO13 / EQEP1_I or Hall W */
#define PIN_CS_RES_N                    (35U)   /* Pin 39: GPIO35/TDI (freed by cJTAG) */
#define PIN_RES_SAMPLE_N                (37U)   /* Pin 37: GPIO37/TDO (freed by cJTAG) */

/* ============================================================================
 * 4. Shared SPI-A Bus (AD2S1210 Resolver + MB85RS64V SPI FRAM)
 *    NOTE: GPIO18 is X2 (20 MHz XTAL), so SPIA_CLK MUST use GPIO9 (Mux 7)!
 * ============================================================================ */
#define PIN_SPI_CLK                     (9U)    /* Pin 62: GPIO9  / SPIA_CLK (Mux 7) */
#define PIN_SPI_MOSI                    (16U)   /* Pin 33: GPIO16 / SPIA_SIMO (Mux 1)*/
#define PIN_SPI_MISO                    (17U)   /* Pin 34: GPIO17 / SPIA_SOMI (Mux 1)*/
#define PIN_CS_FRAM_N                   (24U)   /* Pin 35: GPIO24 / Boot Pin 1 (10k PU) */

/* ============================================================================
 * 5. Isolated CAN 2.0B (CAN-A) & Debug Telemetry UART (SCI-A)
 * ============================================================================ */
#define PIN_CAN_TX                      (32U)   /* Pin 40: GPIO32 / CANA_TX (Boot Pin 0, 10k PU) */
#define PIN_CAN_RX                      (33U)   /* Pin 32: GPIO33 / CANA_RX */
#define PIN_UART_TX                     (29U)   /* Pin 1:  GPIO29 / SCIA_TX */
#define PIN_UART_RX                     (28U)   /* Pin 2:  GPIO28 / SCIA_RX */

/* ============================================================================
 * 6. Simultaneous 3-Phase ADC & CMPSS Hardware Trip Assignments
 * ============================================================================ */
/* SOC0 (Simultaneous across ADCA, ADCB, ADCC on ePWM1 SOCA at TBCTR=ZERO): */
#define ADC_CH_I_PHASE_U                (2U)    /* Pin 9:  ADCINA2 (CMPSS1_HP0/LP0) */
#define ADC_CH_I_PHASE_V                (2U)    /* Pin 7:  ADCINB2 (CMPSS3_HP0/LP0) */
#define ADC_CH_I_PHASE_W                (1U)    /* Pin 18: ADCINC1 (CMPSS2_HP1/LP1) */
/* SOC1 (High-priority voltage & motor/ambient temperatures): */
#define ADC_CH_VDC_BUS                  (4U)    /* Pin 24: ADCINB4 (CMPSS4_HP0 OVP) */
#define ADC_CH_TEMP_MOTOR               (6U)    /* Pin 6:  ADCINA6                  */
#define ADC_CH_TEMP_BOARD_AMB           (4U)    /* Pin 11: ADCINC4                  */
/* SOC2 (Supply monitors): */
#define ADC_CH_V12_GLV                  (4U)    /* Pin 23: ADCINA4                  */
#define ADC_CH_LEM_VREF_MON             (1U)    /* Pin 25: ADCINB1                  */

#endif /* BOARD_PINMAP_H */
