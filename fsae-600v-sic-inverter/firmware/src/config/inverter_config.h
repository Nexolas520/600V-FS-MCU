/**
 * @file inverter_config.h
 * @brief Master compile-time configuration and hardware calibration constants
 *        for the 600V FSEC / FSG SiC MOSFET PMSM Motor Controller.
 *
 * Every analog gain, ADC channel, and PWM timing constant matches the verified
 * Step 1-3 hardware deliverables:
 *   - MATLAB R2026a sizing:   simulation/matlab/step1_inverter_sizing.m
 *   - LTspice DPT & DESAT:    simulation/ltspice/01_sic_halfbridge_dpt.cir, 02_ucc21750_desat_sto.cir
 *   - LTspice HV Vdc sense:   simulation/ltspice/03_amc1311_hv_vsense.cir
 *   - LTspice LEM scaling:    simulation/ltspice/04_lem_current_scaling.cir
 *   - KiCad 10.0 schematics:  hardware/kicad/{power_stage,gate_driver,control}_board/
 */

#ifndef INVERTER_CONFIG_H
#define INVERTER_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * 1. Dual-Stage Target Motor & Board Profile Selection
 *    Override via compiler flags (-DTARGET_PROFILE_EMRAX208_HV, etc.)
 * ============================================================================ */
#if !defined(TARGET_PROFILE_QS20KW_DEMO) && !defined(TARGET_PROFILE_EMRAX208_HV)
  #define TARGET_PROFILE_QS20KW_DEMO    1
#endif

#if !defined(BOARD_LAUNCHXL_F280049C) && !defined(BOARD_CUSTOM_CONTROL_V1)
  #define BOARD_CUSTOM_CONTROL_V1       1
#endif

/* Optional Stage-A open-loop V/f test mode (no position feedback required) */
#ifndef CTRL_MODE_OPEN_LOOP_VF
  #define CTRL_MODE_OPEN_LOOP_VF        0
#endif

/* ============================================================================
 * 2. MCU Clocking & Multi-Rate Scheduler Timing (TMS320F280049CPMS, 20 MHz XTAL)
 * ============================================================================ */
#define SYSCLK_HZ                       (100000000UL)   /* 20 MHz XTAL x 5 PLL = 100 MHz */
#define EPWM_CLK_HZ                     (100000000UL)   /* EPWMCLKDIV = /1               */
#define PWM_FREQ_HZ                     (20000.0f)      /* 20 kHz symmetric SVPWM        */
#define EPWM_TBPRD                      (2500U)         /* 100 MHz / (2 * 20 kHz) = 2500 */
#define FOC_TS_SEC                      (1.0f / PWM_FREQ_HZ) /* 50.0 us fast ISR period  */

/* Dead-band: 500 ns = 50 TBCLK ticks @ 100 MHz (verified in LTspice 01_sic_halfbridge_dpt) */
#define PWM_DEADTIME_NS                 (500.0f)
#define EPWM_DEADBAND_TICKS             (50U)

#define MEDIUM_LOOP_HZ                  (1000U)         /* 1 kHz Tier-2 safety/MTPA loop */
#define MEDIUM_LOOP_TS_SEC              (0.001f)
#define CAN_RX_TIMEOUT_MS               (200U)          /* FSEC/FSG VCU heartbeat timeout */

/* ============================================================================
 * 3. Precision Analog Front-End Calibration (REF3430-Q1 VREFHI = 3.000 V, 12-bit)
 * ============================================================================ */
#define ADC_VREFHI_V                    (3.000f)
#define ADC_FULL_SCALE_COUNTS           (4095.0f)
#define ADC_VOLTS_PER_COUNT             (ADC_VREFHI_V / ADC_FULL_SCALE_COUNTS)

/*
 * LEM HO 200-S-0100 + TLV9061-Q1 Differential Amp (Board 3 Sheet 5):
 *   LEM sensitivity = 4.00 mV/A, Diff amp gain = 12.0k / 20.0k = 0.600 V/V
 *   Effective ADC sensitivity = 2.40 mV/A -> 416.6667 A/V, centered at +1.500 V
 *   LTspice verified: -500 A -> 0.3000 V, 0 A -> 1.5000 V, +500 A -> 2.7000 V
 */
#define LEM_MIDPOINT_V                  (1.500f)
#define LEM_MIDPOINT_COUNTS             (2047.5f)
#define LEM_SENS_V_PER_A                (0.00240f)
#define LEM_AMPS_PER_VOLT               (1.0f / LEM_SENS_V_PER_A) /* 416.6667 A/V */
#define LEM_AMPS_PER_COUNT              (ADC_VOLTS_PER_COUNT * LEM_AMPS_PER_VOLT)

/*
 * Isolated HV DC-Link Voltage Sense (Board 2 Sheet 5):
 *   4x 220k / 2.70k divider (k = 0.003059) -> AMC1311-Q1 (G=1.0) -> OPA365 (G=1.500)
 *   LTspice verified: 120 V -> 0.551 V, 550 V -> 2.523 V, 600 V -> 2.753 V, 650 V -> 2.982 V
 */
#define VDC_SENS_V_PER_V                (0.0045882f)
#define VDC_VOLTS_PER_ADC_V             (1.0f / VDC_SENS_V_PER_V) /* 217.95 V/V */
#define VDC_VOLTS_PER_COUNT             (ADC_VOLTS_PER_COUNT * VDC_VOLTS_PER_ADC_V)

/* 12V Automotive GLV Monitor (Board 3 Sheet 2: 90.9k / 10.0k divider) */
#define V12_DIV_GAIN                    (10.09f)
#define V12_VOLTS_PER_COUNT             (ADC_VOLTS_PER_COUNT * V12_DIV_GAIN)

/* ============================================================================
 * 4. Operating-Point Protection Limits & CMPSS Hardware DAC Thresholds
 * ============================================================================ */
#if defined(TARGET_PROFILE_EMRAX208_HV)
  #define POS_SENSOR_IS_RESOLVER        (1)
  #define VDC_NOMINAL_V                 (550.0f)
  #define VDC_UVLO_READY_V              (300.0f)
  #define VDC_OVP_SW_V                  (620.0f)
  #define VDC_OVP_CMPSS_V               (640.0f)
  #define I_PHASE_OCP_SW_A              (360.0f)
  #define I_PHASE_OCP_CMPSS_A           (420.0f)
  #define I_KIRCHHOFF_ERR_MAX_A         (35.0f)
#else /* TARGET_PROFILE_QS20KW_DEMO */
  #define POS_SENSOR_IS_RESOLVER        (0)
  #define VDC_NOMINAL_V                 (120.0f)
  #define VDC_UVLO_READY_V              (75.0f)
  #define VDC_OVP_SW_V                  (220.0f)
  #define VDC_OVP_CMPSS_V               (240.0f)
  #define I_PHASE_OCP_SW_A              (260.0f)
  #define I_PHASE_OCP_CMPSS_A           (300.0f)
  #define I_KIRCHHOFF_ERR_MAX_A         (25.0f)
#endif

/* 12-bit CMPSS DAC register values (0..4095 across 0..3.000V VREFHI) */
#define CMPSS_I_DELTA_COUNTS            ((uint16_t)(I_PHASE_OCP_CMPSS_A / LEM_AMPS_PER_COUNT))
#define CMPSS_I_HIGH_DACVAL             ((uint16_t)(2048U + CMPSS_I_DELTA_COUNTS))
#define CMPSS_I_LOW_DACVAL              ((uint16_t)(2048U - CMPSS_I_DELTA_COUNTS))
#define CMPSS_VDC_OVP_DACVAL            ((uint16_t)(VDC_OVP_CMPSS_V / VDC_VOLTS_PER_COUNT))

/* Thermal Protection & Linear Derating Envelope (Deg C) */
#define TEMP_SIC_DERATE_START_C         (110.0f)
#define TEMP_SIC_FAULT_C                (135.0f)
#define TEMP_MOTOR_DERATE_START_C       (105.0f)
#define TEMP_MOTOR_FAULT_C              (130.0f)
#define TEMP_BOARD_FAULT_C              (85.0f)
#define V12_GLV_MIN_V                   (9.5f)
#define V12_GLV_MAX_V                   (16.5f)

/* Current-sensor startup zero-offset calibration */
#define OFFSET_CAL_SAMPLES              (1024U)
#define OFFSET_CAL_MAX_DEV_COUNTS       (140.0f) /* ~100 mV max acceptable LEM zero shift */

/* Classic CAN 2.0B Bus Speed */
#define CAN_BITRATE_BPS                 (500000UL)

#endif /* INVERTER_CONFIG_H */
