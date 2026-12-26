/**
 * @file main.c
 * @brief 600V FSEC / FSG SiC MOSFET PMSM Motor Controller — Multi-Rate Entry Point.
 *
 * Execution Tiers:
 *   - Tier 0 (<50 ns - 1.1 us): Hardware TZ1 & CMPSS1-4 One-Shot Trip (Zero CPU)
 *   - Tier 1 (20 kHz ISR):      Simultaneous ADC -> Fast Faults -> PosEst -> FOC/SVPWM -> ePWM1-3
 *   - Tier 2 (1 kHz ISR):       Safety State Machine -> Thermal Derating -> MTPA/FW Ref
 *   - Tier 3 (Background):      CAN 2.0B RX/TX, TPS3851-Q1 Window Watchdog Pet, Telemetry
 */

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include "config/inverter_config.h"
#include "config/motor_params.h"
#include "bsp/board_init.h"
#include "hal/hal_inverter.h"
#include "motor_ctrl/foc_math.h"
#include "safety/safety_sm.h"
#include "comms/can_protocol.h"

#ifdef __TMS320C2000__
#include "driverlib.h"
#endif

/* ============================================================================
 * Global Shared Real-Time Control State
 * ============================================================================ */
static FocCtrl_t      g_foc;
static PosEstimator_t g_pos;
static SafetySm_t     g_safety;

static float    g_iu_offset_cnt = LEM_MIDPOINT_COUNTS;
static float    g_iv_offset_cnt = LEM_MIDPOINT_COUNTS;
static float    g_iw_offset_cnt = LEM_MIDPOINT_COUNTS;
static uint32_t g_cal_accum_u   = 0UL;
static uint32_t g_cal_accum_v   = 0UL;
static uint32_t g_cal_accum_w   = 0UL;
static uint16_t g_cal_count     = 0U;

static volatile float    g_meas_vdc_v      = 0.0f;
static volatile float    g_meas_v12_v      = 12.0f;
static volatile float    g_meas_temp_sic   = 25.0f;
static volatile float    g_meas_temp_mot   = 25.0f;
static volatile float    g_meas_temp_brd   = 25.0f;
static volatile float    g_derate_factor   = 1.0f;
static volatile uint32_t g_tick_1ms        = 0UL;
static volatile float    g_vf_freq_cmd_hz  = 15.0f; /* Stage-A open-loop test frequency */

/* Simple 10k NTC B=3950 Steinhart-Hart approximation from 12-bit ADC (pull-up to VREFHI) */
static float ntc_adc_to_c(uint16_t raw)
{
    if (raw < 20U)   return 150.0f; /* Shorted NTC -> hot fault */
    if (raw > 4075U) return -40.0f; /* Open NTC */
    float r_ratio = (float)raw / (4095.0f - (float)raw); /* R_ntc / R_bias (10k) */
    float inv_t = (1.0f / 298.15f) + (logf(r_ratio) / 3950.0f);
    return (1.0f / inv_t) - 273.15f;
}

/* ============================================================================
 * Tier 1: Fast FOC ISR (20 kHz, Triggered by ADCA EOC2 <- ePWM1 SOCA)
 * ============================================================================ */
#ifdef __TMS320C2000__
__interrupt void adca1_foc_isr(void)
#else
void adca1_foc_isr(void)
#endif
{
    HalAdcRaw_t adc;
    HAL_ReadAdcRaw(&adc);

    /* Convert raw ADC counts using LTspice-verified front-end calibration */
    float iu = ((float)adc.raw_iu - g_iu_offset_cnt) * LEM_AMPS_PER_COUNT;
    float iv = ((float)adc.raw_iv - g_iv_offset_cnt) * LEM_AMPS_PER_COUNT;
    float iw = ((float)adc.raw_iw - g_iw_offset_cnt) * LEM_AMPS_PER_COUNT;
    float vdc = (float)adc.raw_vdc * VDC_VOLTS_PER_COUNT;

    g_meas_vdc_v    = 0.15f * vdc + 0.85f * g_meas_vdc_v;
    g_meas_v12_v    = 0.05f * ((float)adc.raw_v12 * V12_VOLTS_PER_COUNT) + 0.95f * g_meas_v12_v;
    g_meas_temp_mot = 0.02f * ntc_adc_to_c(adc.raw_temp_motor) + 0.98f * g_meas_temp_mot;
    g_meas_temp_brd = 0.02f * ntc_adc_to_c(adc.raw_temp_board) + 0.98f * g_meas_temp_brd;

    /* Startup zero-current LEM offset calibration (PWM guaranteed OFF) */
    if (g_safety.state == INV_STATE_OFFSET_CAL && !g_safety.offset_cal_done) {
        g_cal_accum_u += adc.raw_iu;
        g_cal_accum_v += adc.raw_iv;
        g_cal_accum_w += adc.raw_iw;
        g_cal_count++;
        if (g_cal_count >= OFFSET_CAL_SAMPLES) {
            g_iu_offset_cnt = (float)g_cal_accum_u / (float)OFFSET_CAL_SAMPLES;
            g_iv_offset_cnt = (float)g_cal_accum_v / (float)OFFSET_CAL_SAMPLES;
            g_iw_offset_cnt = (float)g_cal_accum_w / (float)OFFSET_CAL_SAMPLES;
            if ((fabsf(g_iu_offset_cnt - LEM_MIDPOINT_COUNTS) > OFFSET_CAL_MAX_DEV_COUNTS) ||
                (fabsf(g_iv_offset_cnt - LEM_MIDPOINT_COUNTS) > OFFSET_CAL_MAX_DEV_COUNTS) ||
                (fabsf(g_iw_offset_cnt - LEM_MIDPOINT_COUNTS) > OFFSET_CAL_MAX_DEV_COUNTS)) {
                g_safety.fault_flags |= FLT_OFFSET_CAL_BAD;
                g_safety.state        = INV_STATE_FAULT;
            }
            g_safety.offset_cal_done = true;
        }
    }

    /* Update rotor position & speed estimator */
    HalSafetyStatus_t hs;
    HAL_ReadSafetyStatus(&hs);
#if POS_SENSOR_IS_RESOLVER
    PosEst_UpdateResolver(&g_pos, HAL_ReadResolverRaw16(), hs.resolver_flt_active, FOC_TS_SEC);
#else
    PosEst_UpdateHall(&g_pos, HAL_ReadHallState(), FOC_TS_SEC);
#endif

    /* Fast Tier-1 protection check */
    if (SafetySM_FastCheck(&g_safety, iu, iv, iw, vdc, hs.tz1_hw_flt_active)) {
        HAL_ForcePwmTripOff();
        FOC_Reset(&g_foc);
    } else if (g_safety.pwm_allowed) {
#if CTRL_MODE_OPEN_LOOP_VF
        FOC_StepOpenLoopVf(&g_foc, g_vf_freq_cmd_hz, g_meas_vdc_v, FOC_TS_SEC);
#else
        FOC_StepClosedLoop(&g_foc, iu, iv, iw, g_meas_vdc_v,
                           g_pos.theta_e_rad, g_pos.omega_e_rad_s, FOC_TS_SEC);
#endif
        HAL_SetPwmDuties(g_foc.duty.da, g_foc.duty.db, g_foc.duty.dc);
    } else {
        HAL_ForcePwmTripOff();
        FOC_Reset(&g_foc);
    }

    /* Output normalized Iq & electrical angle to TP101/TP102 oscilloscope DACs */
    HAL_WriteDebugDacs(0.5f + g_foc.i_dq_meas.q / (2.0f * g_foc.motor.i_peak_max_a),
                       g_pos.theta_e_rad / FOC_TWO_PI);

#ifdef __TMS320C2000__
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
#endif
}

/* ============================================================================
 * Tier 2: Medium Loop ISR (1 kHz, CPU Timer 0) — Safety SM, Derating, MTPA
 * ============================================================================ */
#ifdef __TMS320C2000__
__interrupt void cpu_timer0_1khz_isr(void)
#else
void cpu_timer0_1khz_isr(void)
#endif
{
    g_tick_1ms++;
    g_meas_temp_sic = 0.10f * HAL_ReadSicHeatsinkTempC() + 0.90f * g_meas_temp_sic;

    SafetyInputs_t sin;
    HAL_ReadSafetyStatus(&sin.hw);
    sin.vdc_v          = g_meas_vdc_v;
    sin.v12_v          = g_meas_v12_v;
    sin.temp_sic_c     = g_meas_temp_sic;
    sin.temp_motor_c   = g_meas_temp_mot;
    sin.temp_board_c   = g_meas_temp_brd;
    sin.pos_sensor_flt = g_pos.sensor_fault;

    bool was_allowed = g_safety.pwm_allowed;
    SafetySM_Step1kHz(&g_safety, &sin);

    if (g_safety.pulse_hw_latch_rst) {
        HAL_PulseSafetyLatchReset();
    }
    if (g_safety.pwm_allowed && !was_allowed) {
        FOC_Reset(&g_foc);
        HAL_EnablePwmOutputs();
    } else if (!g_safety.pwm_allowed && was_allowed) {
        HAL_ForcePwmTripOff();
    }

    g_derate_factor = FOC_ComputeThermalDerate(g_meas_temp_sic, g_meas_temp_mot);
    if (g_safety.pwm_allowed) {
        g_foc.i_dq_ref = FOC_TorqueToMtpaRef(&g_foc.motor, g_safety.vcu_torque_cmd_nm,
                                             g_meas_vdc_v, g_pos.omega_e_rad_s, g_derate_factor);
    }

#ifdef __TMS320C2000__
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
#endif
}

/* ============================================================================
 * Tier 3: Background Main Loop (CAN 2.0B, Window Watchdog Pet, Telemetry)
 * ============================================================================ */
#ifndef UNIT_TEST_BUILD
int main(void)
{
    BSP_InitAll();

    MotorParams_t motor = MotorParams_GetActive();
    FOC_Init(&g_foc, &motor);
    PosEst_Init(&g_pos, (POS_SENSOR_IS_RESOLVER != 0), motor.pole_pairs, 0.0f);
    SafetySM_Init(&g_safety);

#ifdef __TMS320C2000__
    Interrupt_register(INT_ADCA1, &adca1_foc_isr);
    Interrupt_register(INT_TIMER0, &cpu_timer0_1khz_isr);
    Interrupt_enable(INT_ADCA1);
    Interrupt_enable(INT_TIMER0);
    EINT;
    ERTM;
#endif

    uint32_t last_wdt_ms   = 0UL;
    uint32_t last_tx10_ms  = 0UL;
    uint32_t last_tx20_ms  = 0UL;
    uint32_t last_tx100_ms = 0UL;

    for (;;) {
        uint32_t now = g_tick_1ms;

        /* 1. Poll Classic CAN 2.0B VCU command (0x201) */
        uint32_t rx_id = 0UL;
        uint8_t  rx_buf[8];
        uint8_t  rx_dlc = 0U;
        if (HAL_CanReadRxFrame(&rx_id, rx_buf, &rx_dlc) && (rx_id == CAN_ID_VCU_CMD) && (rx_dlc == 8U)) {
            CanVcuCmd_t cmd;
            if (CAN_UnpackVcuCmd(rx_buf, &cmd)) {
                float t_signed = cmd.direction_rev ? -fabsf(cmd.torque_cmd_nm) : cmd.torque_cmd_nm;
                SafetySM_FeedVcuCmd(&g_safety, t_signed, cmd.enable_req, cmd.fault_clear_req);
            }
        }

        /* 2. Pet TPS3851-Q1 automotive window watchdog every 5 ms (200 Hz toggle) */
        if ((now - last_wdt_ms) >= 5UL) {
            last_wdt_ms = now;
            HAL_ToggleWatchdogKick();
        }

        /* 3. Transmit CAN Status 1 (0x210) @ 100 Hz */
        if ((now - last_tx10_ms) >= 10UL) {
            last_tx10_ms = now;
            uint8_t tx[8];
            CanInvStatus1_t s1 = {
                (uint8_t)g_safety.state,
                (uint16_t)(g_safety.fault_flags & 0xFFFFUL),
                g_meas_vdc_v,
                g_foc.torque_est_nm,
                (int16_t)g_pos.speed_rpm
            };
            CAN_PackStatus1(&s1, tx);
            HAL_CanSendTxFrame(2U, CAN_ID_INV_STATUS_1, tx, 8U);
        }

        /* 4. Transmit CAN Status 2 (0x211) @ 50 Hz */
        if ((now - last_tx20_ms) >= 20UL) {
            last_tx20_ms = now;
            uint8_t tx[8];
            CanInvStatus2_t s2 = {
                g_foc.i_dq_meas.d,
                g_foc.i_dq_meas.q,
                g_foc.i_rms_a,
                g_foc.duty.mod_index * 100.0f
            };
            CAN_PackStatus2(&s2, tx);
            HAL_CanSendTxFrame(3U, CAN_ID_INV_STATUS_2, tx, 8U);
        }

        /* 5. Transmit CAN Temps & High Fault Word (0x212) @ 10 Hz */
        if ((now - last_tx100_ms) >= 100UL) {
            last_tx100_ms = now;
            uint8_t tx[8];
            CanInvTempsFault_t s3 = {
                g_meas_temp_sic,
                g_meas_temp_mot,
                g_meas_temp_brd,
                g_meas_v12_v,
                (uint16_t)((g_safety.fault_flags >> 16U) & 0xFFFFUL),
                g_derate_factor * 100.0f
            };
            CAN_PackTempsFault(&s3, tx);
            HAL_CanSendTxFrame(4U, CAN_ID_INV_TEMPS_FAULT, tx, 8U);
        }
    }
}
#endif /* UNIT_TEST_BUILD */
