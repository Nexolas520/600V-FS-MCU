/**
 * @file safety_sm.c
 * @brief Deterministic FSEC / FSG Inverter Safety State Machine implementation.
 */

#include "safety_sm.h"
#include "../config/inverter_config.h"
#include "../motor_ctrl/foc_math.h"
#include <math.h>

static void latch_fault(SafetySm_t *sm, uint32_t bit)
{
    sm->fault_flags |= bit;
    sm->state        = INV_STATE_FAULT;
    sm->pwm_allowed  = false;
}

void SafetySM_Init(SafetySm_t *sm)
{
    sm->state               = INV_STATE_INIT;
    sm->fault_flags         = FLT_NONE;
    sm->can_rx_age_ms       = CAN_RX_TIMEOUT_MS + 1U;
    sm->vcu_enable_req      = false;
    sm->vcu_fault_clear_req = false;
    sm->vcu_torque_cmd_nm   = 0.0f;
    sm->offset_cal_done     = false;
    sm->pwm_allowed         = false;
    sm->pulse_hw_latch_rst  = false;
}

void SafetySM_FeedVcuCmd(SafetySm_t *sm, float torque_nm, bool enable_req, bool fault_clear_req)
{
    sm->vcu_torque_cmd_nm   = torque_nm;
    sm->vcu_enable_req      = enable_req;
    sm->vcu_fault_clear_req = fault_clear_req;
    sm->can_rx_age_ms       = 0U;
}

bool SafetySM_FastCheck(SafetySm_t *sm, float ia, float ib, float ic, float vdc, bool tz1_active)
{
    bool tripped = false;

    if (tz1_active && (sm->state == INV_STATE_RUN)) {
        latch_fault(sm, FLT_HW_TZ1_LATCH);
        tripped = true;
    }
    if ((fabsf(ia) > I_PHASE_OCP_SW_A) || (fabsf(ib) > I_PHASE_OCP_SW_A) || (fabsf(ic) > I_PHASE_OCP_SW_A)) {
        latch_fault(sm, FLT_SW_OCP);
        tripped = true;
    }
    if (FOC_KirchhoffSumErr(ia, ib, ic) > I_KIRCHHOFF_ERR_MAX_A) {
        latch_fault(sm, FLT_KIRCHHOFF_SUM);
        tripped = true;
    }
    if (vdc > VDC_OVP_SW_V) {
        latch_fault(sm, FLT_VDC_OVP);
        tripped = true;
    }
    return tripped;
}

void SafetySM_Step1kHz(SafetySm_t *sm, const SafetyInputs_t *in)
{
    sm->pulse_hw_latch_rst = false;

    if (sm->can_rx_age_ms < 60000UL) {
        sm->can_rx_age_ms++;
    }

    /* Continuous global safety monitors */
    if (in->vdc_v > VDC_OVP_SW_V)             latch_fault(sm, FLT_VDC_OVP);
    if (in->temp_sic_c > TEMP_SIC_FAULT_C)    latch_fault(sm, FLT_TEMP_SIC_OTP);
    if (in->temp_motor_c > TEMP_MOTOR_FAULT_C) latch_fault(sm, FLT_TEMP_MOTOR_OTP);
    if (in->temp_board_c > TEMP_BOARD_FAULT_C) latch_fault(sm, FLT_TEMP_BOARD_OTP);
    if ((in->v12_v < V12_GLV_MIN_V) || (in->v12_v > V12_GLV_MAX_V)) {
        latch_fault(sm, FLT_V12_GLV_RANGE);
    }
    if (in->hw.lem_ocd_active)                latch_fault(sm, FLT_LEM_OCD_PIN);
    if (in->hw.cmpss_trip_active)             latch_fault(sm, FLT_CMPSS_HW_TRIP);
    if (in->pos_sensor_flt && (sm->state == INV_STATE_RUN)) {
        latch_fault(sm, FLT_POS_SENSOR);
    }

    /* Active RUN-state strict interlocks (FSEC/FSG rules) */
    if (sm->state == INV_STATE_RUN) {
        if (!in->hw.sdc_closed_ok)            latch_fault(sm, FLT_SDC_OPEN);
        if (!in->hw.gd_rdy_all)               latch_fault(sm, FLT_GD_NOT_READY);
        if (in->hw.tz1_hw_flt_active)         latch_fault(sm, FLT_HW_TZ1_LATCH);
        if (in->vdc_v < VDC_UVLO_READY_V)     latch_fault(sm, FLT_VDC_UVLO);
        if (sm->can_rx_age_ms > CAN_RX_TIMEOUT_MS) {
            latch_fault(sm, FLT_CAN_TIMEOUT);
        }
    }

    switch (sm->state) {
        case INV_STATE_INIT:
            sm->pwm_allowed = false;
            sm->state = INV_STATE_OFFSET_CAL;
            break;

        case INV_STATE_OFFSET_CAL:
            sm->pwm_allowed = false;
            if (sm->offset_cal_done) {
                sm->state = INV_STATE_STANDBY;
            }
            break;

        case INV_STATE_STANDBY:
            sm->pwm_allowed = false;
            /* Transition to READY once SDC closed, gate drivers ready, HV precharged */
            if (in->hw.sdc_closed_ok && in->hw.gd_rdy_all && (in->vdc_v >= VDC_UVLO_READY_V)) {
                /* Pulse HW safety latch reset if power-up latch is currently cleared */
                if (in->hw.tz1_hw_flt_active) {
                    sm->pulse_hw_latch_rst = true;
                } else {
                    sm->state = INV_STATE_READY;
                }
            }
            break;

        case INV_STATE_READY:
            sm->pwm_allowed = false;
            if (!in->hw.sdc_closed_ok || !in->hw.gd_rdy_all || (in->vdc_v < VDC_UVLO_READY_V)) {
                sm->state = INV_STATE_STANDBY;
                break;
            }
            /* FSEC/FSG Zero-Torque Launch Interlock: only enter RUN with fresh CAN & |T_cmd| <= 0.5 Nm */
            if (sm->vcu_enable_req &&
                (sm->can_rx_age_ms <= CAN_RX_TIMEOUT_MS) &&
                (fabsf(sm->vcu_torque_cmd_nm) <= 0.5f) &&
                !in->pos_sensor_flt) {
                sm->state       = INV_STATE_RUN;
                sm->pwm_allowed = true;
            }
            break;

        case INV_STATE_RUN:
            if (!sm->vcu_enable_req) {
                sm->pwm_allowed = false;
                sm->state       = INV_STATE_READY;
            } else {
                sm->pwm_allowed = true;
            }
            break;

        case INV_STATE_FAULT:
        default:
            sm->pwm_allowed = false;
            /* Only allow fault clear if VCU requests clear, enable=0, T_cmd==0, and physical faults gone */
            if (sm->vcu_fault_clear_req &&
                !sm->vcu_enable_req &&
                (fabsf(sm->vcu_torque_cmd_nm) <= 0.5f) &&
                in->hw.sdc_closed_ok &&
                in->hw.gd_rdy_all &&
                !in->hw.lem_ocd_active &&
                (in->vdc_v < VDC_OVP_SW_V) &&
                (in->temp_sic_c < TEMP_SIC_DERATE_START_C) &&
                (in->temp_motor_c < TEMP_MOTOR_DERATE_START_C)) {
                sm->fault_flags        = FLT_NONE;
                sm->pulse_hw_latch_rst = true;
                sm->state              = INV_STATE_STANDBY;
            }
            break;
    }
}
