/**
 * @file safety_sm.h
 * @brief FSEC / FSG Compliant Inverter Safety State Machine & Latched Fault Manager.
 */

#ifndef SAFETY_SM_H
#define SAFETY_SM_H

#include <stdint.h>
#include <stdbool.h>
#include "../hal/hal_inverter.h"

typedef enum {
    INV_STATE_INIT       = 0U,
    INV_STATE_OFFSET_CAL = 1U,
    INV_STATE_STANDBY    = 2U,
    INV_STATE_READY      = 3U,
    INV_STATE_RUN        = 4U,
    INV_STATE_FAULT      = 5U
} InvState_t;

/* 32-bit Latched Fault Bitmask (transmitted over CAN 0x210/0x212 & logged to FRAM) */
#define FLT_NONE                (0x00000000UL)
#define FLT_HW_TZ1_LATCH        (1UL << 0U)  /* Board 3 HW Safety Latch tripped */
#define FLT_CMPSS_HW_TRIP       (1UL << 1U)  /* MCU CMPSS1-4 HW OCP or OVP */
#define FLT_LEM_OCD_PIN         (1UL << 2U)  /* LEM HO 200-S-0100 OCD_n (>586 A) */
#define FLT_SDC_OPEN            (1UL << 3U)  /* 12V FSEC/FSG Shutdown Circuit open */
#define FLT_GD_NOT_READY        (1UL << 4U)  /* UCC21750-Q1 RDY pin LOW (gate UVLO) */
#define FLT_SW_OCP              (1UL << 5U)  /* Tier-1 SW peak phase overcurrent */
#define FLT_KIRCHHOFF_SUM       (1UL << 6U)  /* |Ia + Ib + Ic| > threshold (sensor fault) */
#define FLT_VDC_OVP             (1UL << 7U)  /* HV DC-link over-voltage */
#define FLT_VDC_UVLO            (1UL << 8U)  /* HV DC-link under-voltage during RUN */
#define FLT_TEMP_SIC_OTP        (1UL << 9U)  /* SiC heatsink / junction over-temp */
#define FLT_TEMP_MOTOR_OTP      (1UL << 10U) /* Motor winding over-temp */
#define FLT_TEMP_BOARD_OTP      (1UL << 11U) /* Control board ambient over-temp */
#define FLT_POS_SENSOR          (1UL << 12U) /* Hall 000/111 or AD2S1210 DOS/LOT */
#define FLT_CAN_TIMEOUT         (1UL << 13U) /* VCU CAN heartbeat lost > 200 ms */
#define FLT_V12_GLV_RANGE       (1UL << 14U) /* 12V automotive GLV out of 9.5..16.5V */
#define FLT_OFFSET_CAL_BAD      (1UL << 15U) /* LEM zero-offset outside valid band */

typedef struct {
    InvState_t state;
    uint32_t   fault_flags;
    uint32_t   can_rx_age_ms;
    bool       vcu_enable_req;
    bool       vcu_fault_clear_req;
    float      vcu_torque_cmd_nm;
    bool       offset_cal_done;
    bool       pwm_allowed;
    bool       pulse_hw_latch_rst;
} SafetySm_t;

typedef struct {
    HalSafetyStatus_t hw;
    float vdc_v;
    float v12_v;
    float temp_sic_c;
    float temp_motor_c;
    float temp_board_c;
    bool  pos_sensor_flt;
} SafetyInputs_t;

void SafetySM_Init(SafetySm_t *sm);

/** @brief Fast Tier-1 (20 kHz) fault check — latches immediately on SW OCP, Kirchhoff, OVP, TZ1 */
bool SafetySM_FastCheck(SafetySm_t *sm, float ia, float ib, float ic, float vdc, bool tz1_active);

/** @brief Medium Tier-2 (1 kHz) state machine & safety supervisor step */
void SafetySM_Step1kHz(SafetySm_t *sm, const SafetyInputs_t *in);

/** @brief Feed validated CAN VCU command to reset heartbeat age */
void SafetySM_FeedVcuCmd(SafetySm_t *sm, float torque_nm, bool enable_req, bool fault_clear_req);

#endif /* SAFETY_SM_H */
