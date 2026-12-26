/**
 * @file motor_params.h
 * @brief Dual-stage PMSM motor parameter sets (Phase 1 QS 20 kW & Phase 2 Emrax 208 HV)
 *        with bandwidth-scaled d/q current-loop PI gains and MTPA constants.
 */

#ifndef MOTOR_PARAMS_H
#define MOTOR_PARAMS_H

#include <stdint.h>
#include "inverter_config.h"

typedef struct {
    const char *name;
    uint16_t pole_pairs;        /* Number of rotor magnetic pole pairs (p)      */
    float rs_ohm;               /* Phase stator resistance Rs [Ohm]             */
    float ld_h;                 /* Direct-axis inductance Ld [H]                */
    float lq_h;                 /* Quadrature-axis inductance Lq [H]            */
    float psi_f_wb;             /* Permanent-magnet flux linkage [Wb]           */
    float kt_nm_per_a_pk;       /* Torque constant: 1.5 * p * psi_f [Nm/A_pk]   */
    float i_peak_max_a;         /* Max peak phase current [A_pk]                */
    float i_cont_max_a;         /* Continuous peak phase current [A_pk]         */
    float torque_max_nm;        /* Max peak shaft torque [Nm]                   */
    float rpm_max;              /* Max mechanical speed [RPM]                   */
    float kp_d;                 /* d-axis current PI proportional gain [V/A]    */
    float ki_d;                 /* d-axis current PI integral gain [V/(A*s)]    */
    float kp_q;                 /* q-axis current PI proportional gain [V/A]    */
    float ki_q;                 /* q-axis current PI integral gain [V/(A*s)]    */
    float fw_kp;                /* Field-weakening voltage-loop gain [A/V]      */
    float id_min_fw_a;          /* Max negative d-axis weakening current [A]    */
    float vf_v_per_hz;          /* Stage-A open-loop V/f slope [V_pk/Hz_e]      */
    float vf_boost_v;           /* Stage-A low-speed IR voltage boost [V_pk]    */
} MotorParams_t;

/*
 * Current loop bandwidth target: f_bw = 600 Hz (omega_bw = 3770 rad/s)
 * Internal-model PI tuning: Kp = L * omega_bw, Ki = Rs * omega_bw
 */
static inline MotorParams_t MotorParams_GetActive(void)
{
    MotorParams_t m;
#if defined(TARGET_PROFILE_EMRAX208_HV)
    /* Emrax 208 HV (550-600 V DC, 80 kW peak / 52 kW S1, 10 pole pairs) */
    m.name           = "Emrax_208_HV";
    m.pole_pairs     = 10U;
    m.rs_ohm         = 0.036f;
    m.ld_h           = 125.0e-6f;
    m.lq_h           = 130.0e-6f;
    m.psi_f_wb       = 0.0566f;
    m.kt_nm_per_a_pk = 1.5f * 10.0f * 0.0566f; /* 0.849 Nm/A_pk -> 140 Nm @ ~165 A_pk */
    m.i_peak_max_a   = 340.0f;
    m.i_cont_max_a   = 185.0f;
    m.torque_max_nm  = 140.0f;
    m.rpm_max        = 5000.0f;
    m.kp_d           = m.ld_h * 3770.0f;       /* 0.471 V/A */
    m.ki_d           = m.rs_ohm * 3770.0f;     /* 135.7 V/(A*s) */
    m.kp_q           = m.lq_h * 3770.0f;       /* 0.490 V/A */
    m.ki_q           = m.rs_ohm * 3770.0f;     /* 135.7 V/(A*s) */
    m.fw_kp          = 1.5f;
    m.id_min_fw_a    = -120.0f;
    m.vf_v_per_hz    = 0.36f;
    m.vf_boost_v     = 4.0f;
#else
    /* Phase 1 Bench/Demo: QS Motor 20 kW (120 V DC nom, 5 pole pairs, Hall) */
    m.name           = "QS_20kW_120V_Demo";
    m.pole_pairs     = 5U;
    m.rs_ohm         = 0.018f;
    m.ld_h           = 85.0e-6f;
    m.lq_h           = 95.0e-6f;
    m.psi_f_wb       = 0.0380f;
    m.kt_nm_per_a_pk = 1.5f * 5.0f * 0.0380f;  /* 0.285 Nm/A_pk */
    m.i_peak_max_a   = 240.0f;
    m.i_cont_max_a   = 140.0f;
    m.torque_max_nm  = 65.0f;
    m.rpm_max        = 4000.0f;
    m.kp_d           = m.ld_h * 3770.0f;       /* 0.320 V/A */
    m.ki_d           = m.rs_ohm * 3770.0f;     /* 67.9 V/(A*s) */
    m.kp_q           = m.lq_h * 3770.0f;       /* 0.358 V/A */
    m.ki_q           = m.rs_ohm * 3770.0f;     /* 67.9 V/(A*s) */
    m.fw_kp          = 1.0f;
    m.id_min_fw_a    = -60.0f;
    m.vf_v_per_hz    = 0.22f;
    m.vf_boost_v     = 2.0f;
#endif
    return m;
}

#endif /* MOTOR_PARAMS_H */
