/**
 * @file foc_math.h
 * @brief Real-time PMSM Field-Oriented Control (FOC), 7-segment SVPWM, MTPA,
 *        thermal derating, and dual Hall/Resolver rotor position estimation.
 */

#ifndef FOC_MATH_H
#define FOC_MATH_H

#include <stdint.h>
#include <stdbool.h>
#include "../config/motor_params.h"

#define FOC_PI              (3.14159265358979323846f)
#define FOC_TWO_PI          (6.28318530717958647692f)
#define FOC_INV_SQRT3       (0.57735026918962576451f)
#define FOC_SQRT3_OVER_2    (0.86602540378443864676f)

typedef struct {
    float alpha;
    float beta;
} AlphaBeta_t;

typedef struct {
    float d;
    float q;
} DQ_t;

typedef struct {
    float da;   /* Phase U duty cycle [0.0 .. 1.0] */
    float db;   /* Phase V duty cycle [0.0 .. 1.0] */
    float dc;   /* Phase W duty cycle [0.0 .. 1.0] */
    float mod_index; /* Modulation index [0.0 .. 1.0] (1.0 = Vdc/sqrt(3) linear max) */
} SvpwmDuty_t;

typedef struct {
    float kp;
    float ki;
    float integ;
    float out_min;
    float out_max;
} PiReg_t;

typedef struct {
    MotorParams_t motor;
    PiReg_t pi_d;
    PiReg_t pi_q;
    DQ_t i_dq_ref;
    DQ_t i_dq_meas;
    DQ_t v_dq_cmd;
    SvpwmDuty_t duty;
    float vf_theta_e;
    float torque_est_nm;
    float i_rms_a;
} FocCtrl_t;

/* Dual-mode rotor position & speed estimator (Hall OR AD2S1210 Resolver) */
typedef struct {
    bool is_resolver;
    uint16_t pole_pairs;
    float zero_offset_rad;
    /* Hall interpolation state */
    uint8_t last_hall;
    float hall_sector_angle;
    float time_since_edge_s;
    /* Resolver unwrap state */
    uint16_t last_res_raw;
    bool res_initialized;
    /* Outputs */
    float theta_e_rad;          /* Electrical angle [0, 2*pi) */
    float omega_e_rad_s;        /* Filtered electrical speed [rad/s] */
    float speed_rpm;            /* Filtered mechanical speed [RPM] */
    bool sensor_fault;          /* True on Hall 000/111 or Resolver DOS/LOT */
} PosEstimator_t;

/* Core transforms */
AlphaBeta_t FOC_Clarke(float ia, float ib, float ic);
float       FOC_KirchhoffSumErr(float ia, float ib, float ic);
DQ_t        FOC_Park(AlphaBeta_t ab, float sin_t, float cos_t);
AlphaBeta_t FOC_InvPark(DQ_t dq, float sin_t, float cos_t);
SvpwmDuty_t FOC_Svpwm(AlphaBeta_t v_ab, float vdc);

/* PI controller */
void  FOC_PiInit(PiReg_t *pi, float kp, float ki, float out_min, float out_max);
void  FOC_PiReset(PiReg_t *pi);
float FOC_PiStep(PiReg_t *pi, float err, float ts);

/* Full FOC step & Stage-A open-loop V/f step */
void FOC_Init(FocCtrl_t *foc, const MotorParams_t *motor);
void FOC_Reset(FocCtrl_t *foc);
void FOC_StepClosedLoop(FocCtrl_t *foc, float ia, float ib, float ic,
                        float vdc, float theta_e, float omega_e, float ts);
void FOC_StepOpenLoopVf(FocCtrl_t *foc, float freq_e_hz, float vdc, float ts);

/* Tier-2 Torque -> Thermal Derating -> MTPA / Field-Weakening reference */
float FOC_ComputeThermalDerate(float temp_sic_c, float temp_motor_c);
DQ_t  FOC_TorqueToMtpaRef(const MotorParams_t *m, float torque_cmd_nm,
                          float vdc, float omega_e, float derate_factor);

/* Dual-mode Position Estimator */
void PosEst_Init(PosEstimator_t *est, bool is_resolver, uint16_t pole_pairs, float zero_offset_rad);
void PosEst_UpdateHall(PosEstimator_t *est, uint8_t hall_state, float ts);
void PosEst_UpdateResolver(PosEstimator_t *est, uint16_t raw16, bool hw_flt_active, float ts);

#endif /* FOC_MATH_H */
