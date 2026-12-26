/**
 * @file foc_math.c
 * @brief Portable C99 implementation of PMSM FOC, 7-segment SVPWM, MTPA/derating,
 *        and dual Hall/Resolver position estimation (C28x FPU32/TMU friendly).
 */

#include "foc_math.h"
#include "../config/inverter_config.h"
#include <math.h>

static float wrap_2pi(float angle)
{
    while (angle >= FOC_TWO_PI) angle -= FOC_TWO_PI;
    while (angle < 0.0f)        angle += FOC_TWO_PI;
    return angle;
}

static float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* Amplitude-invariant 3-phase Clarke transform using all 3 LEM sensors for noise rejection */
AlphaBeta_t FOC_Clarke(float ia, float ib, float ic)
{
    AlphaBeta_t ab;
    ab.alpha = (2.0f / 3.0f) * (ia - 0.5f * ib - 0.5f * ic);
    ab.beta  = FOC_INV_SQRT3 * (ib - ic);
    return ab;
}

float FOC_KirchhoffSumErr(float ia, float ib, float ic)
{
    return fabsf(ia + ib + ic);
}

DQ_t FOC_Park(AlphaBeta_t ab, float sin_t, float cos_t)
{
    DQ_t dq;
    dq.d =  ab.alpha * cos_t + ab.beta * sin_t;
    dq.q = -ab.alpha * sin_t + ab.beta * cos_t;
    return dq;
}

AlphaBeta_t FOC_InvPark(DQ_t dq, float sin_t, float cos_t)
{
    AlphaBeta_t ab;
    ab.alpha = dq.d * cos_t - dq.q * sin_t;
    ab.beta  = dq.d * sin_t + dq.q * cos_t;
    return ab;
}

/*
 * 7-Segment Space Vector PWM via Min-Max Zero-Sequence Injection:
 *   v_a = v_alpha
 *   v_b = -0.5*v_alpha + (sqrt(3)/2)*v_beta
 *   v_c = -0.5*v_alpha - (sqrt(3)/2)*v_beta
 *   v_cm = -0.5 * (max(va,vb,vc) + min(va,vb,vc))
 *   duty_x = 0.5 + (v_x + v_cm) / Vdc
 * Mathematically identical to classical sector SVPWM with zero branches/trig!
 */
SvpwmDuty_t FOC_Svpwm(AlphaBeta_t v_ab, float vdc)
{
    SvpwmDuty_t out = {0.5f, 0.5f, 0.5f, 0.0f};
    if (vdc < 5.0f) {
        return out;
    }

    float v_max_lin = vdc * FOC_INV_SQRT3; /* Inscribed circle radius Vdc/sqrt(3) */
    float v_mag = sqrtf(v_ab.alpha * v_ab.alpha + v_ab.beta * v_ab.beta);
    if (v_mag > v_max_lin && v_mag > 1e-6f) {
        float scale = v_max_lin / v_mag;
        v_ab.alpha *= scale;
        v_ab.beta  *= scale;
        v_mag = v_max_lin;
    }

    float va = v_ab.alpha;
    float vb = -0.5f * v_ab.alpha + FOC_SQRT3_OVER_2 * v_ab.beta;
    float vc = -0.5f * v_ab.alpha - FOC_SQRT3_OVER_2 * v_ab.beta;

    float vmax = va;
    if (vb > vmax) vmax = vb;
    if (vc > vmax) vmax = vc;
    float vmin = va;
    if (vb < vmin) vmin = vb;
    if (vc < vmin) vmin = vc;

    float v_cm = -0.5f * (vmax + vmin);
    float inv_vdc = 1.0f / vdc;

    out.da = clampf(0.5f + (va + v_cm) * inv_vdc, 0.02f, 0.98f);
    out.db = clampf(0.5f + (vb + v_cm) * inv_vdc, 0.02f, 0.98f);
    out.dc = clampf(0.5f + (vc + v_cm) * inv_vdc, 0.02f, 0.98f);
    out.mod_index = clampf(v_mag / v_max_lin, 0.0f, 1.0f);
    return out;
}

void FOC_PiInit(PiReg_t *pi, float kp, float ki, float out_min, float out_max)
{
    pi->kp      = kp;
    pi->ki      = ki;
    pi->integ   = 0.0f;
    pi->out_min = out_min;
    pi->out_max = out_max;
}

void FOC_PiReset(PiReg_t *pi)
{
    pi->integ = 0.0f;
}

float FOC_PiStep(PiReg_t *pi, float err, float ts)
{
    float p_term = pi->kp * err;
    float i_cand = pi->integ + pi->ki * err * ts;
    float u_unsat = p_term + i_cand;
    float u_sat = clampf(u_unsat, pi->out_min, pi->out_max);

    /* Conditional integration anti-windup: only commit integrator if not pushing further into saturation */
    if ((u_unsat == u_sat) || ((u_unsat > pi->out_max) && (err < 0.0f)) || ((u_unsat < pi->out_min) && (err > 0.0f))) {
        pi->integ = clampf(i_cand, pi->out_min, pi->out_max);
    }
    return u_sat;
}

void FOC_Init(FocCtrl_t *foc, const MotorParams_t *motor)
{
    foc->motor = *motor;
    float v_lim = VDC_NOMINAL_V * FOC_INV_SQRT3;
    FOC_PiInit(&foc->pi_d, motor->kp_d, motor->ki_d, -v_lim, v_lim);
    FOC_PiInit(&foc->pi_q, motor->kp_q, motor->ki_q, -v_lim, v_lim);
    FOC_Reset(foc);
}

void FOC_Reset(FocCtrl_t *foc)
{
    FOC_PiReset(&foc->pi_d);
    FOC_PiReset(&foc->pi_q);
    foc->i_dq_ref.d = 0.0f;
    foc->i_dq_ref.q = 0.0f;
    foc->i_dq_meas.d = 0.0f;
    foc->i_dq_meas.q = 0.0f;
    foc->v_dq_cmd.d = 0.0f;
    foc->v_dq_cmd.q = 0.0f;
    foc->duty.da = 0.5f;
    foc->duty.db = 0.5f;
    foc->duty.dc = 0.5f;
    foc->duty.mod_index = 0.0f;
    foc->vf_theta_e = 0.0f;
    foc->torque_est_nm = 0.0f;
    foc->i_rms_a = 0.0f;
}

void FOC_StepClosedLoop(FocCtrl_t *foc, float ia, float ib, float ic,
                        float vdc, float theta_e, float omega_e, float ts)
{
    float sin_t = sinf(theta_e);
    float cos_t = cosf(theta_e);

    /* 1. Clarke & Park */
    AlphaBeta_t i_ab = FOC_Clarke(ia, ib, ic);
    foc->i_dq_meas   = FOC_Park(i_ab, sin_t, cos_t);

    /* Dynamic voltage limit tracks real-time DC bus voltage */
    float v_max = (vdc > 10.0f) ? (vdc * FOC_INV_SQRT3) : 5.0f;
    foc->pi_d.out_min = -v_max;
    foc->pi_d.out_max =  v_max;
    foc->pi_q.out_min = -v_max;
    foc->pi_q.out_max =  v_max;

    /* 2. Decoupled d/q PI current regulation + BEMF feedforward */
    float err_d = foc->i_dq_ref.d - foc->i_dq_meas.d;
    float err_q = foc->i_dq_ref.q - foc->i_dq_meas.q;

    float vd_ff = -omega_e * foc->motor.lq_h * foc->i_dq_meas.q;
    float vq_ff =  omega_e * (foc->motor.ld_h * foc->i_dq_meas.d + foc->motor.psi_f_wb);

    float vd = FOC_PiStep(&foc->pi_d, err_d, ts) + vd_ff;
    float vq = FOC_PiStep(&foc->pi_q, err_q, ts) + vq_ff;

    /* 3. Inscribed-circle voltage vector clamping (preserves phase angle) */
    float v_mag = sqrtf(vd * vd + vq * vq);
    if (v_mag > v_max && v_mag > 1e-6f) {
        float sc = v_max / v_mag;
        vd *= sc;
        vq *= sc;
    }
    foc->v_dq_cmd.d = vd;
    foc->v_dq_cmd.q = vq;

    /* 4. Inverse Park & 7-Segment SVPWM */
    AlphaBeta_t v_ab = FOC_InvPark(foc->v_dq_cmd, sin_t, cos_t);
    foc->duty = FOC_Svpwm(v_ab, vdc);

    /* 5. Real-time torque & RMS current estimates for CAN telemetry */
    float p = (float)foc->motor.pole_pairs;
    foc->torque_est_nm = 1.5f * p * (foc->motor.psi_f_wb * foc->i_dq_meas.q
                         + (foc->motor.ld_h - foc->motor.lq_h) * foc->i_dq_meas.d * foc->i_dq_meas.q);
    foc->i_rms_a = sqrtf(0.5f * (foc->i_dq_meas.d * foc->i_dq_meas.d + foc->i_dq_meas.q * foc->i_dq_meas.q));
}

void FOC_StepOpenLoopVf(FocCtrl_t *foc, float freq_e_hz, float vdc, float ts)
{
    foc->vf_theta_e = wrap_2pi(foc->vf_theta_e + FOC_TWO_PI * freq_e_hz * ts);
    float v_amp = foc->motor.vf_boost_v + fabsf(freq_e_hz) * foc->motor.vf_v_per_hz;
    float v_max = vdc * FOC_INV_SQRT3 * 0.85f; /* Keep safe margin during open-loop bring-up */
    if (v_amp > v_max) v_amp = v_max;

    DQ_t v_dq = {0.0f, (freq_e_hz >= 0.0f) ? v_amp : -v_amp};
    AlphaBeta_t v_ab = FOC_InvPark(v_dq, sinf(foc->vf_theta_e), cosf(foc->vf_theta_e));
    foc->v_dq_cmd = v_dq;
    foc->duty = FOC_Svpwm(v_ab, vdc);
}

float FOC_ComputeThermalDerate(float temp_sic_c, float temp_motor_c)
{
    float d_sic = 1.0f;
    if (temp_sic_c > TEMP_SIC_DERATE_START_C) {
        d_sic = (TEMP_SIC_FAULT_C - temp_sic_c) / (TEMP_SIC_FAULT_C - TEMP_SIC_DERATE_START_C);
        d_sic = clampf(d_sic, 0.0f, 1.0f);
    }

    float d_mot = 1.0f;
    if (temp_motor_c > TEMP_MOTOR_DERATE_START_C) {
        d_mot = (TEMP_MOTOR_FAULT_C - temp_motor_c) / (TEMP_MOTOR_FAULT_C - TEMP_MOTOR_DERATE_START_C);
        d_mot = clampf(d_mot, 0.0f, 1.0f);
    }
    return (d_sic < d_mot) ? d_sic : d_mot;
}

DQ_t FOC_TorqueToMtpaRef(const MotorParams_t *m, float torque_cmd_nm,
                         float vdc, float omega_e, float derate_factor)
{
    DQ_t ref = {0.0f, 0.0f};
    float df = clampf(derate_factor, 0.0f, 1.0f);
    float t_lim = m->torque_max_nm * df;
    float t_req = clampf(torque_cmd_nm, -t_lim, t_lim);

    /* Surface/low-saliency PMSM MTPA (exact first-order salience refinement) */
    float iq_est = (m->kt_nm_per_a_pk > 1e-6f) ? (t_req / m->kt_nm_per_a_pk) : 0.0f;
    float id_mtpa = 0.0f;
    float dL = m->ld_h - m->lq_h; /* Negative for IPM / slight saliency */
    if (fabsf(dL) > 1e-7f) {
        /* Optimal MTPA: Id = -psi_f/(4*dL) - sqrt(...) -> small negative Id */
        float ratio = (dL * iq_est) / m->psi_f_wb;
        id_mtpa = clampf(ratio * iq_est * 0.5f, m->id_min_fw_a, 0.0f);
    }

    /* Voltage-ellipse Field Weakening when back-EMF exceeds 92% of linear SVPWM ceiling */
    float v_avail = 0.92f * vdc * FOC_INV_SQRT3;
    float v_bemf  = fabsf(omega_e) * m->psi_f_wb;
    float id_fw   = 0.0f;
    if (v_bemf > v_avail && fabsf(omega_e) > 10.0f) {
        id_fw = -(v_bemf - v_avail) / (fabsf(omega_e) * m->ld_h);
        id_fw = clampf(id_fw, m->id_min_fw_a, 0.0f);
    }

    ref.d = (id_fw < id_mtpa) ? id_fw : id_mtpa;

    /* Enforce circular peak phase current limit: Id^2 + Iq^2 <= (I_max * df)^2 */
    float i_max = m->i_peak_max_a * df;
    if (fabsf(ref.d) > i_max) {
        ref.d = (ref.d < 0.0f) ? -i_max : i_max;
    }
    float iq_max = sqrtf(fmaxf(0.0f, i_max * i_max - ref.d * ref.d));
    ref.q = clampf(iq_est, -iq_max, iq_max);
    return ref;
}

/* ============================================================================
 * Dual-Mode Position & Speed Estimator (Phase 1 Hall / Phase 2 Resolver)
 * ============================================================================ */
/* Standard 120-degree Hall sector center angles [rad] indexed by 3-bit [W:V:U] */
static const float k_hall_angle_lut[8] = {
    -1.0f,                  /* 000: INVALID FAULT */
     0.0f * (FOC_PI / 3.0f),/* 001: Sector 0 (  0 deg) */
     2.0f * (FOC_PI / 3.0f),/* 010: Sector 2 (120 deg) */
     1.0f * (FOC_PI / 3.0f),/* 011: Sector 1 ( 60 deg) */
     4.0f * (FOC_PI / 3.0f),/* 100: Sector 4 (240 deg) */
     5.0f * (FOC_PI / 3.0f),/* 101: Sector 5 (300 deg) */
     3.0f * (FOC_PI / 3.0f),/* 110: Sector 3 (180 deg) */
    -1.0f                   /* 111: INVALID FAULT */
};

void PosEst_Init(PosEstimator_t *est, bool is_resolver, uint16_t pole_pairs, float zero_offset_rad)
{
    est->is_resolver       = is_resolver;
    est->pole_pairs        = (pole_pairs > 0U) ? pole_pairs : 1U;
    est->zero_offset_rad   = zero_offset_rad;
    est->last_hall         = 0U;
    est->hall_sector_angle = 0.0f;
    est->time_since_edge_s = 1.0f;
    est->last_res_raw      = 0U;
    est->res_initialized   = false;
    est->theta_e_rad       = 0.0f;
    est->omega_e_rad_s     = 0.0f;
    est->speed_rpm         = 0.0f;
    est->sensor_fault      = false;
}

void PosEst_UpdateHall(PosEstimator_t *est, uint8_t hall_state, float ts)
{
    uint8_t hs = hall_state & 0x07U;
    if (hs == 0U || hs == 7U) {
        est->sensor_fault = true;
        return;
    }
    est->sensor_fault = false;

    float sector_ang = k_hall_angle_lut[hs];
    est->time_since_edge_s += ts;

    if (est->last_hall == 0U) {
        /* First valid sample */
        est->last_hall         = hs;
        est->hall_sector_angle = sector_ang;
        est->theta_e_rad       = wrap_2pi(sector_ang + est->zero_offset_rad);
        return;
    }

    if (hs != est->last_hall) {
        /* Compute signed shortest angular step (+60 deg or -60 deg) */
        float d_ang = sector_ang - est->hall_sector_angle;
        if (d_ang >  FOC_PI) d_ang -= FOC_TWO_PI;
        if (d_ang < -FOC_PI) d_ang += FOC_TWO_PI;

        if (est->time_since_edge_s > 1e-4f) {
            float omega_inst = d_ang / est->time_since_edge_s;
            est->omega_e_rad_s = 0.35f * omega_inst + 0.65f * est->omega_e_rad_s;
        }
        est->last_hall         = hs;
        est->hall_sector_angle = sector_ang;
        est->time_since_edge_s = 0.0f;
    } else if (est->time_since_edge_s > 0.15f) {
        /* Stalled / near-zero speed decay */
        est->omega_e_rad_s *= 0.95f;
    }

    /* Smooth angle interpolation clamped to +/- 30 deg inside current 60-deg Hall sector */
    float interp = clampf(est->omega_e_rad_s * est->time_since_edge_s, -(FOC_PI / 6.0f), (FOC_PI / 6.0f));
    est->theta_e_rad = wrap_2pi(est->hall_sector_angle + interp + est->zero_offset_rad);
    est->speed_rpm   = (est->omega_e_rad_s * 60.0f) / (FOC_TWO_PI * (float)est->pole_pairs);
}

void PosEst_UpdateResolver(PosEstimator_t *est, uint16_t raw16, bool hw_flt_active, float ts)
{
    if (hw_flt_active) {
        est->sensor_fault = true;
        return;
    }
    est->sensor_fault = false;

    /* Mechanical angle [0, 2*pi) -> electrical angle = pole_pairs * mech_angle */
    float mech_rad = ((float)raw16 / 65536.0f) * FOC_TWO_PI;
    est->theta_e_rad = wrap_2pi(mech_rad * (float)est->pole_pairs + est->zero_offset_rad);

    if (!est->res_initialized) {
        est->last_res_raw    = raw16;
        est->res_initialized = true;
        return;
    }

    /* Signed 16-bit wrap-safe delta */
    int16_t delta_counts = (int16_t)(raw16 - est->last_res_raw);
    est->last_res_raw = raw16;
    if (ts > 1e-7f) {
        float d_mech = ((float)delta_counts / 65536.0f) * FOC_TWO_PI;
        float omega_e_inst = (d_mech / ts) * (float)est->pole_pairs;
        est->omega_e_rad_s = 0.20f * omega_e_inst + 0.80f * est->omega_e_rad_s;
        est->speed_rpm     = (est->omega_e_rad_s * 60.0f) / (FOC_TWO_PI * (float)est->pole_pairs);
    }
}
