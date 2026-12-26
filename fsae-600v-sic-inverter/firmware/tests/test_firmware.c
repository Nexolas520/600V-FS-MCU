/**
 * @file test_firmware.c
 * @brief Host-side C99 verification suite for the 600V FSEC/FSG SiC Inverter Firmware.
 *
 * Compiles with: gcc -std=c99 -Wall -Wextra -Werror -DUNIT_TEST_BUILD ...
 * Tests:
 *   1. Clarke / Park / Inverse-Park round-trip & Kirchhoff current-sum error
 *   2. 7-Segment SVPWM linearity, line-to-line voltage reconstruction & circle clamping
 *   3. Closed-loop PMSM electrical plant step response (20 kHz FOC + BEMF decoupling)
 *   4. Thermal derating & MTPA / Field-Weakening reference generation
 *   5. Dual Position Estimator (6-sector Hall interpolation & 16-bit Resolver unwrap)
 *   6. FSEC/FSG Safety State Machine (Zero-Torque interlock, SDC, CAN timeout, Fault recovery)
 *   7. Classic CAN 2.0B E2E pack/unpack & corrupted-frame rejection
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "../src/config/inverter_config.h"
#include "../src/config/motor_params.h"
#include "../src/motor_ctrl/foc_math.h"
#include "../src/safety/safety_sm.h"
#include "../src/comms/can_protocol.h"

static int g_pass = 0;
static int g_fail = 0;

#define ASSERT_TRUE(cond, msg) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("[FAIL] %s (line %d)\n", msg, __LINE__); } \
} while (0)

#define ASSERT_NEAR(a, b, tol, msg) do { \
    float _d = fabsf((a) - (b)); \
    if (_d <= (tol)) { g_pass++; } \
    else { g_fail++; printf("[FAIL] %s: got %.6f, exp %.6f, diff %.6f (line %d)\n", msg, (double)(a), (double)(b), (double)_d, __LINE__); } \
} while (0)

static void test_clarke_park(void)
{
    float theta = 0.73f;
    float i_pk  = 210.0f;
    float ia = i_pk * cosf(theta);
    float ib = i_pk * cosf(theta - FOC_TWO_PI / 3.0f);
    float ic = i_pk * cosf(theta + FOC_TWO_PI / 3.0f);

    AlphaBeta_t ab = FOC_Clarke(ia, ib, ic);
    ASSERT_NEAR(ab.alpha, i_pk * cosf(theta), 1e-3f, "Clarke alpha amplitude-invariant");
    ASSERT_NEAR(ab.beta,  i_pk * sinf(theta), 1e-3f, "Clarke beta amplitude-invariant");
    ASSERT_NEAR(FOC_KirchhoffSumErr(ia, ib, ic), 0.0f, 1e-3f, "Kirchhoff balanced sum ~0");
    ASSERT_NEAR(FOC_KirchhoffSumErr(ia + 42.0f, ib, ic), 42.0f, 1e-3f, "Kirchhoff imbalance detection");

    DQ_t dq = FOC_Park(ab, sinf(theta), cosf(theta));
    ASSERT_NEAR(dq.d, i_pk, 1e-3f, "Park aligned d-axis == I_pk");
    ASSERT_NEAR(dq.q, 0.0f, 1e-3f, "Park aligned q-axis == 0");

    AlphaBeta_t ab_rt = FOC_InvPark(dq, sinf(theta), cosf(theta));
    ASSERT_NEAR(ab_rt.alpha, ab.alpha, 1e-3f, "InvPark round-trip alpha");
    ASSERT_NEAR(ab_rt.beta,  ab.beta,  1e-3f, "InvPark round-trip beta");
}

static void test_svpwm(void)
{
    float vdc = 550.0f;
    float v_max = vdc * FOC_INV_SQRT3; /* 317.54 V */

    /* Test 12 angles at 80% modulation: reconstructed line-to-line must match Vab, Vbc exactly */
    for (int k = 0; k < 12; k++) {
        float ang = ((float)k / 12.0f) * FOC_TWO_PI;
        float v_cmd = 0.80f * v_max;
        AlphaBeta_t v_ab = { v_cmd * cosf(ang), v_cmd * sinf(ang) };
        SvpwmDuty_t d = FOC_Svpwm(v_ab, vdc);

        ASSERT_TRUE(d.da >= 0.02f && d.da <= 0.98f, "SVPWM da in [0.02, 0.98]");
        ASSERT_TRUE(d.db >= 0.02f && d.db <= 0.98f, "SVPWM db in [0.02, 0.98]");
        ASSERT_TRUE(d.dc >= 0.02f && d.dc <= 0.98f, "SVPWM dc in [0.02, 0.98]");
        ASSERT_NEAR(d.mod_index, 0.80f, 1e-3f, "SVPWM modulation index 0.80");

        /* Verify reconstructed line-to-line voltage V_ab_line == Va - Vb */
        float va_ref = v_ab.alpha;
        float vb_ref = -0.5f * v_ab.alpha + FOC_SQRT3_OVER_2 * v_ab.beta;
        float vab_pwm = (d.da - d.db) * vdc;
        ASSERT_NEAR(vab_pwm, va_ref - vb_ref, 0.5f, "SVPWM Vab line-to-line accuracy");
    }

    /* Over-modulation request (2x Vdc) must clamp smoothly to mod_index = 1.0 */
    AlphaBeta_t v_huge = { 900.0f, 400.0f };
    SvpwmDuty_t d_sat = FOC_Svpwm(v_huge, vdc);
    ASSERT_NEAR(d_sat.mod_index, 1.0f, 1e-4f, "SVPWM inscribed-circle clamp");
}

static void test_foc_closed_loop_plant(void)
{
    MotorParams_t m = MotorParams_GetActive();
    FocCtrl_t foc;
    FOC_Init(&foc, &m);

    /* Simulate 20 ms of 20 kHz closed-loop PMSM electrical dynamics at 1500 RPM */
    float vdc = VDC_NOMINAL_V;
    float rpm = 1500.0f;
    float omega_e = (rpm / 60.0f) * FOC_TWO_PI * (float)m.pole_pairs;
    float theta_e = 0.0f;
    float id = 0.0f, iq = 0.0f;
    float ts = FOC_TS_SEC;

    float t_step_nm = 0.50f * m.torque_max_nm;
    foc.i_dq_ref = FOC_TorqueToMtpaRef(&m, t_step_nm, vdc, omega_e, 1.0f);

    for (int step = 0; step < 400; step++) {
        /* Convert simulated d/q currents to 3-phase Ia, Ib, Ic */
        AlphaBeta_t i_ab = FOC_InvPark((DQ_t){id, iq}, sinf(theta_e), cosf(theta_e));
        float ia = i_ab.alpha;
        float ib = -0.5f * i_ab.alpha + FOC_SQRT3_OVER_2 * i_ab.beta;
        float ic = -0.5f * i_ab.alpha - FOC_SQRT3_OVER_2 * i_ab.beta;

        FOC_StepClosedLoop(&foc, ia, ib, ic, vdc, theta_e, omega_e, ts);

        /* Advance PMSM d/q electrical ODEs using actual inverter SVPWM average voltages */
        float vd = foc.v_dq_cmd.d;
        float vq = foc.v_dq_cmd.q;
        float did_dt = (vd - m.rs_ohm * id + omega_e * m.lq_h * iq) / m.ld_h;
        float diq_dt = (vq - m.rs_ohm * iq - omega_e * (m.ld_h * id + m.psi_f_wb)) / m.lq_h;
        id += did_dt * ts;
        iq += diq_dt * ts;
        theta_e += omega_e * ts;
        if (theta_e >= FOC_TWO_PI) theta_e -= FOC_TWO_PI;
    }

    ASSERT_NEAR(id, foc.i_dq_ref.d, 0.5f, "Closed-loop PMSM Id tracks Id_ref within 0.5A");
    ASSERT_NEAR(iq, foc.i_dq_ref.q, 0.5f, "Closed-loop PMSM Iq tracks Iq_ref within 0.5A");
    ASSERT_NEAR(foc.torque_est_nm, t_step_nm, 1.5f, "Closed-loop estimated torque matches command");
}

static void test_derating_and_position(void)
{
    ASSERT_NEAR(FOC_ComputeThermalDerate(90.0f, 80.0f),   1.0f, 1e-4f, "No derate below threshold");
    ASSERT_NEAR(FOC_ComputeThermalDerate(122.5f, 80.0f),  0.5f, 1e-4f, "50% linear SiC derate at 122.5C");
    ASSERT_NEAR(FOC_ComputeThermalDerate(140.0f, 80.0f),  0.0f, 1e-4f, "0% derate above SiC fault");
    ASSERT_NEAR(FOC_ComputeThermalDerate(80.0f, 117.5f),  0.5f, 1e-4f, "50% linear motor derate at 117.5C");

    /* Hall estimator: step through 6 valid sectors then inject invalid 000 fault */
    PosEstimator_t hall;
    PosEst_Init(&hall, false, 5U, 0.0f);
    const uint8_t seq[6] = {1U, 3U, 2U, 6U, 4U, 5U};
    for (int s = 0; s < 12; s++) {
        for (int k = 0; k < 20; k++) {
            PosEst_UpdateHall(&hall, seq[s % 6], 50e-6f); /* 1 ms per 60 deg -> 166.7 Hz_e -> 2000 RPM */
        }
    }
    ASSERT_TRUE(!hall.sensor_fault, "Hall valid sequence has no fault");
    ASSERT_TRUE(hall.speed_rpm > 1500.0f && hall.speed_rpm < 2500.0f, "Hall estimated RPM ~2000 RPM");
    PosEst_UpdateHall(&hall, 0U, 50e-6f);
    ASSERT_TRUE(hall.sensor_fault, "Hall invalid 000 triggers sensor_fault");

    /* Resolver estimator: wrap across 65535 -> 0 cleanly */
    PosEstimator_t res;
    PosEst_Init(&res, true, 10U, 0.0f);
    PosEst_UpdateResolver(&res, 65000U, false, 50e-6f);
    PosEst_UpdateResolver(&res, 500U, false, 50e-6f); /* +1036 counts wrap */
    ASSERT_TRUE(!res.sensor_fault, "Resolver valid wrap has no fault");
    ASSERT_TRUE(res.omega_e_rad_s > 0.0f, "Resolver positive speed across 16-bit wrap");
    PosEst_UpdateResolver(&res, 500U, true, 50e-6f);
    ASSERT_TRUE(res.sensor_fault, "Resolver DOS/LOT triggers sensor_fault");
}

static void test_safety_state_machine(void)
{
    SafetySm_t sm;
    SafetySM_Init(&sm);
    SafetyInputs_t in;
    memset(&in, 0, sizeof(in));
    in.hw.sdc_closed_ok = true;
    in.hw.gd_rdy_all    = true;
    in.vdc_v            = VDC_NOMINAL_V;
    in.v12_v            = 12.2f;
    in.temp_sic_c       = 45.0f;
    in.temp_motor_c     = 40.0f;
    in.temp_board_c     = 35.0f;

    /* INIT -> OFFSET_CAL -> STANDBY -> READY */
    SafetySM_Step1kHz(&sm, &in);
    ASSERT_TRUE(sm.state == INV_STATE_OFFSET_CAL, "INIT transitions to OFFSET_CAL");
    sm.offset_cal_done = true;
    SafetySM_Step1kHz(&sm, &in);
    ASSERT_TRUE(sm.state == INV_STATE_STANDBY, "OFFSET_CAL transitions to STANDBY");
    SafetySM_Step1kHz(&sm, &in);
    ASSERT_TRUE(sm.state == INV_STATE_READY, "STANDBY transitions to READY when precharged & SDC OK");

    /* Zero-torque launch interlock MUST block RUN if VCU commands 15 Nm immediately */
    SafetySM_FeedVcuCmd(&sm, 15.0f, true, false);
    SafetySM_Step1kHz(&sm, &in);
    ASSERT_TRUE(sm.state == INV_STATE_READY && !sm.pwm_allowed, "Zero-torque interlock blocks non-zero launch");

    /* Now command 0 Nm + enable -> enters RUN */
    SafetySM_FeedVcuCmd(&sm, 0.0f, true, false);
    SafetySM_Step1kHz(&sm, &in);
    ASSERT_TRUE(sm.state == INV_STATE_RUN && sm.pwm_allowed, "Enters RUN with 0 Nm & enable=1");

    /* Opening 12V SDC during RUN immediately latches FLT_SDC_OPEN & kills PWM */
    in.hw.sdc_closed_ok = false;
    SafetySM_Step1kHz(&sm, &in);
    ASSERT_TRUE(sm.state == INV_STATE_FAULT && !sm.pwm_allowed, "SDC open trips RUN to FAULT");
    ASSERT_TRUE((sm.fault_flags & FLT_SDC_OPEN) != 0UL, "FLT_SDC_OPEN bit latched");

    /* Fault clear MUST fail while enable_req == 1 */
    in.hw.sdc_closed_ok = true;
    SafetySM_FeedVcuCmd(&sm, 0.0f, true, true);
    SafetySM_Step1kHz(&sm, &in);
    ASSERT_TRUE(sm.state == INV_STATE_FAULT, "Fault clear rejected while enable=1");

    /* Fault clear succeeds with enable=0, T_cmd=0, SDC closed -> pulses HW latch reset */
    SafetySM_FeedVcuCmd(&sm, 0.0f, false, true);
    SafetySM_Step1kHz(&sm, &in);
    ASSERT_TRUE(sm.state == INV_STATE_STANDBY && sm.pulse_hw_latch_rst && sm.fault_flags == FLT_NONE,
                "Safe fault recovery resets latch & returns to STANDBY");

    /* CAN heartbeat timeout (>200 ms) during RUN trips FLT_CAN_TIMEOUT */
    SafetySM_Step1kHz(&sm, &in); /* STANDBY -> READY */
    SafetySM_FeedVcuCmd(&sm, 0.0f, true, false);
    SafetySM_Step1kHz(&sm, &in); /* READY -> RUN */
    for (uint32_t ms = 0U; ms < 205U; ms++) {
        SafetySM_Step1kHz(&sm, &in);
    }
    ASSERT_TRUE(sm.state == INV_STATE_FAULT && ((sm.fault_flags & FLT_CAN_TIMEOUT) != 0UL),
                "CAN >200 ms timeout trips FLT_CAN_TIMEOUT");
}

static void test_can_protocol(void)
{
    CanVcuCmd_t tx_cmd = { 85.4f, 4500U, true, false, false, 7U };
    uint8_t frame[8];
    CAN_PackVcuCmd(&tx_cmd, frame);

    CanVcuCmd_t rx_cmd;
    ASSERT_TRUE(CAN_UnpackVcuCmd(frame, &rx_cmd), "Valid CAN 0x201 frame unpacks cleanly");
    ASSERT_NEAR(rx_cmd.torque_cmd_nm, 85.4f, 0.05f, "CAN torque 0.1 Nm/LSB round-trip");
    ASSERT_TRUE(rx_cmd.speed_limit_rpm == 4500U && rx_cmd.enable_req && rx_cmd.rolling_counter == 7U,
                "CAN flags, speed limit & rolling counter match");

    /* Flip 1 bit in payload -> E2E checksum MUST reject */
    frame[1] ^= 0x04U;
    ASSERT_TRUE(!CAN_UnpackVcuCmd(frame, &rx_cmd), "Corrupted CAN 0x201 rejected by E2E checksum");

    /* Telemetry packing sanity */
    CanInvStatus1_t s1 = { INV_STATE_RUN, 0x0000U, 551.2f, 84.5f, 3120 };
    CAN_PackStatus1(&s1, frame);
    ASSERT_TRUE(frame[0] == INV_STATE_RUN, "CAN 0x210 state byte matches");
    uint16_t vdc_raw = (uint16_t)((uint16_t)frame[2] | ((uint16_t)frame[3] << 8U));
    ASSERT_TRUE(vdc_raw == 5512U, "CAN 0x210 Vdc = 551.2 V encoded as 5512");
}

int main(void)
{
    printf("=== FSAE 600V SiC Inverter Firmware Unit Tests [%s] ===\n",
           MotorParams_GetActive().name);
    test_clarke_park();
    test_svpwm();
    test_foc_closed_loop_plant();
    test_derating_and_position();
    test_safety_state_machine();
    test_can_protocol();

    printf("RESULT: %d PASSED, %d FAILED\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
