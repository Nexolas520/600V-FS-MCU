/**
 * @file hal_inverter.h
 * @brief Hardware Abstraction Layer (HAL) decoupling motor control & safety
 *        logic from C2000Ware registers (enables 100% host-side unit testing).
 */

#ifndef HAL_INVERTER_H
#define HAL_INVERTER_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint16_t raw_iu;
    uint16_t raw_iv;
    uint16_t raw_iw;
    uint16_t raw_vdc;
    uint16_t raw_v12;
    uint16_t raw_lem_vref;
    uint16_t raw_temp_motor;
    uint16_t raw_temp_board;
} HalAdcRaw_t;

typedef struct {
    bool tz1_hw_flt_active;   /* true if GPIO10 TZ_HW_FLT_n == 0 (latched HW fault) */
    bool gd_rdy_all;          /* true if AIO237 GD_RDY_ALL == 1 (all 6 drivers OK)  */
    bool sdc_closed_ok;       /* true if AIO244 SDC_SENSE_n == 0 (12V SDC closed)   */
    bool lem_ocd_active;      /* true if AIO245 LEM_OCD_STAT_n == 0 (LEM > 586 A)   */
    bool resolver_flt_active; /* true if AIO242 RES_FLT_n == 0 (AD2S1210 DOS/LOT)   */
    bool cmpss_trip_active;   /* true if ePWM DCAEVT1 (CMPSS OCP/OVP) latched       */
} HalSafetyStatus_t;

/* ADC & analog sensors */
void HAL_ReadAdcRaw(HalAdcRaw_t *out);
float HAL_ReadSicHeatsinkTempC(void); /* Decoded from eCAP4 UCC21750 APWM duty */

/* Position sensors */
uint8_t  HAL_ReadHallState(void);       /* 3-bit [W:V:U] state (valid: 1..6) */
uint16_t HAL_ReadResolverRaw16(void);   /* 16-bit angle from AD2S1210 via SPI-A */

/* PWM & Hardware Safety Latch Actuators */
void HAL_SetPwmDuties(float da, float db, float dc); /* 0.0f .. 1.0f */
void HAL_ForcePwmTripOff(void);
void HAL_EnablePwmOutputs(void);
void HAL_SetDriveEnablePin(bool enable);
void HAL_PulseSafetyLatchReset(void);
void HAL_ToggleWatchdogKick(void);

/* Safety status & diagnostics */
void HAL_ReadSafetyStatus(HalSafetyStatus_t *status);
void HAL_WriteDebugDacs(float norm_a, float norm_b); /* 0.0f .. 1.0f -> 0..3.0V */

/* Classic CAN 2.0B frame I/O */
bool HAL_CanReadRxFrame(uint32_t *id, uint8_t data[8], uint8_t *dlc);
bool HAL_CanSendTxFrame(uint16_t mailbox_idx, uint32_t id, const uint8_t data[8], uint8_t dlc);

#endif /* HAL_INVERTER_H */
