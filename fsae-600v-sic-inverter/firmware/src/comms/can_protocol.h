/**
 * @file can_protocol.h
 * @brief Classic CAN 2.0B (11-bit standard ID, 500 kbps) FSEC/FSG VCU Protocol.
 *
 * Matches docs/05_can_dbc/fsae_sic_inverter.dbc bit-for-bit.
 */

#ifndef CAN_PROTOCOL_H
#define CAN_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

#define CAN_ID_VCU_CMD          (0x201UL) /* RX: 100 Hz VCU torque & control */
#define CAN_ID_INV_STATUS_1     (0x210UL) /* TX: 100 Hz state, Vdc, torque, RPM */
#define CAN_ID_INV_STATUS_2     (0x211UL) /* TX:  50 Hz Id, Iq, Irms, ModIndex */
#define CAN_ID_INV_TEMPS_FAULT  (0x212UL) /* TX:  10 Hz temps, 12V GLV, fault hi, derate */

typedef struct {
    float    torque_cmd_nm;     /* Signed torque command [Nm], 0.1 Nm/LSB */
    uint16_t speed_limit_rpm;   /* Max speed clamp [RPM] */
    bool     enable_req;        /* 1 = Enable inverter RUN */
    bool     fault_clear_req;   /* 1 = Request latched fault reset */
    bool     direction_rev;     /* 0 = Forward, 1 = Reverse */
    uint8_t  rolling_counter;   /* 4-bit alive counter (0..15) */
} CanVcuCmd_t;

typedef struct {
    uint8_t  state;
    uint16_t fault_flags_lo;
    float    vdc_v;
    float    torque_est_nm;
    int16_t  speed_rpm;
} CanInvStatus1_t;

typedef struct {
    float    id_a;
    float    iq_a;
    float    irms_a;
    float    mod_index_pct;
} CanInvStatus2_t;

typedef struct {
    float    temp_sic_c;
    float    temp_motor_c;
    float    temp_board_c;
    float    v12_glv_v;
    uint16_t fault_flags_hi;
    float    derate_pct;
} CanInvTempsFault_t;

/** @brief Compute 8-bit XOR+salt E2E checksum over bytes 0..6 */
uint8_t CAN_ComputeChecksum(const uint8_t data[7]);

/** @brief Pack & unpack VCU Command (0x201) with E2E checksum validation */
void CAN_PackVcuCmd(const CanVcuCmd_t *cmd, uint8_t data[8]);
bool CAN_UnpackVcuCmd(const uint8_t data[8], CanVcuCmd_t *out);

/** @brief Pack inverter TX telemetry frames (0x210, 0x211, 0x212) */
void CAN_PackStatus1(const CanInvStatus1_t *st, uint8_t data[8]);
void CAN_PackStatus2(const CanInvStatus2_t *st, uint8_t data[8]);
void CAN_PackTempsFault(const CanInvTempsFault_t *st, uint8_t data[8]);

#endif /* CAN_PROTOCOL_H */
