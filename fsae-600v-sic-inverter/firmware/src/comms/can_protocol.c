/**
 * @file can_protocol.c
 * @brief Little-endian Classic CAN 2.0B frame packing/unpacking with E2E checksum.
 */

#include "can_protocol.h"

static void put_u16_le(uint8_t *buf, uint16_t val)
{
    buf[0] = (uint8_t)(val & 0xFFU);
    buf[1] = (uint8_t)((val >> 8U) & 0xFFU);
}

static uint16_t get_u16_le(const uint8_t *buf)
{
    return (uint16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8U));
}

static int16_t clamp_i16(float x)
{
    if (x >  32767.0f) return  32767;
    if (x < -32768.0f) return -32768;
    return (int16_t)x;
}

static uint16_t clamp_u16(float x)
{
    if (x < 0.0f)     return 0U;
    if (x > 65535.0f) return 65535U;
    return (uint16_t)x;
}

static int8_t clamp_i8(float x)
{
    if (x >  127.0f) return  127;
    if (x < -128.0f) return -128;
    return (int8_t)x;
}

static uint8_t clamp_u8(float x)
{
    if (x < 0.0f)   return 0U;
    if (x > 255.0f) return 255U;
    return (uint8_t)x;
}

uint8_t CAN_ComputeChecksum(const uint8_t data[7])
{
    uint8_t csum = 0xA5U;
    for (uint8_t i = 0U; i < 7U; i++) {
        csum ^= data[i];
    }
    return csum;
}

void CAN_PackVcuCmd(const CanVcuCmd_t *cmd, uint8_t data[8])
{
    int16_t t_raw = clamp_i16(cmd->torque_cmd_nm * 10.0f);
    put_u16_le(&data[0], (uint16_t)t_raw);
    put_u16_le(&data[2], cmd->speed_limit_rpm);
    uint8_t flags = 0U;
    if (cmd->enable_req)      flags |= (1U << 0U);
    if (cmd->fault_clear_req) flags |= (1U << 1U);
    if (cmd->direction_rev)   flags |= (1U << 2U);
    data[4] = flags;
    data[5] = (uint8_t)(cmd->rolling_counter & 0x0FU);
    data[6] = 0U;
    data[7] = CAN_ComputeChecksum(data);
}

bool CAN_UnpackVcuCmd(const uint8_t data[8], CanVcuCmd_t *out)
{
    if (CAN_ComputeChecksum(data) != data[7]) {
        return false; /* E2E checksum mismatch — reject corrupted CAN frame! */
    }
    int16_t t_raw        = (int16_t)get_u16_le(&data[0]);
    out->torque_cmd_nm   = (float)t_raw * 0.1f;
    out->speed_limit_rpm = get_u16_le(&data[2]);
    out->enable_req      = ((data[4] & (1U << 0U)) != 0U);
    out->fault_clear_req = ((data[4] & (1U << 1U)) != 0U);
    out->direction_rev   = ((data[4] & (1U << 2U)) != 0U);
    out->rolling_counter = (uint8_t)(data[5] & 0x0FU);
    return true;
}

void CAN_PackStatus1(const CanInvStatus1_t *st, uint8_t data[8])
{
    data[0] = st->state;
    data[1] = (uint8_t)(st->fault_flags_lo & 0xFFU);
    put_u16_le(&data[2], clamp_u16(st->vdc_v * 10.0f));
    put_u16_le(&data[4], (uint16_t)clamp_i16(st->torque_est_nm * 10.0f));
    put_u16_le(&data[6], (uint16_t)st->speed_rpm);
}

void CAN_PackStatus2(const CanInvStatus2_t *st, uint8_t data[8])
{
    put_u16_le(&data[0], (uint16_t)clamp_i16(st->id_a * 10.0f));
    put_u16_le(&data[2], (uint16_t)clamp_i16(st->iq_a * 10.0f));
    put_u16_le(&data[4], clamp_u16(st->irms_a * 10.0f));
    data[6] = clamp_u8(st->mod_index_pct);
    data[7] = 0U;
}

void CAN_PackTempsFault(const CanInvTempsFault_t *st, uint8_t data[8])
{
    data[0] = (uint8_t)clamp_i8(st->temp_sic_c);
    data[1] = (uint8_t)clamp_i8(st->temp_motor_c);
    data[2] = (uint8_t)clamp_i8(st->temp_board_c);
    data[3] = clamp_u8(st->v12_glv_v * 10.0f);
    put_u16_le(&data[4], st->fault_flags_hi);
    data[6] = clamp_u8(st->derate_pct);
    data[7] = 0U;
}
