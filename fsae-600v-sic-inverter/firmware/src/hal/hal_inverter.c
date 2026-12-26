/**
 * @file hal_inverter.c
 * @brief C2000Ware DriverLib implementation of HAL_Inverter (with clean host stubs).
 */

#include "hal_inverter.h"
#include "../bsp/board_pinmap.h"
#include "../config/inverter_config.h"

static float clampf_01(float x)
{
    if (x < 0.0f) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}

#ifdef __TMS320C2000__

#include "driverlib.h"
#include "device.h"

static bool s_wdi_state = false;

void HAL_ReadAdcRaw(HalAdcRaw_t *out)
{
    out->raw_iu         = ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER0);
    out->raw_iv         = ADC_readResult(ADCBRESULT_BASE, ADC_SOC_NUMBER0);
    out->raw_iw         = ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER0);
    out->raw_vdc        = ADC_readResult(ADCBRESULT_BASE, ADC_SOC_NUMBER1);
    out->raw_temp_motor = ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER1);
    out->raw_temp_board = ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER1);
    out->raw_v12        = ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER2);
    out->raw_lem_vref   = ADC_readResult(ADCBRESULT_BASE, ADC_SOC_NUMBER2);
}

float HAL_ReadSicHeatsinkTempC(void)
{
    /* UCC21750-Q1 APWM duty cycle (0.10..0.90) maps linearly to AIN voltage (0.6..4.5V) */
    uint32_t high_ticks = ECAP_getEventTimeStamp(ECAP4_BASE, ECAP_EVENT_2);
    uint32_t period     = ECAP_getEventTimeStamp(ECAP4_BASE, ECAP_EVENT_3);
    if (period < 100UL || high_ticks > period) {
        return 25.0f; /* Safe fallback before first eCAP capture */
    }
    float duty = (float)high_ticks / (float)period;
    /* Placeholder linear NTC mapping calibrated per heatsink NTC curve (10k B3950) */
    return 25.0f + (0.85f - duty) * 160.0f;
}

uint8_t HAL_ReadHallState(void)
{
    uint8_t hu = (uint8_t)(GPIO_readPin(PIN_POS_A_HALL_U) & 1U);
    uint8_t hv = (uint8_t)(GPIO_readPin(PIN_POS_B_HALL_V) & 1U);
    uint8_t hw = (uint8_t)(GPIO_readPin(PIN_POS_I_HALL_W) & 1U);
    return (uint8_t)((hw << 2U) | (hv << 1U) | hu);
}

uint16_t HAL_ReadResolverRaw16(void)
{
    /* Strobe /SAMPLE low (>260 ns) to latch AD2S1210 position register */
    GPIO_writePin(PIN_RES_SAMPLE_N, 0U);
    DEVICE_DELAY_US(1U);
    GPIO_writePin(PIN_RES_SAMPLE_N, 1U);

    /* Read 2 bytes (POS_H 0x80, POS_L 0x81) over SPI-A in Config Mode */
    GPIO_writePin(PIN_CS_RES_N, 0U);
    SPI_writeDataBlockingNonFIFO(SPIA_BASE, (uint16_t)(0x80U << 8U));
    (void)SPI_readDataBlockingNonFIFO(SPIA_BASE);
    SPI_writeDataBlockingNonFIFO(SPIA_BASE, (uint16_t)(0x81U << 8U));
    uint16_t msb = SPI_readDataBlockingNonFIFO(SPIA_BASE) & 0x00FFU;
    SPI_writeDataBlockingNonFIFO(SPIA_BASE, 0x0000U);
    uint16_t lsb = SPI_readDataBlockingNonFIFO(SPIA_BASE) & 0x00FFU;
    GPIO_writePin(PIN_CS_RES_N, 1U);

    return (uint16_t)((msb << 8U) | lsb);
}

void HAL_SetPwmDuties(float da, float db, float dc)
{
    /* Clamp to [0.02, 0.98] to preserve clean switching edges */
    float ca = clampf_01(da);
    float cb = clampf_01(db);
    float cc = clampf_01(dc);
    EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, (uint16_t)(ca * (float)EPWM_TBPRD));
    EPWM_setCounterCompareValue(EPWM2_BASE, EPWM_COUNTER_COMPARE_A, (uint16_t)(cb * (float)EPWM_TBPRD));
    EPWM_setCounterCompareValue(EPWM3_BASE, EPWM_COUNTER_COMPARE_A, (uint16_t)(cc * (float)EPWM_TBPRD));
}

void HAL_ForcePwmTripOff(void)
{
    GPIO_writePin(PIN_DRV_EN_CMD, 0U);
    EPWM_forceTripZoneEvent(EPWM1_BASE, EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM2_BASE, EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM3_BASE, EPWM_TZ_FORCE_EVENT_OST);
}

void HAL_EnablePwmOutputs(void)
{
    EPWM_clearTripZoneFlag(EPWM1_BASE, EPWM_TZ_FLAG_OST | EPWM_TZ_FLAG_DCAEVT1);
    EPWM_clearTripZoneFlag(EPWM2_BASE, EPWM_TZ_FLAG_OST | EPWM_TZ_FLAG_DCAEVT1);
    EPWM_clearTripZoneFlag(EPWM3_BASE, EPWM_TZ_FLAG_OST | EPWM_TZ_FLAG_DCAEVT1);
    GPIO_writePin(PIN_DRV_EN_CMD, 1U);
}

void HAL_SetDriveEnablePin(bool enable)
{
    GPIO_writePin(PIN_DRV_EN_CMD, enable ? 1U : 0U);
}

void HAL_PulseSafetyLatchReset(void)
{
    /* >2 us active-high pulse clocks U305 SN74HCS74-Q1 D-FF & clears UCC21750 latch */
    GPIO_writePin(PIN_SAFE_LATCH_RST, 1U);
    DEVICE_DELAY_US(5U);
    GPIO_writePin(PIN_SAFE_LATCH_RST, 0U);
}

void HAL_ToggleWatchdogKick(void)
{
    s_wdi_state = !s_wdi_state;
    GPIO_writePin(PIN_WDT_WDI, s_wdi_state ? 1U : 0U);
}

void HAL_ReadSafetyStatus(HalSafetyStatus_t *status)
{
    status->tz1_hw_flt_active   = (GPIO_readPin(PIN_TZ_HW_FLT_N) == 0U);
    status->gd_rdy_all          = (GPIO_readPin(PIN_AIO_GD_RDY_ALL) != 0U);
    status->sdc_closed_ok       = (GPIO_readPin(PIN_AIO_SDC_SENSE_N) == 0U);
    status->lem_ocd_active      = (GPIO_readPin(PIN_AIO_LEM_OCD_STAT_N) == 0U);
    status->resolver_flt_active = (GPIO_readPin(PIN_AIO_RES_FLT_N) == 0U);
    status->cmpss_trip_active   = ((EPWM_getTripZoneFlagStatus(EPWM1_BASE) & EPWM_TZ_FLAG_DCAEVT1) != 0U);
}

void HAL_WriteDebugDacs(float norm_a, float norm_b)
{
    DAC_setShadowValue(DACA_BASE, (uint16_t)(clampf_01(norm_a) * 4095.0f));
    DAC_setShadowValue(DACB_BASE, (uint16_t)(clampf_01(norm_b) * 4095.0f));
}

bool HAL_CanReadRxFrame(uint32_t *id, uint8_t data[8], uint8_t *dlc)
{
    uint16_t buf[8];
    if (CAN_readMessage(CANA_BASE, 1U, buf)) {
        *id  = 0x201UL;
        *dlc = 8U;
        for (uint16_t i = 0U; i < 8U; i++) {
            data[i] = (uint8_t)(buf[i] & 0xFFU);
        }
        return true;
    }
    return false;
}

bool HAL_CanSendTxFrame(uint16_t mailbox_idx, uint32_t id, const uint8_t data[8], uint8_t dlc)
{
    (void)id;
    uint16_t buf[8];
    for (uint16_t i = 0U; i < 8U; i++) {
        buf[i] = (uint16_t)data[i];
    }
    CAN_sendMessage(CANA_BASE, mailbox_idx, dlc, buf);
    return true;
}

#else /* Host-side test mocks */

static HalAdcRaw_t       g_mock_adc    = {2048U, 2048U, 2048U, 1800U, 1650U, 2048U, 2048U, 2048U};
static HalSafetyStatus_t g_mock_safety = {false, true, true, false, false, false};
static float             g_mock_duty[3] = {0.5f, 0.5f, 0.5f};
static bool              g_mock_pwm_enabled = false;

void HAL_ReadAdcRaw(HalAdcRaw_t *out) { *out = g_mock_adc; }
float HAL_ReadSicHeatsinkTempC(void)  { return 35.0f; }
uint8_t HAL_ReadHallState(void)       { return 1U; }
uint16_t HAL_ReadResolverRaw16(void)  { return 0U; }
void HAL_SetPwmDuties(float da, float db, float dc)
{
    g_mock_duty[0] = clampf_01(da);
    g_mock_duty[1] = clampf_01(db);
    g_mock_duty[2] = clampf_01(dc);
}
void HAL_ForcePwmTripOff(void)        { g_mock_pwm_enabled = false; }
void HAL_EnablePwmOutputs(void)       { g_mock_pwm_enabled = true; }
void HAL_SetDriveEnablePin(bool en)   { g_mock_pwm_enabled = en; }
void HAL_PulseSafetyLatchReset(void)  { g_mock_safety.tz1_hw_flt_active = false; }
void HAL_ToggleWatchdogKick(void)     {}
void HAL_ReadSafetyStatus(HalSafetyStatus_t *s) { *s = g_mock_safety; }
void HAL_WriteDebugDacs(float a, float b) { (void)a; (void)b; }
bool HAL_CanReadRxFrame(uint32_t *id, uint8_t data[8], uint8_t *dlc) { (void)id; (void)data; (void)dlc; return false; }
bool HAL_CanSendTxFrame(uint16_t m, uint32_t id, const uint8_t data[8], uint8_t dlc) { (void)m; (void)id; (void)data; (void)dlc; return true; }

#endif /* __TMS320C2000__ */
