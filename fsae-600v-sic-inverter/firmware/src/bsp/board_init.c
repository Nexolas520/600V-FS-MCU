/**
 * @file board_init.c
 * @brief TI C2000Ware DriverLib hardware initialization for TMS320F280049CPMS.
 *
 * On TI C2000 targets (__TMS320C2000__), configures real F280049C registers via
 * C2000Ware DriverLib. On host unit-test builds (x86/gcc), compiles as a clean
 * no-op stub so the full firmware tree builds cleanly on both targets.
 */

#include "board_init.h"
#include "board_pinmap.h"
#include "../config/inverter_config.h"

#ifdef __TMS320C2000__

#include "driverlib.h"
#include "device.h"

static void bsp_init_gpio(void)
{
    /* Safe-off defaults BEFORE configuring pins as outputs */
    GPIO_writePin(PIN_DRV_EN_CMD, 0U);
    GPIO_writePin(PIN_SAFE_LATCH_RST, 0U);
    GPIO_writePin(PIN_WDT_WDI, 0U);
    GPIO_writePin(PIN_DISCH_CMD, 0U);
    GPIO_writePin(PIN_CS_FRAM_N, 1U);
    GPIO_writePin(PIN_CS_RES_N, 1U);
    GPIO_writePin(PIN_RES_SAMPLE_N, 1U);

    /* Free GPIO22 (VFBSW) & GPIO23 (VSW) from analog DC-DC mode (DCDCEN=0) */
    GPIO_setAnalogMode(PIN_WDT_WDI, GPIO_ANALOG_DISABLED);
    GPIO_setAnalogMode(PIN_DISCH_CMD, GPIO_ANALOG_DISABLED);

    /* ePWM1-3 complementary outputs */
    GPIO_setPinConfig(GPIO_0_EPWM1_A);
    GPIO_setPinConfig(GPIO_1_EPWM1_B);
    GPIO_setPinConfig(GPIO_2_EPWM2_A);
    GPIO_setPinConfig(GPIO_3_EPWM2_B);
    GPIO_setPinConfig(GPIO_4_EPWM3_A);
    GPIO_setPinConfig(GPIO_5_EPWM3_B);
    for (uint32_t p = 0U; p <= 5U; p++) {
        GPIO_setPadConfig(p, GPIO_PIN_TYPE_STD);
    }

    /* Hardware safety interlock & control pins */
    GPIO_setPinConfig(GPIO_10_GPIO10);
    GPIO_setDirectionMode(PIN_TZ_HW_FLT_N, GPIO_DIR_MODE_IN);
    GPIO_setPadConfig(PIN_TZ_HW_FLT_N, GPIO_PIN_TYPE_PULLUP);
    GPIO_setQualificationMode(PIN_TZ_HW_FLT_N, GPIO_QUAL_ASYNC);
    XBAR_setInputPin(XBAR_INPUT1, PIN_TZ_HW_FLT_N); /* TZ1 one-shot hardware trip */

    GPIO_setPinConfig(GPIO_11_GPIO11);
    GPIO_setDirectionMode(PIN_DRV_EN_CMD, GPIO_DIR_MODE_OUT);
    GPIO_setPinConfig(GPIO_12_GPIO12);
    GPIO_setDirectionMode(PIN_SAFE_LATCH_RST, GPIO_DIR_MODE_OUT);
    GPIO_setPinConfig(GPIO_22_GPIO22);
    GPIO_setDirectionMode(PIN_WDT_WDI, GPIO_DIR_MODE_OUT);
    GPIO_setPinConfig(GPIO_23_GPIO23);
    GPIO_setDirectionMode(PIN_DISCH_CMD, GPIO_DIR_MODE_OUT);

    /* Isolated gate-driver APWM temperature input (GPIO8 -> InputXBAR4 -> eCAP4) */
    GPIO_setPinConfig(GPIO_8_GPIO8);
    GPIO_setDirectionMode(PIN_GD_TEMP_APWM, GPIO_DIR_MODE_IN);
    GPIO_setQualificationMode(PIN_GD_TEMP_APWM, GPIO_QUAL_3SAMPLE);
    XBAR_setInputPin(XBAR_INPUT4, PIN_GD_TEMP_APWM);

    /* 4x Slow digital status inputs on AIOs */
    GPIO_setAnalogMode(PIN_AIO_GD_RDY_ALL, GPIO_ANALOG_DISABLED);
    GPIO_setAnalogMode(PIN_AIO_SDC_SENSE_N, GPIO_ANALOG_DISABLED);
    GPIO_setAnalogMode(PIN_AIO_LEM_OCD_STAT_N, GPIO_ANALOG_DISABLED);
    GPIO_setAnalogMode(PIN_AIO_RES_FLT_N, GPIO_ANALOG_DISABLED);
    GPIO_setDirectionMode(PIN_AIO_GD_RDY_ALL, GPIO_DIR_MODE_IN);
    GPIO_setDirectionMode(PIN_AIO_SDC_SENSE_N, GPIO_DIR_MODE_IN);
    GPIO_setDirectionMode(PIN_AIO_LEM_OCD_STAT_N, GPIO_DIR_MODE_IN);
    GPIO_setDirectionMode(PIN_AIO_RES_FLT_N, GPIO_DIR_MODE_IN);

    /* Position sensors: Resolver eQEP1 vs. 3-Ch Hall GPIO/eCAP */
#if POS_SENSOR_IS_RESOLVER
    GPIO_setPinConfig(GPIO_6_EQEP1_A);
    GPIO_setPinConfig(GPIO_7_EQEP1_B);
    GPIO_setPinConfig(GPIO_13_EQEP1_INDEX);
#else
    GPIO_setPinConfig(GPIO_6_GPIO6);
    GPIO_setPinConfig(GPIO_7_GPIO7);
    GPIO_setPinConfig(GPIO_13_GPIO13);
    GPIO_setDirectionMode(PIN_POS_A_HALL_U, GPIO_DIR_MODE_IN);
    GPIO_setDirectionMode(PIN_POS_B_HALL_V, GPIO_DIR_MODE_IN);
    GPIO_setDirectionMode(PIN_POS_I_HALL_W, GPIO_DIR_MODE_IN);
    GPIO_setQualificationMode(PIN_POS_A_HALL_U, GPIO_QUAL_6SAMPLE);
    GPIO_setQualificationMode(PIN_POS_B_HALL_V, GPIO_QUAL_6SAMPLE);
    GPIO_setQualificationMode(PIN_POS_I_HALL_W, GPIO_QUAL_6SAMPLE);
#endif

    /* SPI-A (GPIO9 = SPIA_CLK Mux 7; GPIO16 = SIMO; GPIO17 = SOMI) + CS pins */
    GPIO_setPinConfig(GPIO_9_SPIA_CLK);
    GPIO_setPinConfig(GPIO_16_SPIA_SIMO);
    GPIO_setPinConfig(GPIO_17_SPIA_SOMI);
    GPIO_setQualificationMode(PIN_SPI_CLK, GPIO_QUAL_ASYNC);
    GPIO_setQualificationMode(PIN_SPI_MOSI, GPIO_QUAL_ASYNC);
    GPIO_setQualificationMode(PIN_SPI_MISO, GPIO_QUAL_ASYNC);

    GPIO_setPinConfig(GPIO_24_GPIO24);
    GPIO_setDirectionMode(PIN_CS_FRAM_N, GPIO_DIR_MODE_OUT);
    GPIO_setPinConfig(GPIO_35_GPIO35);
    GPIO_setDirectionMode(PIN_CS_RES_N, GPIO_DIR_MODE_OUT);
    GPIO_setPinConfig(GPIO_37_GPIO37);
    GPIO_setDirectionMode(PIN_RES_SAMPLE_N, GPIO_DIR_MODE_OUT);

    /* Isolated Classic CAN 2.0B (CAN-A) */
    GPIO_setPinConfig(GPIO_32_CANA_TX);
    GPIO_setPinConfig(GPIO_33_CANA_RX);
    GPIO_setQualificationMode(PIN_CAN_RX, GPIO_QUAL_ASYNC);

    /* Telemetry UART (SCI-A) */
    GPIO_setPinConfig(GPIO_29_SCIA_TX);
    GPIO_setPinConfig(GPIO_28_SCIA_RX);
    GPIO_setQualificationMode(PIN_UART_RX, GPIO_QUAL_ASYNC);
}

static void bsp_init_adc(void)
{
    /* External 3.000 V precision reference from REF3430-Q1 on ganged VREFHI */
    ADC_setVREF(ADCA_BASE, ADC_REFERENCE_EXTERNAL, ADC_REFERENCE_3_3V);
    ADC_setVREF(ADCB_BASE, ADC_REFERENCE_EXTERNAL, ADC_REFERENCE_3_3V);
    ADC_setVREF(ADCC_BASE, ADC_REFERENCE_EXTERNAL, ADC_REFERENCE_3_3V);

    const uint32_t adc_bases[3] = {ADCA_BASE, ADCB_BASE, ADCC_BASE};
    for (uint16_t i = 0U; i < 3U; i++) {
        ADC_setPrescaler(adc_bases[i], ADC_CLK_DIV_2_0); /* 50 MHz ADCCLK */
        ADC_setInterruptPulseMode(adc_bases[i], ADC_PULSE_END_OF_CONV);
        ADC_enableConverter(adc_bases[i]);
    }
    DEVICE_DELAY_US(1000U);

    /* SOC0: Simultaneous 3-phase current sampling triggered by ePWM1 SOCA (TBCTR=0) */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN2, 15U); /* I_U */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN2, 15U); /* I_V */
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN1, 15U); /* I_W */

    /* SOC1: HV DC-Link Voltage + Motor & Board Ambient Temperatures */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER1, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN4, 20U); /* VDC */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER1, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN6, 25U); /* T_MOT */
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER1, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN4, 25U); /* T_AMB */

    /* SOC2: 12V GLV Monitor + LEM Vref Ratiometric Reference Monitor */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER2, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN4, 25U); /* V12 */
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER2, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN1, 25U); /* VREF */

    /* Fire Tier-1 FOC ISR on ADCA EOC2 (after all simultaneous SOC0/1/2 finish) */
    ADC_setInterruptSource(ADCA_BASE, ADC_INT_NUMBER1, ADC_SOC_NUMBER2);
    ADC_enableInterrupt(ADCA_BASE, ADC_INT_NUMBER1);
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
}

static void bsp_init_cmpss(void)
{
    /* Window comparators for Phase U (CMPSS1), W (CMPSS2), V (CMPSS3) HW OCP */
    const uint32_t i_cmpss[3] = {CMPSS1_BASE, CMPSS2_BASE, CMPSS3_BASE};
    for (uint16_t i = 0U; i < 3U; i++) {
        CMPSS_enableModule(i_cmpss[i]);
        CMPSS_configHighComparator(i_cmpss[i], CMPSS_INSRC_DAC);
        CMPSS_configLowComparator(i_cmpss[i], CMPSS_INSRC_DAC | CMPSS_INV_INVERTED);
        CMPSS_configDAC(i_cmpss[i], CMPSS_DACVAL_SYSCLK | CMPSS_DACREF_VDDA | CMPSS_DACSRC_SHDW);
        CMPSS_setDACValueHigh(i_cmpss[i], CMPSS_I_HIGH_DACVAL);
        CMPSS_setDACValueLow(i_cmpss[i], CMPSS_I_LOW_DACVAL);
        CMPSS_configFilterHigh(i_cmpss[i], 2U, 5U, 4U); /* ~100 ns digital deglitch */
        CMPSS_configFilterLow(i_cmpss[i], 2U, 5U, 4U);
        CMPSS_initFilterHigh(i_cmpss[i]);
        CMPSS_initFilterLow(i_cmpss[i]);
        CMPSS_configOutputsHigh(i_cmpss[i], CMPSS_TRIP_FILTER | CMPSS_TRIPOUT_FILTER);
        CMPSS_configOutputsLow(i_cmpss[i], CMPSS_TRIP_FILTER | CMPSS_TRIPOUT_FILTER);
    }

    /* CMPSS4 High Comparator: HV DC-Link Hardware Over-Voltage Protection */
    CMPSS_enableModule(CMPSS4_BASE);
    CMPSS_configHighComparator(CMPSS4_BASE, CMPSS_INSRC_DAC);
    CMPSS_configDAC(CMPSS4_BASE, CMPSS_DACVAL_SYSCLK | CMPSS_DACREF_VDDA | CMPSS_DACSRC_SHDW);
    CMPSS_setDACValueHigh(CMPSS4_BASE, CMPSS_VDC_OVP_DACVAL);
    CMPSS_configFilterHigh(CMPSS4_BASE, 4U, 8U, 6U);
    CMPSS_initFilterHigh(CMPSS4_BASE);
    CMPSS_configOutputsHigh(CMPSS4_BASE, CMPSS_TRIP_FILTER | CMPSS_TRIPOUT_FILTER);

    /* Route CMPSS1..4 trips to ePWM X-BAR TRIP4 -> Digital Compare One-Shot Trip */
    XBAR_setEPWMMuxConfig(XBAR_TRIP4, XBAR_EPWM_MUX00_CMPSS1_CTRIPH_OR_L);
    XBAR_setEPWMMuxConfig(XBAR_TRIP4, XBAR_EPWM_MUX02_CMPSS2_CTRIPH_OR_L);
    XBAR_setEPWMMuxConfig(XBAR_TRIP4, XBAR_EPWM_MUX04_CMPSS3_CTRIPH_OR_L);
    XBAR_setEPWMMuxConfig(XBAR_TRIP4, XBAR_EPWM_MUX06_CMPSS4_CTRIPH);
    XBAR_enableEPWMMux(XBAR_TRIP4, XBAR_MUX00 | XBAR_MUX02 | XBAR_MUX04 | XBAR_MUX06);
}

static void bsp_init_epwm(void)
{
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
    const uint32_t pwm_bases[3] = {EPWM1_BASE, EPWM2_BASE, EPWM3_BASE};

    for (uint16_t i = 0U; i < 3U; i++) {
        uint32_t base = pwm_bases[i];
        EPWM_setTimeBasePeriod(base, EPWM_TBPRD);
        EPWM_setPhaseShift(base, 0U);
        EPWM_setTimeBaseCounter(base, 0U);
        EPWM_setTimeBaseCounterMode(base, EPWM_COUNTER_MODE_UP_DOWN);
        EPWM_setClockPrescaler(base, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);

        /* Shadow-loaded CMPA at TBCTR=ZERO (50% neutral init) */
        EPWM_setCounterCompareShadowLoadMode(base, EPWM_COUNTER_COMPARE_A, EPWM_COMP_LOAD_ON_CNTR_ZERO);
        EPWM_setCounterCompareValue(base, EPWM_COUNTER_COMPARE_A, EPWM_TBPRD / 2U);

        /* Symmetric center-aligned active-high PWM on Channel A */
        EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_LOW,  EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
        EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);

        /* Complementary Dead-Band: 500 ns RED & FED, Active-High Complementary */
        EPWM_setDeadBandDelayMode(base, EPWM_DB_RED, true);
        EPWM_setDeadBandDelayMode(base, EPWM_DB_FED, true);
        EPWM_setDeadBandDelayPolarity(base, EPWM_DB_RED, EPWM_DB_POLARITY_ACTIVE_HIGH);
        EPWM_setDeadBandDelayPolarity(base, EPWM_DB_FED, EPWM_DB_POLARITY_ACTIVE_LOW);
        EPWM_setRisingEdgeDeadBandDelayInput(base, EPWM_DB_INPUT_EPWMA);
        EPWM_setFallingEdgeDeadBandDelayInput(base, EPWM_DB_INPUT_EPWMA);
        EPWM_setRisingEdgeDelayCount(base, EPWM_DEADBAND_TICKS);
        EPWM_setFallingEdgeDelayCount(base, EPWM_DEADBAND_TICKS);

        /* Tier-0 Hardware Trip Zone: TZ1 (HW Latch) & DCAEVT1 (CMPSS TRIP4) -> Force LOW */
        EPWM_selectDigitalCompareTripInput(base, EPWM_DC_TRIP_TRIPIN4, EPWM_DC_TYPE_DCAH);
        EPWM_setTripZoneDigitalCompareEventCondition(base, EPWM_TZ_DC_OUTPUT_A1, EPWM_TZ_EVENT_DCXH_HIGH);
        EPWM_enableTripZoneSignals(base, EPWM_TZ_SIGNAL_OSHT1 | EPWM_TZ_SIGNAL_DCAEVT1);
        EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZA, EPWM_TZ_ACTION_LOW);
        EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZB, EPWM_TZ_ACTION_LOW);

        /* Force tripped safe-off at power-up until Safety SM explicitly enables RUN */
        EPWM_forceTripZoneEvent(base, EPWM_TZ_FORCE_EVENT_OST);
    }

    /* Phase sync ePWM2 & ePWM3 to ePWM1 */
    EPWM_setSyncOutPulseMode(EPWM1_BASE, EPWM_SYNC_OUT_PULSE_ON_COUNTER_ZERO);
    EPWM_enablePhaseShiftLoad(EPWM2_BASE);
    EPWM_enablePhaseShiftLoad(EPWM3_BASE);

    /* Trigger simultaneous ADC SOC0 at valley (TBCTR = 0, midpoint of zero-vector) */
    EPWM_enableADCTrigger(EPWM1_BASE, EPWM_SOC_A);
    EPWM_setADCTriggerSource(EPWM1_BASE, EPWM_SOC_A, EPWM_SOC_TBCTR_ZERO);
    EPWM_setADCTriggerEventPrescale(EPWM1_BASE, EPWM_SOC_A, 1U);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
}

static void bsp_init_comms_and_aux(void)
{
    /* SPI-A: 10 MHz Mode 1 (CPOL=0, CPHA=1) for AD2S1210 & MB85RS64V FRAM */
    SPI_disableModule(SPIA_BASE);
    SPI_setConfig(SPIA_BASE, DEVICE_LSPCLK_FREQ, SPI_PROT_POL0PHA1, SPI_MODE_CONTROLLER, 10000000UL, 8U);
    SPI_enableModule(SPIA_BASE);

    /* CAN-A: Classic CAN 2.0B @ 500 kbps */
    CAN_initModule(CANA_BASE);
    CAN_setBitRate(CANA_BASE, DEVICE_SYSCLK_FREQ, CAN_BITRATE_BPS, 20U);
    CAN_setupMessageObject(CANA_BASE, 1U, 0x201UL, CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_RX, 0x7FFUL, CAN_MSG_OBJ_NO_FLAGS, 8U);
    CAN_setupMessageObject(CANA_BASE, 2U, 0x210UL, CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_TX, 0UL,     CAN_MSG_OBJ_NO_FLAGS, 8U);
    CAN_setupMessageObject(CANA_BASE, 3U, 0x211UL, CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_TX, 0UL,     CAN_MSG_OBJ_NO_FLAGS, 8U);
    CAN_setupMessageObject(CANA_BASE, 4U, 0x212UL, CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_TX, 0UL,     CAN_MSG_OBJ_NO_FLAGS, 8U);
    CAN_startModule(CANA_BASE);

    /* Buffered 12-bit DAC-A & DAC-B for real-time oscilloscope FOC tuning */
    DAC_setReferenceVoltage(DACA_BASE, DAC_REF_ADC_VREFHI);
    DAC_setReferenceVoltage(DACB_BASE, DAC_REF_ADC_VREFHI);
    DAC_enableOutput(DACA_BASE);
    DAC_enableOutput(DACB_BASE);

    /* CPU Timer 0: 1 kHz Tier-2 medium loop */
    CPUTimer_setPeriod(CPUTIMER0_BASE, (SYSCLK_HZ / MEDIUM_LOOP_HZ) - 1UL);
    CPUTimer_setPreScaler(CPUTIMER0_BASE, 0U);
    CPUTimer_reloadTimerCounter(CPUTIMER0_BASE);
    CPUTimer_enableInterrupt(CPUTIMER0_BASE);
    CPUTimer_startTimer(CPUTIMER0_BASE);
}

void BSP_InitAll(void)
{
    Device_init();
    Device_initGPIO();
    Interrupt_initModule();
    Interrupt_initVectorTable();

    bsp_init_gpio();
    bsp_init_adc();
    bsp_init_cmpss();
    bsp_init_epwm();
    bsp_init_comms_and_aux();
}

#else /* Host-side simulation / unit-test build */

void BSP_InitAll(void)
{
    /* No-op on host unit test runner */
}

#endif /* __TMS320C2000__ */
