# Step 4 Verification Report — TMS320F280049C Firmware Architecture, Unit Tests & Staged Bring-Up Plan

**Project:** 600 V FSEC / FSG SiC MOSFET PMSM Motor Controller (Final Year Project)  
**Target MCU:** TI `TMS320F280049CPMS` (100 MHz C28x + FPU32 + TMU0, 64-pin PM LQFP)  
**Toolchain:** TI CCS 21.0 + `ti-cgt-c2000_25.11.1.LTS` + `C2000Ware_5_00_00_00` DriverLib (Host verification via `gcc -std=c99 -O2 -Wall -Wextra -Werror`)  
**Status:** **PASSED — 196 / 196 Host C99 Unit-Test Assertions Passed (Zero Warnings) across Both Dual-Stage Profiles**

---

## 1. Firmware Module Inventory & Hardware Alignment

Every constant, GPIO pin, ADC channel, CMPSS trip threshold, and PWM dead-time in `firmware/src/` is locked 1-to-1 to the Step 1–3 MATLAB, LTspice, and KiCad deliverables:

| Module | Files | Key Responsibility & Hardware Lock |
| :--- | :--- | :--- |
| **Config** | [inverter_config.h](../firmware/src/config/inverter_config.h), [motor_params.h](../firmware/src/config/motor_params.h) | Dual-stage compile-time profiles (`TARGET_PROFILE_QS20KW_DEMO` vs `TARGET_PROFILE_EMRAX208_HV`), `20 kHz` SVPWM (`TBPRD=2500`), `500 ns` dead-time (`50` ticks), exact LTspice calibration (`2.40 mV/A` LEM, `4.588 mV/V` AMC1311 HV Vdc), CMPSS1–4 DAC trip registers, internal-model `600 Hz` d/q PI gains. |
| **BSP** | [board_pinmap.h](../firmware/src/bsp/board_pinmap.h), [board_init.h](../firmware/src/bsp/board_init.h), [board_init.c](../firmware/src/bsp/board_init.c) | Exact 64-pin `TMS320F280049CPMS` mux ([02_pinmux_and_signals.csv](02_pinmux_and_signals.csv)), clears `GPAAMSEL` on `GPIO22/23`, external `3.000 V` `VREFHI`, simultaneous `ADCA/B/C` SOC0 on `ePWM1 SOCA`, `CMPSS1–4 → ePWM X-BAR TRIP4` + `GPIO10 → TZ1` one-shot safe-off, `SPI-A` (`GPIO9/16/17`), `CAN-A` (`GPIO32/33`), `DAC-A/B`, 1 kHz `CPUTIMER0`. |
| **HAL** | [hal_inverter.h](../firmware/src/hal/hal_inverter.h), [hal_inverter.c](../firmware/src/hal/hal_inverter.c) | Decouples motor control & safety state machine from C2000Ware registers (`__TMS320C2000__`), enabling 100% host-side C99 regression testing without hardware mocks leaking into control code. |
| **FOC & Pos** | [foc_math.h](../firmware/src/motor_ctrl/foc_math.h), [foc_math.c](../firmware/src/motor_ctrl/foc_math.c) | Amplitude-invariant 3-phase Clarke + Kirchhoff sum check (`|Ia+Ib+Ic|`), Park/InvPark, conditional-integration anti-windup PI + BEMF decoupling, inscribed-circle limiter, min-max 7-segment SVPWM, MTPA + Field-Weakening + linear thermal derating, Stage-A Open-Loop V/f, and dual Position Estimator (6-sector interpolated Hall OR 16-bit `AD2S1210` Resolver). |
| **Safety SM** | [safety_sm.h](../firmware/src/safety/safety_sm.h), [safety_sm.c](../firmware/src/safety/safety_sm.c) | Deterministic 6-state FSEC/FSG machine (`INIT → OFFSET_CAL → STANDBY → READY → RUN → FAULT`), 32-bit latched fault bitmask, zero-torque launch interlock (`|T_cmd| ≤ 0.5 Nm`), `200 ms` VCU CAN heartbeat watchdog, SDC/DESAT/LEM-OCD/Kirchhoff/OVP/UVLO/OTP protection, gated `SAFE_LATCH_RST` fault clear. |
| **CAN 2.0B** | [can_protocol.h](../firmware/src/comms/can_protocol.h), [can_protocol.c](../firmware/src/comms/can_protocol.c), [fsae_sic_inverter.dbc](05_can_dbc/fsae_sic_inverter.dbc) | Classic CAN 2.0B (`500 kbps`): RX `0x201` (`VCU_CMD`, 100 Hz, E2E XOR+`0xA5` checksum + 4-bit rolling counter); TX `0x210` (`INV_STATUS_1`, 100 Hz), `0x211` (`INV_STATUS_2`, 50 Hz), `0x212` (`INV_TEMPS_FAULT`, 10 Hz). |
| **Scheduler** | [main.c](../firmware/src/main.c) | Multi-rate bare-metal scheduler: Tier 0 HW `TZ1`/`CMPSS`, Tier 1 `20 kHz` `adca1_foc_isr`, Tier 2 `1 kHz` `cpu_timer0_1khz_isr`, Tier 3 background CAN + `200 Hz` `TPS3851-Q1` watchdog kick. |
| **Build & Test** | [build_c2000.ps1](../firmware/ccs_project/build_c2000.ps1), [README_CCS.md](../firmware/ccs_project/README_CCS.md), [test_firmware.c](../firmware/tests/test_firmware.c) | Ready-to-run TI `cl2000` (`ti-cgt-c2000_25.11.1.LTS`) CLI script and `gcc` C99 host verification suite. |

---

## 2. Host-Side C99 Unit Test Verification Results

Compiled cleanly with `gcc -std=c99 -O2 -Wall -Wextra -Werror` across **both** target profiles:

| Target Profile | Assertions Passed | Assertions Failed | Verified Behaviors |
| :--- | :---: | :---: | :--- |
| **`QS_20kW_120V_Demo`** | **98** | **0** | Clarke/Park round-trip, Kirchhoff imbalance, 12-angle SVPWM line-to-line reconstruction & circle clamp, **20 kHz closed-loop PMSM electrical ODE step response** (`Id`/`Iq` tracking within `<0.5 A` at 1500 RPM), thermal derating, 6-sector Hall interpolation + `000` fault, 16-bit Resolver wraparound + `DOS/LOT` fault, FSEC/FSG zero-torque interlock + SDC trip + `>200 ms` CAN timeout + safe fault recovery, CAN E2E checksum rejection. |
| **`Emrax_208_HV`** | **98** | **0** | Same full suite at `550 V` DC bus, `10` pole pairs, `140 Nm` peak, `360 A` SW / `420 A` CMPSS OCP, `620 V` SW / `640 V` CMPSS OVP. |

---

## 3. Staged Hardware Bring-Up Plan (Zero-Smoke FSEC / FSG Protocol)

> [!CAUTION]
> **HV Safety Mandatory Rule:** Never apply >60 V DC before completing Stages A and B. Always verify the 12 V SDC emergency-stop mushroom switch kills all 6 gate-driver outputs in hardware (`< 2 µs`) before energizing HV.

### Stage A — Low-Voltage Bench Bring-Up (No HV, `LAUNCHXL-F280049C` or Board 3)
1. **Power Tree & Rails (Board 3 unmated):** Apply current-limited `12.0 V / 0.3 A` GLV bench supply to `J201`. Verify `+5V_SYS = 5.00 V ± 2%`, `+3V3_VDDIO = 3.30 V`, `+3V3_VDDA = 3.30 V`, `+3V0_VREFHI = 3.000 V ± 3 mV`, `+1V5_VMID = 1.500 V ± 2 mV`, `+1V2_VDD = 1.20 V`, and `D304` (`+3V3_PWR`) lit.
2. **cJTAG Flash & Watchdog:** Connect XDS110 in 2-pin cJTAG mode to `J101`. Flash `QS20KW_DEMO` with `-OpenLoopVf`. Confirm `WDT_WDI` toggles at `200 Hz` and `MCU_XRSn` stays steady HIGH (`3.3 V`).
3. **Hardware Safety Interlock Proof:**
   - Open `J301` (`SDC_12V_IN`) → confirm `SDC_SENSE_n` goes HIGH, `U305` (`TZ_HW_FLT_n`) latches LOW, red LED `D302` lights, and `U306` (`SN74HCS541`) forces all 6 `PWM_*_OUT` pins LOW via `R311–R316` within `< 50 ns`.
   - Re-close SDC, send CAN `0x201` with `enable=0, fault_clear=1` → confirm `SAFE_LATCH_RST` pulses `5 µs`, red LED clears, state returns to `STANDBY`.
4. **Gate Driver Bench Check (Board 2 mated to Board 3, Board 1 UNPOPULATED / disconnected):**
   - Measure all 6 isolated `MGJ2D121505SC` rails (`+15.0 V / -5.0 V` relative to each `COM`).
   - Run `CTRL_MODE_OPEN_LOOP_VF = 1` at `15 Hz` with `2.2 nF` dummy capacitive loads on each `J_GD_*` header. Verify **complementary `20 kHz` waveforms with `500 ns` dead-time** on oscilloscope and zero shoot-through overlap!
   - Ground `DESAT` pin on each `UCC21750-Q1` via `10 V` test pulse → verify Soft Turn-Off ramp (`~400 ns`), `/FLT` pulls `GD_FLT_n` LOW, and Board 3 latches fault immediately.

### Stage B — Double-Pulse Test (DPT) on Power Stage + Gate Driver (`100 V → 200 V → 600 V`)
1. **Setup:** Mate Board 1 (`power_stage_board`, `C3M0016120K` mounted on insulated AlN pad + heatsink) and Board 2 (`gate_driver_board`). Connect a `100 µH` air-core inductive load across the high-side switch; keep high-side gate shorted to `-5 V` (`COM`). Use a **high-voltage differential probe** across `Vds` and a **Rogowski / coaxial shunt** for `Id`.
2. **Stepwise HV Ramp:**
   - **100 V DC (current-limited bench PSU):** Trigger double pulse (`t1 = 15 µs`, `toff = 5 µs`, `t2 = 5 µs`) → verify clean `Vgs` (`-4.5 V / +15 V`), zero high-side Miller false turn-on (`Vgs_HS < 0 V`), and `Vds` overshoot `< 20%`.
   - **200 V DC (Phase 1 max):** Repeat DPT up to `200 A` turn-off → verify parallel MOSFET current sharing (`ΔI < 5%`) and `AMC1311-Q1` `VDC_BUS_SENSE` linearity (`200 V → 0.918 V`).
   - **600 V DC (Phase 2 competition rated):** Repeat DPT up to `280–340 A` → confirm `Vds_pk < 850 V` (well below `1200 V` SiC breakdown; LTspice predicted `750 V` @ `278 A`), and perform one controlled **short-circuit DESAT trip test** at `300 V` confirming `< 1.5 µs` STO clearing without damage.
3. **Discharge Verification:** Disconnect HV PSU at `600 V` → measure time to `< 60 V` (verify `< 5.0 s` with active/external discharge per FSEC/FSG EV4.10).

### Stage C — Phase 1 Closed-Loop FOC Spin (120 V QS Motor 20 kW, Hall, Air Heatsink)
1. **Board 3 Phase 1 Population:** Populate `R634–R636` (`0 Ω`), DNI `R631–R633`, set `R641 = 10.0 kΩ` (NTC), install `J402` CAN `120 Ω` jumper. Flash `QS20KW_DEMO` (`CTRL_MODE_OPEN_LOOP_VF = 0`).
2. **Sensor Polarity & Zero-Angle Alignment:**
   - Power at `48 V DC` (current-limited `5 A`). Verify `OFFSET_CAL` completes with all 3 LEM channels within `2048 ± 30` counts.
   - Inject `10 A` DC d-axis alignment pulse (`theta_e = 0`) → spin rotor slowly by hand and verify Hall state order (`1 → 3 → 2 → 6 → 4 → 5`) increases `theta_e` monotonically; record `zero_offset_rad`.
3. **Closed-Loop Current & Torque Spin:**
   - Connect USB-CAN adapter (SavvyCAN / VCU simulator) loaded with [fsae_sic_inverter.dbc](05_can_dbc/fsae_sic_inverter.dbc).
   - Send `0x201` (`enable=1, torque=0 Nm`) → verify `INV_STATUS_1` transitions `READY → RUN`.
   - Ramp `torque_cmd` (`2 Nm → 10 Nm → 30 Nm` at `120 V DC`) while monitoring `DAC_DBG_A` (`Iq`) and `DAC_DBG_B` (`theta_e`) on oscilloscope; verify smooth sinusoidal phase currents and zero Kirchhoff/OCP faults.
   - Test **CAN timeout fault** (unplug CAN bus while spinning) → verify clean coast-down and `FLT_CAN_TIMEOUT` within `200 ms`.

### Stage D — Phase 2 Competition Scale-Up (600 V Emrax 208 HV, Resolver, Liquid Coldplate)
1. **Board 3 Phase 2 Swap:** Swap `0 Ω` mux to `R631–R633` (DNI `R634–R636`), populate `AD2S1210` + `ALM2402-Q1` + `8.192 MHz` XTAL, set `R641 = 2.00 kΩ` (KTY84/PT1000). Bolt identical Board 1 power plane onto liquid coldplate (`≥ 6 L/min` water/glycol).
2. **Resolver Excitation & Zero Calibration:** Verify `7 Vpp` `10 kHz` differential excitation at `J601` (`EXC+`/`EXC-`), confirm `RES_FLT_n = HIGH`, lock rotor at d-axis alignment (`theta_e = 0`), record exact 16-bit `AD2S1210` electrical zero offset into `MB85RS64V` SPI FRAM.
3. **Full-Power Dyno & Thermal Validation:** Flash `EMRAX208_HV`. Ramp DC bus `200 V → 400 V → 550 V → 600 V` on dynamometer; verify `140 Nm` peak torque (`80 kW` FSEC/FSG limit), Field-Weakening above base speed (`3500–5000 RPM`), thermal derating ramp (`110–135 °C`), and full FSEC/FSG technical scrutineering sign-off.
