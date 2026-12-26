# Step 3 Verification Report — Control Board (Board 3) Hierarchical KiCad Schematics & LEM Analog Audit

**Project:** 600 V FSEC / FSG SiC MOSFET PMSM Motor Controller (Final Year Project)  
**Target Hardware:** Board 3 — Control, Hardware Safety Interlock, Isolated CAN 2.0B & Sensor Board (`hardware/kicad/control_board/`)  
**Verification Tools:** KiCad 10.0.1 (`kicad-cli` ERC, PDF Plotter, BOM Exporter), Native LTspice 24.1.6  
**Status:** **PASSED — 0 ERC Errors, 0 ERC Warnings across ALL 3 Boards (14 Schematic Sheets Total)**

---

## 1. Executive Summary

Step 3 completes the full electrical schematic capture for **Board 3 (`control_board`)**, finishing the entire 3-board modular hardware stack alongside Board 1 (`power_stage_board`) and Board 2 (`gate_driver_board`). Every signal on the 64-pin **`TMS320F280049CPMS`** MCU matches [02_pinmux_and_signals.csv](../docs/02_pinmux_and_signals.csv) 1-to-1, and the 24-pin board-to-board socket `J1` (`J_CTRL_GD_2x12`) matches Board 2's header `J201` pin-for-pin.

| Verification Check | Tool / Solver | Scope | Result |
| :--- | :--- | :--- | :--- |
| **LEM Current Scaling Audit** | LTspice 24.1.6 (`04_lem_current_scaling.cir`) | `±500 A` DC sweep w/ `+20 mV` `Vref` drift | **PASS** (`0.3000–2.7000 V`, `1.5000 V` @ `0 A`, 100% CMRR drift rejection) |
| **Board 3 Schematic ERC** | KiCad 10.0.1 (`kicad-cli sch erc`) | `control_board.kicad_sch` (7 sheets, 169 parts) | **PASS — 0 Errors, 0 Warnings (`erc_clean: true`)** |
| **Board 2 Regression ERC** | KiCad 10.0.1 (`kicad-cli sch erc`) | `gate_driver_board.kicad_sch` (4 sheets) | **PASS — 0 Errors, 0 Warnings (`erc_clean: true`)** |
| **Board 1 Regression ERC** | KiCad 10.0.1 (`kicad-cli sch erc`) | `power_stage_board.kicad_sch` (3 sheets) | **PASS — 0 Errors, 0 Warnings (`erc_clean: true`)** |
| **Visual Inspection** | Rendered A3/A4 PDF (all 7 pages) | Orthogonal routing, title blocks, text legibility | **PASS — All 7 sheets visually audited & clean** |

---

## 2. Native LTspice 24.1.6 Audit — LEM `HO 200-S-0100` Precision Differential Scaling

Netlist: [04_lem_current_scaling.cir](../simulation/ltspice/04_lem_current_scaling.cir)

### Circuit Topology (Board 3 Sheet 5, 3× Identical Channels: Phases U, V, W)
- **Sensor:** LEM `HO 200-S-0100` (`+5 V` supply, JST PHR-5 connector `J501–J503`), output $V_{out} = V_{ref} + 0.004 \cdot I_p$, measuring $\pm 500\text{ A}_{peak}$ (`0.50–4.50 V`), open-drain active-low `OCD_n` at $\pm 586\text{ A}$.
- **Differential Stage (`U501–U503`, TI `TLV9061-Q1`):** $R_{in} = 20.0\text{ k}\Omega$ (0.1%), $R_f = 12.0\text{ k}\Omega$ (0.1%) $\rightarrow G = 0.600\text{ V/V}$, $C_f = 100\text{ pF}$ C0G ($f_c = 132.6\text{ kHz}$), biased at precision $+1.500\text{ V}$ midpoint (`+1V5_VMID`, derived from `REF3430-Q1` `3.000 V` via `10.0 kΩ / 10.0 kΩ` 0.1% divider + `TLV9061-Q1` buffer `U204`).
- **ADC/CMPSS Protection:** `100 Ω + 1 nF` C0G anti-alias/kickback filter ($f_c = 1.59\text{ MHz}$ — fast enough for `<1 µs` internal CMPSS window trip) + `BAT54S` dual Schottky rail clamps (`D501–D503`).

### Measured LTspice 24.1.6 Results (with `+20 mV` Injected LEM `Vref = 2.52 V` Drift)

| Primary Current $I_p$ | Ideal Target $V_{ADC}$ | LTspice Measured `V(adc_in)` | Error vs Ideal | Margin to `0–3.000 V` `VREFHI` |
| :---: | :---: | :---: | :---: | :---: |
| **`-500 A`** | `0.3000 V` | **`0.299995 V`** | `-4.8 µV` | `+300 mV` (headroom to `-625 A`) |
| **`-250 A`** | `0.9000 V` | **`0.899986 V`** | `-14.4 µV` | Linear `2.40 mV/A` |
| **`0 A`** (w/ `+20 mV` `Vref` drift) | `1.5000 V` | **`1.499976 V`** | **`-24.0 µV`** | **Zero drift leakage (`>58 dB` CMRR)** |
| **`+250 A`** | `2.1000 V` | **`2.099966 V`** | `-33.6 µV` | Linear `2.40 mV/A` |
| **`+350 A`** (Phase 2 Emrax Peak) | `2.3400 V` | **`2.339963 V`** | `-37.4 µV` | `+660 mV` |
| **`+500 A`** (Full Scale) | `2.7000 V` | **`2.699957 V`** | `-43.2 µV` | `+300 mV` (headroom to `+625 A`) |

---

## 3. Board 3 Hierarchical Schematic Architecture

Project Directory: `hardware/kicad/control_board/`  
Shared Symbol Library: [FSAE_Lib.kicad_sym](../hardware/kicad/libs/symbols/FSAE_Lib.kicad_sym) (51 symbols total; 100% backwards-compatible with Boards 1 & 2)  
Exported BOM: [bom_control_board.csv](../hardware/kicad/control_board/bom_control_board.csv) (169 component instances, 100% verified KiCad 10 footprints)

| Page | Schematic File | Page Size | Key Circuits & Design Highlights |
| :---: | :--- | :---: | :--- |
| **1/7** | [control_board.kicad_sch](../hardware/kicad/control_board/control_board.kicad_sch) | A3 | Root sheet, 24-pin `J1` (`J_CTRL_GD_2x12` socket matching Board 2 `J201`), 6 hierarchical blocks, direct orthogonal `03_Safety_Interlock ↔ 01_MCU` signal bus, root ERC power-flag reference block. |
| **2/7** | [01_mcu_f280049c.kicad_sch](../hardware/kicad/control_board/01_mcu_f280049c.kicad_sch) | A3 | Complete 64-pin **`TMS320F280049CPMS`** (`U101`, `LQFP-64_10x10mm_P0.5mm`), `VREGENZ=VSS` (internal 1.2 V VREG w/ `24.1 µF` VDD decoupling), `20.000 MHz` `≤30 ppm` automotive XTAL (`Y101` + `18 pF`), 2-pin cJTAG header (`J101`, mandatory `2.2 kΩ` TMS PU, `4.7 kΩ / 47 nF` XRSn), Flash Boot `10 kΩ` pull-ups on `GPIO24` & `GPIO32`, **`MB85RS64V`** 64-kbit SPI FRAM (`U102`) on SPI-A (`33 Ω` series damping), UART header (`J102`), FOC DAC test points (`TP101/TP102`). |
| **3/7** | [02_lv_power_tree.kicad_sch](../hardware/kicad/control_board/02_lv_power_tree.kicad_sch) | A3 | 12 V GLV input (`J201`), `2 A` 1812 fuse (`F201`), `SMBJ36A` automotive load-dump TVS (`D201`), `SQJ407EP` PFET reverse-polarity protection (`Q201` + `BZX84C12` + `100 kΩ`), TI **`LMR36520-Q1`** 65 V/2 A synchronous buck (`12 V → +5V_SYS`), TI **`TPS7B8433-Q1`** automotive LDO (`+5V_SYS → +3V3_VDDIO`), `600 Ω @ 100 MHz` ferrite filter (`FB201 → +3V3_VDDA`), single-point Kelvin star-ground tie `R201` (`0 Ω` `GND_DIG ↔ GND_ANA`), TI **`REF3430-Q1`** `3.000 V` Kelvin precision reference (`+3V0_VREFHI`), `TLV9061-Q1` unity-buffered `+1V5_VMID`, and `90.9 kΩ / 10.0 kΩ` `V12_GLV_SENSE` divider. |
| **4/7** | [03_safety_interlock.kicad_sch](../hardware/kicad/control_board/03_safety_interlock.kicad_sch) | A3 | Opto-isolated 12 V FSEC/FSG SDC/HVIL input (`J301` + `1.2 kΩ` + `TLP291` `U301` → `SDC_SENSE_n`), TI **`TPS3851-Q1`** automotive window watchdog (`U302`, kicked by `WDT_WDI`, driving `MCU_XRSn` & `WDT_OK_n`), hardware fault aggregator **`SN74HCS08-Q1`** (`U303`) + Schmitt inverter **`SN74LVC14A-Q1`** (`U304`) + D-FF Hardware Safety Latch **`SN74HCS74-Q1`** (`U305`), **`SN74HCS541-Q1`** 6-Ch PWM enable buffer (`U306`) with `6× 10 kΩ` safe-off pull-downs (`R311–R316`) blocking MCU power-up/reset glitches, and Fault/Enable/Power LEDs (`D302–D304`). |
| **5/7** | [04_can_isolated.kicad_sch](../hardware/kicad/control_board/04_can_isolated.kicad_sch) | A4 | Red dashed `≥8.0 mm` galvanic isolation barrier, Mornsun **`B0505S-1WR3`** isolated 5 V/5 V DC-DC (`PS401`), TI **`ISO1042-Q1`** 5 kVrms isolated Classic CAN 2.0B/FD transceiver (`U401`), `ACT45B-510` common-mode choke (`L401`), `PESD2CAN` automotive ESD TVS (`D401`), jumper-selectable split termination (`60 Ω + 60 Ω + 4.7 nF/100 V` via `J402`), and 3-pin Vehicle CAN connector (`J401`). |
| **6/7** | [05_current_voltage_sense.kicad_sch](../hardware/kicad/control_board/05_current_voltage_sense.kicad_sch) | A3 | 3× identical LEM `HO 200-S-0100` JST PHR-5 channels (`J501–J503` + `TLV9061-Q1` `U501–U503` + `20 kΩ / 12 kΩ / 100 pF` + `100 Ω / 1 nF` + `BAT54S`), wired-OR `LEM_OCD_STAT_n` pull-up (`R561`), ratiometric `LEM_VREF_MON` (`10 kΩ / 15 kΩ` scaling `2.50 V → 1.50 V`), and local `VDC_BUS_SENSE` (`100 Ω / 4.7 nF / BAT54S`) MCU clamp. |
| **7/7** | [06_position_temp_sense.kicad_sch](../hardware/kicad/control_board/06_position_temp_sense.kicad_sch) | A3 | **Path A (Phase 2 Emrax 208 HV):** Analog Devices **`AD2S1210`** 10-to-16-bit RDC (`U601`, `8.192 MHz` XTAL `Y601`, `VDRIVE=+3V3_VDDIO`, SPI-A + `A/B/NM` emulation, diode-OR `DOS`/`LOT` → `RES_FLT_n`) + TI **`ALM2402-Q1`** 12 V dual high-current excitation buffer (`U602`, `J601`). **Path B (Phase 1 QS 20 kW):** 5-pin 5 V Hall header (`J602`) + `10 kΩ` PU + `1 kΩ / 1 nF` RC + **`SN74LVC14A-Q1`** (`U603`, 5 V-tolerant Schmitt double-inverted to preserve polarity). **0 Ω Mux:** `R631–R633` (Emrax) vs `R634–R636` (Hall). **Universal Temp:** `J603` + `R641` bias from `+3V0_VREFHI` + `BAT54S` (`TEMP_MOTOR`) + onboard `RT601` (`TEMP_BOARD_AMB`). |

---

## 4. Hardware Safety Interlock Truth Table (Sheet 3)

Any single fault asynchronously drops `ALL_FLT_OK` (`U303` Pin 8) LOW, clearing `U305` (`SN74HCS74-Q1` Pin 1 `1~CLR`) in `<15 ns` — independent of MCU firmware execution:

| Fault / Control Input | Healthy State | Fault Action | Latched Hardware Effect (`U305` `1Q = TZ_HW_FLT_n`) |
| :--- | :---: | :---: | :--- |
| **`GD_FLT_n`** (6× `UCC21750` DESAT / UVLO) | HIGH (`3.3 V`) | Goes LOW on DESAT (`1.11 µs`) | Clears `U305` → `TZ_HW_FLT_n = 0` (`<50 ns` ePWM `TZ1`), `GD_RST_EN = 0`, `PWM_OE_n = 1` (Hi-Z + `10 kΩ` PD) |
| **`LEM_OCD_STAT_n`** (3× LEM `HO 200-S` `±586 A`) | HIGH (`3.3 V`) | Goes LOW on overcurrent | Clears `U305` → Immediate hardware gate disable + MCU `TZ1` |
| **`SDC_SENSE_n`** (12 V FSEC/FSG SDC Opto) | LOW (`0 V`, Closed) | Goes HIGH when SDC opens (`SDC_OK=0`) | Clears `U305` → Immediate hardware gate disable (FSEC/FSG compliant) |
| **`WDT_OK_n`** (`TPS3851-Q1` Window WDT) | HIGH (`3.3 V`) | Goes LOW on missed/early kick | Clears `U305` → Immediate hardware gate disable + `MCU_XRSn` reset |
| **`DRV_EN_CMD`** (MCU `GPIO11`, `10 kΩ` PD) | HIGH to run | LOW at reset / idle | `GD_RST_EN = TZ_HW_FLT_n AND DRV_EN_CMD = 0` → blocks `SN74HCS541` & Board 2 gate drivers during boot |
| **`SAFE_LATCH_RST`** (MCU `GPIO12`, `10 kΩ` PD) | Rising edge pulse | Only succeeds if `ALL_FLT_OK = 1` | Re-arms `U305` (`1Q = 1`) after operator/VCU fault acknowledge |

---

## 5. Dual-Stage BOM Population Matrix (Phase 1 QS Motor vs. Phase 2 Emrax 208 HV)

One single Control Board PCB supports both motor stages via 0 Ω resistor swaps and one bias resistor value:

| RefDes | Phase 1 (Bench / Demo: QS Motor 20 kW) | Phase 2 (Competition: Emrax 208 HV) | Function |
| :--- | :--- | :--- | :--- |
| **`R631, R632, R633`** | **DNI** | **Populate `0 Ω` (0603)** | Connect `AD2S1210` `A / B / NM` to `GPIO6 / GPIO7 / GPIO13` |
| **`R634, R635, R636`** | **Populate `0 Ω` (0603)** | **DNI** | Connect 5 V Hall `U / V / W` (conditioned via `U603`) to `GPIO6 / GPIO7 / GPIO13` |
| **`U601, U602, Y601, J601`** | Optional / DNI for Phase 1 | **Populate** | Resolver-to-Digital Converter & 12 V Excitation Driver |
| **`R641`** | **`10.0 kΩ` 0.1%** (10 kΩ NTC) | **`2.00 kΩ` 0.1%** (Emrax KTY84 / PT1000) | Universal motor temperature sensor bias resistor to `+3V0_VREFHI` |
| **`J402`** | **Jumper Installed** (Bench 120 Ω) | Jumper per vehicle CAN bus topology | Split `60 Ω + 60 Ω + 4.7 nF` CAN 2.0B bus termination |

---

## 6. Readiness for Step 4

All 3 hardware boards (`power_stage_board`, `gate_driver_board`, `control_board` — 14 schematic sheets, 3 exported BOMs, 4 native LTspice simulations, and 1 native MATLAB R2026a sizing suite) are complete and **100% ERC-clean (`0 errors / 0 warnings`)**. The project is ready to proceed to **Step 4: TI CCS + C2000Ware Firmware Skeleton & Staged Hardware Bring-Up Plan**.
