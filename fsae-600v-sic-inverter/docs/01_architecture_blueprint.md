# 600V FSEC / FSG SiC PMSM Motor Controller — Master Architecture Blueprint (v1.0)

> [!NOTE]
> **Status:** Architecture v1.0 Locked — Ready for Step-by-Step Schematic & Simulation Execution.  
> **Repository Root:** `C:\Users\heiha\.gemini\antigravity\scratch\fsae-600v-sic-inverter`

---

## 1. Confirmed System Strategy

This inverter is architected as a **dual-operating-point, 3-board modular stack** so you can safely bring up and demo on a **100–200 V DC QS Motor (20 kW, Hall, forced-air heatsink)** using your existing **`LAUNCHXL-F280049C`** dev board first, and then scale directly to a **550–600 V DC Emrax 208 (Resolver, liquid coldplate)** for **FSEC China & FSG** competition rules without redesigning the core architecture.

### Key Architectural Decisions Locked in v1.0
1. **3-Board Modular Stack**:
   - **Board 1 — Power Stage Board**: Flat coplanar mounting plane for 12x Wolfspeed TO-247-4 SiC MOSFETs (2x parallel per switch, flexible 1x/2x population), 800–900V DC-link film caps, local snubbers, and optional/DNI internal discharge.
   - **Board 2 — Gate Driver & HV Sensing Board**: 6x isolated SiC gate drivers + 6x isolated `+15V/-4V` supplies + isolated HV DC-link voltage sense, exposing a clean **3.3V inter-board header** that mates with **either** your custom Control Board **or** a simple breakout to your **`LAUNCHXL-F280049C`** dev board!
   - **Board 3 — Control, Feedback & Comms Board**: `TMS320F280049CPM` (**64-pin LQFP**), 12V LV power tree, hardware safety latch (SDC/HVIL/Watchdog/DESAT/CMPSS/LEM-OCD), isolated Classic CAN 2.0B, 3x **LEM `HO 200-S-0100`** current conditioning, dual position interface (Resolver + Hall sharing 3x `eQEP1`/Input-XBAR pins), and universal motor temperature front-end (NTC default, R-configurable for PT1000/KTY84).
2. **Budget-Smart Wolfspeed 1200V Strategy (Shared TO-247-4 Footprint)**:
   - All Wolfspeed Gen3 1200V discrete `C3Mxxxx120K` parts share the identical **TO-247-4 Kelvin-Source** pinout and **`+15V / -4V`** gate drive voltage.
   - Designing for **2x parallel footprints per switch** with **individual $R_{G,\text{on}} / R_{G,\text{off}}$ resistors per MOSFET** lets you choose based on budget & stock:
     - **Budget / Demo Build**: 2x `C3M0032120K` (32 m$\Omega$, ~16 m$\Omega$ effective per switch, great thermal spreading & lowest cost) *or* 1x `C3M0021120K` (21 m$\Omega$, 6 MOSFETs total) for 100–200V bench bring-up.
     - **Full 600V FSEC / FSG Build**: 2x `C3M0016120K` (16 m$\Omega$, ~8 m$\Omega$ effective) or 2x `C3M0021120K` (~10.5 m$\Omega$ effective).
3. **Cooling-Agnostic Power Layout**:
   - All TO-247-4 packages mount coplanar on the underside/edge with high-voltage ceramic thermal pads ($\text{Al}_2\text{O}_3$ or AlN, $\ge 3\text{ kV}$ isolation). Bolt onto a **forced-air aluminum heatsink** for the demo, then drop the exact same PCB onto a **liquid-cooled coldplate** later.
4. **FSEC China + FSG Dual Compliance**:
   - $\ge 8\text{ mm}$ creepage/clearance across all HV/LV isolation barriers (with milled slots where appropriate), clear HV/LV silkscreen demarcation, hardware SDC/HVIL interlock, and optional/DNI internal `< 60 V in 5 s` discharge stage alongside the car's external discharge relay.

---

## 2. Hardware System Architecture (3-Board Stack)

```mermaid
flowchart LR
    subgraph B1 ["Board 1: Power Stage (HV up to 600V DC, Coplanar Heatsink/Coldplate)"]
        DC_IN["HV DC+ / DC- Input"]
        DCLINK["DC-Link Film Cap Bank (800-900V)\n+ Local Phase Snubbers\n+ Optional DNI Discharge"]
        PWR["3-Phase Half-Bridges\n6x Switch Positions x 2 Parallel\nWolfspeed C3Mxxxx120K (TO-247-4)"]
        LEM["3x Isolated LEM Hall\nPhase Current Sensors (U, V, W)"]
        MOTOR["Motor Output\n(QS 20kW Demo / Emrax 208)"]
        DC_IN --> DCLINK --> PWR --> LEM --> MOTOR
    end

    subgraph B2 ["Board 2: Gate Driver & HV Sense (>= 8mm Isolation Barrier)"]
        GD["6x TI UCC21750-Q1 / UCC21710-Q1\n(DESAT + STO + Miller Clamp + APWM Temp)"]
        ISOPWR["6x Isolated +15V/-4V DC-DC\n(Low C_iso < 10 pF)"]
        VSENSE["HV Resistor Divider\n+ TI AMC1311-Q1 Isolated Vdc Amp"]
        HDR["3.3V Inter-Board Interface Header\n(Mates to Control Board OR LAUNCHXL-F280049C)"]
        DCLINK --> VSENSE --> HDR
        HDR --> GD --> PWR
        ISOPWR --> GD
        GD -- "/FLT, RDY, APWM" --> HDR
    end

    subgraph B3 ["Board 3: Control, Feedback & Comms (12V GLV -> 5V / 3.3V)"]
        LVPWR["12V Auto Power Tree\n(PFET RevPol + 36V TVS + 5V Buck + 3.3V + 3.0V VREF)"]
        SAFE["Hardware Safety Latch\n(DESAT /FLT + CMPSS + TPS3851 WDT + 12V SDC/HVIL)"]
        MCU["TI TMS320F280049CPM (64-pin PM)\nePWM1-3, 3x ADC, CMPSS, eQEP/Hall, eCAP, CAN-A, cJTAG"]
        ISENSE["3x LEM Analog Conditioning\n(0-3.0V -> ADC-A/B/C + CMPSS OCP)"]
        POS["Dual Position Frontend\nCh A: AD2S1210 Resolver (SPI/eQEP)\nCh B: 3x Hall Schmitt/RC (eCAP/GPIO)"]
        TEMP["Universal Motor Temp Frontend\n(NTC Default / PT1000 / KTY84 R-Selectable)"]
        CAN["Isolated Classic CAN 2.0B\n(TI ISO1042-Q1 + CMC + TVS)"]
        DBG["XDS110 JTAG + UART + SPI FRAM"]
    end

    HDR <--> SAFE
    HDR <--> MCU
    LEM --> ISENSE --> MCU
    MOTOR -. "Resolver or Hall" .-> POS --> MCU
    MOTOR -. "NTC/PT1000/KTY84" .-> TEMP --> MCU
    LVPWR --> MCU
    LVPWR --> ISOPWR
    MCU <--> SAFE
    MCU <--> CAN
    MCU <--> DBG
```

---

## 3. Schematic Module Breakdown & Locked Component Candidates

| Board | KiCad Sub-Sheet | Key Components | Engineering Notes |
| :--- | :--- | :--- | :--- |
| **Power Stage** | `01_power_halfbridges` | 6x2 `Wolfspeed C3M0021120K` / `C3M0016120K` / `C3M0032120K` (TO-247-4) | Identical TO-247-4 footprint; individual $R_{G,\text{on}}/R_{G,\text{off}}$ per parallel MOSFET; coplanar mounting for air heatsink or liquid coldplate. |
| **Power Stage** | `02_dclink_discharge` | 800–900V DC-Link Polypropylene Film Caps (`TDK B3277x` / `KEMET C4AQ`), 1200V snubbers, DNI HV bleed/discharge | Sized for 600V full-scale; works seamlessly at 100–200V demo; passive bleed + optional active discharge fits FSEC/FSG rules. |
| **Gate Driver** | `03_gate_driver_6ch` | 6x `TI UCC21750-Q1` (or `UCC21710-Q1`), 1200V ultrafast DESAT diodes (`STTH112`), external Miller clamp | 5.7 kVrms, 150 V/ns CMTI, >8 mm creepage; `AIN` $\to$ `APWM` carries isolated heatsink NTC temperature across HV barrier. |
| **Gate Driver** | `04_iso_gate_power` | 6x `+15V/-4V` isolated SiC DC-DC (`Murata MGJ2` / `RECOM R12P21503D` / `Mornsun QA121C-121504`) | Low coupling capacitance (`< 10 pF`) suppresses common-mode switching currents back into LV control logic. |
| **Gate Driver** | `05_hv_vdc_sense` | Series 1206 HV resistor divider + `TI AMC1311-Q1` (or `AMC3330-Q1`) + `OPA365` | 0–650V full-scale (~0.16 V/LSB on 12-bit ADC) — accurate for both 120V demo and 600V FSEC/FSG. |
| **Control** | `01_mcu_f280049c` | `TI TMS320F280049CPMS` (**64-pin PM LQFP**), 20 MHz crystal, 2-pin cJTAG XDS110, SPI FRAM | Verified against `SPRS945H`: uses all 25 usable digital GPIOs + 4 AIO digital status inputs + 10 analog/DAC pins (`docs/02_pinmux_and_signals.csv`). |
| **Control** | `02_lv_power_tree` | PFET rev-pol, `SMBJ36A` TVS, `TI LMR36520-Q1` (12V $\to$ 5V), `TPS7B84-Q1` (3.3V), `REF3430-Q1` (3.0V VREF) | Dedicated low-noise analog `VDDA` & `VREFHI` rail separated from digital switching noise. |
| **Control** | `03_safety_interlock` | `TI TPS3851-Q1` window watchdog, opto-isolated 12V SDC/HVIL sense, `SN74HCS` fault latch + PWM enable buffer | Hardware-enforced gate disable independent of CPU; clean status flags readable by MCU. |
| **Control** | `04_can_isolated` | `TI ISO1042-Q1` + isolated 5V DC-DC (`B0505S-1WR3`) + `ACT45B-510` CMC + `PESD2CAN` + split 60 $\Omega$ term | Classic CAN 2.0B (500 kbps / 1 Mbps); galvanic isolation prevents chassis ground loops with VCU/BMS. |
| **Control** | `05_current_voltage_sense` | 3x **LEM `HO 200-S-0100`** (5V, $\pm 500\text{ A}_{\text{peak}}$, 250 kHz, $\ge 8\text{ mm}$ creepage, JST PHR-5; drop-in `HO 250-S-0100`), `TLV9062-Q1` scaling + anti-aliasing RC | Scaled from 0.5–4.5V to 0–3.0V centered at 1.5V -> `ADC-A/B/C` + `CMPSS`; sensor `OCD` open-drain pin wired to Hardware Safety Latch! |
| **Control** | `06_position_temp_sense` | **Pos A**: `AD2S1210` + `ALM2402-Q1` (Resolver); **Pos B**: 3x Hall 5V pull-up + RC + `SN74HCS14`; **Temp**: Configurable NTC/PT1000/KTY84 | Supports QS Motor (Hall + NTC) immediately and Emrax 208 (Resolver + NTC/KTY84) without a control-board respin. |

---

## 4. Firmware Architecture (`TI CCS + C2000Ware DriverLib`)

### Multi-Rate Real-Time Execution Flow

```mermaid
flowchart TD
    subgraph T0 ["Tier 0: Hardware Reflex (< 50 ns - 2 us, Zero CPU)"]
        HW_FLT["DESAT /FLT | CMPSS OCP/OVP | 12V SDC Open | WDT Trip"] --> TZ["ePWM Trip Zone (One-Shot) + HW Buffer Disable"]
        TZ --> SAFE_OUT["All 6 SiC Gates Pulled to -4V (Safe Off)"]
    end

    subgraph T1 ["Tier 1: Fast FOC ISR (15-25 kHz, ePWM1 SOCA -> ADC EOC)"]
        ADC_READ["1. Simultaneous ADC (Ia, Ib, Ic, Vdc)\n+ Position Read (Hall Interpolator OR Resolver AD2S1210)"]
        FAST_CHK["2. Fast SW Fault Check (Ia+Ib+Ic, OCP, OVP)"]
        CP["3. Clarke & Park Transform (C28x TMU)"]
        PI["4. Id / Iq PI Regulators + Decoupling + Anti-Windup"]
        SVPWM["5. Voltage Circle Limit -> Inv Park -> SVPWM -> ePWM1-3"]
        ADC_READ --> FAST_CHK --> CP --> PI --> SVPWM
    end

    subgraph T2 ["Tier 2: Medium Loop (1-2 kHz, CPU Timer0)"]
        SM["State Machine (INIT -> STANDBY -> READY -> RUN -> FAULT)"]
        MTPA["Torque Ref -> Thermal Derating -> MTPA / Field Weakening (Id*, Iq*)"]
        SM --> MTPA
    end

    subgraph T3 ["Tier 3: Background Loop (10-100 Hz, main while-loop)"]
        CAN_RX["CAN RX (VCU Cmd + Heartbeat Timeout)"]
        CAN_TX["CAN TX (RPM, Torque, Vdc, Irms, Temps, Fault Bitmask)"]
        DIAG["FRAM Fault Log + Watchdog Pet + UART/CCS Telemetry"]
        CAN_RX --> CAN_TX --> DIAG
    end

    MTPA -. "Id*, Iq*" .-> PI
    CAN_RX -. "T_cmd, En" .-> SM
    FAST_CHK -- "Trip" --> TZ
```

### Dual-Profile Configuration (`firmware/src/config/`)
A single compile-time profile flag (`#define TARGET_PROFILE_QS20KW_DEMO` vs `#define TARGET_PROFILE_EMRAX208_HV`) cleanly switches:
- Position driver (`POS_MODE_HALL` with 6-step + speed-interpolated angle vs `POS_MODE_RESOLVER` over `AD2S1210`).
- Voltage & current limits (`VDC_MIN_READY`, `VDC_OVP_LIMIT`, `I_PHASE_PEAK_MAX`).
- Motor constants ($R_s, L_d, L_q, \psi_f$, pole pairs, PI gains, MTPA/FW tables generated by MATLAB).

---

## 5. Recommended Step-by-Step Build & Bring-Up Roadmap

1. **Step 1 — System Sizing & Pinmux (MATLAB + Docs)**: Run loss/thermal & DC-link capacitor sizing in MATLAB R2026a for both 120V/20 kW and 600V/80 kW; lock the **64-pin `TMS320F280049CPM`** pinmux (`docs/02_pinmux_and_signals.csv`) and the **3-board interconnect header** (compatible with `LAUNCHXL-F280049C`).
2. **Step 2 — Gate Driver & Power Stage Schematics + LTspice Verification**: Design Boards 1 & 2 in KiCad; simulate Wolfspeed TO-247-4 switching ($R_{G,\text{on}}/R_{G,\text{off}}$, Miller clamp, DESAT blanking) in LTspice before layout.
3. **Step 3 — Control, Feedback & CAN Schematics (Board 3)**: Complete KiCad hierarchical sheets for MCU, 12V LV power tree, safety latch, LEM current sensing, dual Resolver/Hall, universal temp, and isolated CAN 2.0B + run automated KiCad ERC.
4. **Step 4 — Firmware Skeleton & Staged Bring-Up (CCS + C2000Ware)**:
   - Stage A: Open-loop `V/f` & Trip-Zone fault verification on `LAUNCHXL-F280049C` (no HV).
   - Stage B: Double-Pulse Test (DPT) on Power Stage + Gate Driver (100V $\to$ 200V $\to$ 600V).
   - Stage C: Closed-loop FOC spin on 120V QS Motor (Hall) $\to$ full CAN VCU integration $\to$ scale to Emrax 208 (Resolver).
