# 00 — System Requirements & Design Specifications (v1.0)

## 1. Project Target & Competition Compliance
- **Project**: Final Year Project (FYP) — Automotive 600V SiC MOSFET PMSM Motor Controller
- **Primary Ruleset**: Formula Student Electric China (**FSEC**)
- **Secondary Compatibility**: Formula Student Germany (**FSG**)
- **Core Rulebook Constraints**:
  - Maximum Tractive System (TS) DC voltage: **600 V DC**
  - Maximum competition output power: **80 kW** (FSG/FSEC TS power limit)
  - Galvanic isolation between TS (HV) and GLV (LV): target **>= 5 kVrms reinforced isolation**, **>= 8 mm creepage and clearance** on PCB across all HV/LV barriers (exceeding IEC 60664-1 Pollution Degree 2 / FSEC & FSG EV4.3 minimums for 600V working voltage).
  - Shutdown Circuit (SDC) & HVIL interlock: opening SDC must disable gate drive outputs in hardware independent of MCU software.
  - DC-link discharge: **< 60 V DC within 5 seconds** of TS shutdown (car has external discharge relay/resistor; inverter includes optional/DNI internal passive bleed + active discharge circuit for standalone bench safety & redundancy).

## 2. Dual-Operating-Point Electrical Specifications

| Parameter | Phase 1: Bench / Demo (QS Motor 20 kW) | Phase 2: Full Target (Emrax 208 HV) | Design Rating (Hardware Envelope) |
| :--- | :--- | :--- | :--- |
| **DC Bus Voltage (Nominal)** | 120 V DC | 470–550 V DC | 100–600 V DC (configurable SW UVLO) |
| **DC Bus Voltage (Max)** | 200 V DC | 600 V DC | **600 V DC operating / 800–900 V caps / 1200 V SiC** |
| **Peak Output Power** | 20 kW | Up to 80 kW (FSEC/FSG limit) | Scalable via 1x or 2x parallel SiC population |
| **Peak Phase Current** | ~200–250 Apeak (~140–175 Arms) | ~240 Arms (~340 Apeak) | **300–350 Apeak** sensing & busbar capability |
| **Switching Frequency ($f_{sw}$)** | 15–20 kHz | 15–25 kHz | 10–30 kHz capable |
| **Low-Voltage Supply (GLV)** | 12 V DC (9–16 V) | 12 V DC (9–16 V) | 9–28 V tolerant input, 36 V TVS clamp |
| **Rotor Position Feedback** | 3-Ch Hall Effect (5V) | Resolver (Sin/Cos + Excitation) | **Dual-mode on Control Board** |
| **Motor Temp Sensor** | Likely NTC (TBD) | Likely NTC / KTY84 / PT1000 | **Universal front-end (NTC default, R-configurable)** |
| **Phase Current Sensing** | 3x **LEM `HO 200-S-0100`** | 3x **LEM `HO 200-S-0100`** (`HO 250-S-0100` drop-in) | 5V, ±500 Apeak, 250 kHz BW, ≥8 mm creepage/clearance, OCD pin |
| **Vehicle Communication** | Classic CAN 2.0B (500k / 1M) | Classic CAN 2.0B (500k / 1M) | Isolated CAN 2.0B (`TI ISO1042-Q1`) |
| **Thermal Management** | Forced-air aluminum heatsink | Liquid-cooled coldplate | Coplanar flat MOSFET mounting plane |

## 3. MCU & Firmware Platform
- **MCU**: `TI TMS320F280049CPMS` (**64-pin PM LQFP**, 100 MHz C28x + FPU32 + TMU + CLA, **26 digital GPIOs [25 usable w/ 20 MHz XTAL]** + **14 external analog/AIO pins** + 3x 12-bit ADCs + 7x CMPSS, verified against TI `SPRS945H`) — using 2-pin **cJTAG**, slow status readbacks on **AIOs**, and shared `eQEP1`/Input-XBAR pins for Hall vs. Resolver ABZ.
- **Early Bring-Up Hardware**: Compatible inter-board interface so an existing **`LAUNCHXL-F280049C`** dev board can drive the Gate Driver + Power Stage during early testing before the custom Control Board is populated.
- **Primary Firmware Toolchain**: **TI Code Composer Studio (CCS) + C2000Ware DriverLib** (bare-metal multi-rate C).
- **Companion Design & Simulation Tools**:
  - **LTspice** — SiC gate-driver switching, DESAT, snubber, and analog front-end validation.
  - **MATLAB R2026a** — Loss/thermal modeling, DC-link sizing, FOC PI tuning, MTPA/Field-Weakening LUT generation (optional Simulink Embedded Coder path later).
  - **KiCad** — All PCB schematics and layouts (structured cleanly for future Altium Designer portability if desired).

## 4. Open Items to Confirm Before Schematic Freeze
- [x] LEM Hall current sensor selected: **LEM `HO 200-S-0100`** (primary; `HO 250-S-0100` pin-compatible drop-in).
- [ ] Exact QS Motor 20 kW datasheet parameters once measured/obtained (pole pairs, $R_s$, $L_d$, $L_q$, $\psi_f$, max RPM — using typical 120V 20 kW PMSM baseline for now).
- [x] Final Wolfspeed 1200V TO-247-4 choice & budget check: **12× `C3M0016120K`** locked for full 600V FSEC/FSG build (`2x C3M0021120K` verified as Phase 1/budget option; `C3M0032120K` rejected for Emrax S1 52 kW — see `docs/03_interconnect_and_sizing_report.md`).
- [ ] Connector family preference for LV harness (e.g., Molex Micro-Fit / Deutsch DTM / Amphenol AT) and HV terminals (M6/M8 busbar studs or Amphenol Radsok).
