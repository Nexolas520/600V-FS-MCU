# 600V FSEC / FSG SiC MOSFET PMSM Motor Controller (FYP)

Automotive-grade 600V DC-bus 3-phase SiC MOSFET motor controller (inverter) designed for **Formula Student Electric China (FSEC)** and **Formula Student Germany (FSG)** compatibility, built around the **TI TMS320F280049C** MCU and **Wolfspeed 1200V TO-247-4** discrete SiC MOSFETs.

## Dual-Stage Target Platform
| Stage | Target Motor | DC Bus Voltage | Position Sensor | Cooling |
| :--- | :--- | :--- | :--- | :--- |
| **Phase 1 — Bench / Demo** | QS Motor 20 kW (120V class) | 100–200 V DC | 3-Channel Hall | Forced-air aluminum heatsink |
| **Phase 2 — Full FSEC / FSG** | Emrax 208 (HV) | 550–600 V DC | Resolver | Liquid-cooled coldplate (same flat mounting plane) |

## Hardware Architecture (3-Board Modular Stack)
1. **Power Stage Board** (`hardware/kicad/power_stage_board/`): 2x parallel Wolfspeed 1200V TO-247-4 SiC MOSFET footprints per switch (12 total; flexible 1x or 2x population), 800–900V DC-link film capacitor bank, phase-leg local snubbers, optional internal discharge circuit, flat coplanar thermal interface.
2. **Gate Driver & HV Sensing Board** (`hardware/kicad/gate_driver_board/`): 6x reinforced isolated SiC gate drivers (`TI UCC21750-Q1` / `UCC21710-Q1`) with DESAT + Soft Turn-Off + Active Miller Clamp, 6x isolated `+15V/-4V` supplies, isolated HV DC-link voltage sense (`TI AMC1311-Q1`), and 3.3V inter-board header compatible with `LAUNCHXL-F280049C` for staged bring-up.
3. **Control, Feedback & Comms Board** (`hardware/kicad/control_board/`): `TI TMS320F280049CPM` (64-pin LQFP), 12V LV automotive power tree, hardware safety latch (DESAT / CMPSS / LEM-OCD / Watchdog / SDC / HVIL), isolated Classic CAN 2.0B (`TI ISO1042-Q1`), 3x **LEM `HO 200-S-0100`** phase current conditioning, dual position interface (Resolver + Hall), and universal temperature front-end (NTC default, configurable for PT1000/KTY84).

## Firmware Architecture (`firmware/`)
- **Toolchain**: TI Code Composer Studio (CCS) + C2000Ware DriverLib (bare-metal multi-rate real-time C), with **MATLAB R2026a** used for plant simulation, loss/thermal analysis, PI tuning, and MTPA/Field-Weakening LUT generation.
- **Control Loop**: Tier 0 Hardware Reflex (`< 50 ns – 2 µs`) + Tier 1 Fast FOC/SVPWM ISR (`15–25 kHz`) + Tier 2 State Machine/MTPA/Derating (`1–2 kHz`) + Tier 3 CAN/Diagnostics (`10–100 Hz`).

## Repository Map
- `docs/` — Requirements, architecture blueprint, TMS320F280049C pinmux, isolation audit, BOM, CAN DBC, bring-up plan.
- `hardware/kicad/` — Hierarchical KiCad projects for all 3 boards + shared libraries.
- `simulation/` — LTspice switching/analog testbenches and MATLAB/Simulink design scripts.
- `firmware/` — TI CCS project, modular C source (`hal/`, `bsp/`, `motor_ctrl/`, `safety/`, `comms/`), and host-side unit tests.
- `mechanical/` — KiCad STEP exports, heatsink/coldplate, laminated busbars, enclosure.

## Documentation Index
1. [00_requirements_and_specs.md](docs/00_requirements_and_specs.md)
2. [01_architecture_blueprint.md](docs/01_architecture_blueprint.md)
3. [02_pinmux_and_signals.csv](docs/02_pinmux_and_signals.csv) — Locked 64-pin `TMS320F280049CPMS` pinmux (`SPRS945H` verified)
4. [03_interconnect_and_sizing_report.md](docs/03_interconnect_and_sizing_report.md) — Step 1 MATLAB R2026a sizing & 3-board interconnect spec
5. [04_step2_power_and_gatedriver_verification.md](docs/04_step2_power_and_gatedriver_verification.md) — Step 2 LTspice DPT/DESAT/HV-sense audits & Board 1/2 KiCad ERC sign-off
6. [05_step3_control_board_verification.md](docs/05_step3_control_board_verification.md) — Step 3 LTspice LEM current-scaling audit & Board 3 Control Board KiCad ERC sign-off
7. [05_can_dbc/fsae_sic_inverter.dbc](docs/05_can_dbc/fsae_sic_inverter.dbc) — Classic CAN 2.0B (500 kbps) FSEC/FSG VCU DBC database
8. [06_step4_firmware_and_bringup_plan.md](docs/06_step4_firmware_and_bringup_plan.md) — Step 4 TI CCS/C2000Ware firmware verification (196/196 unit tests) & 4-stage hardware bring-up plan
