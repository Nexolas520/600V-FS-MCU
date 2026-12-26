# 04 — Step 2 Verification Report: Power Stage (Board 1), Gate Driver (Board 2) & LTspice Audits

> [!NOTE]
> **Status:** Step 2 Complete & Verified (**LTspice 24.1.6** Native Windows Solves + **KiCad 10.0.1** Hierarchical Schematics with **0 ERC Errors & 0 ERC Warnings**).

---

## 1. LTspice 24.1.6 Hardware Verification Results

All three SPICE testbenches in [simulation/ltspice/](../simulation/ltspice/) were executed natively in LTspice 24.1.6 (`STRICT_REAL_SOLVE = True`):

### 1.1 Half-Bridge Double-Pulse Test ([01_sic_halfbridge_dpt.cir](../simulation/ltspice/01_sic_halfbridge_dpt.cir))
- **Setup**: $V_{DC} = 600\text{ V}$, $2\times$ parallel `Wolfspeed C3M0016120K` (TO-247-4 Kelvin Source, $L_{KS} = 1.0\text{ nH}$, $L_{loop} = 18\text{ nH}$), $+15\text{ V}/-4\text{ V}$ gate drive, individual $R_{G,\text{on}} = 4.7\,\Omega$ / $R_{G,\text{off}} = 2.2\,\Omega$, Active Miller Clamp ($0.8\,\Omega$), local $100\text{ nF}/1200\text{ V} + 0.5\,\Omega$ phase snubber, plus intentional $5\%$ $R_{DS(on)}$ and $0.5\text{ nH}$ layout mismatch.
- **Measured Results**:

| Metric | LTspice Measured Value | Design Limit / Target | Status |
| :--- | :---: | :---: | :---: |
| Hard-Switched Load Current ($t = 56.9\,\mu\text{s}$) | **277.95 A** | $\ge 250\text{ A}$ | **PASS** |
| Parallel Sharing (`Q_L1` vs `Q_L2` Peak) | **139.43 A** vs **139.13 A** (0.22% diff) | $< 5\%$ imbalance | **PASS** |
| Peak Turn-Off Overshoot ($V_{DS,\text{pk}}$) | **750.04 V** (+150 V overshoot) | $< 950\text{ V}$ (1200 V rated, 450 V margin) | **PASS** |
| High-Side Miller False Turn-On Spike ($V_{GS,\text{pk}}$) | **-3.48 V** (+0.52 V bump over -4 V) | $< +1.0\text{ V}$ ($V_{GS(th)} = 2.4\text{ V}$) | **PASS** |
| High-Side Turn-Off Undershoot ($V_{GS,\text{min}}$) | **-4.77 V** | $> -8.0\text{ V}$ abs min | **PASS** |
| Switching Energies (Pair @ 600V, 278A) | **$E_{off} = 2.22\text{ mJ}$**, **$E_{on} = 2.01\text{ mJ}$** | Matches Step 1 loss budget | **PASS** |

### 1.2 TI `UCC21750-Q1` DESAT & Soft Turn-Off Audit ([02_ucc21750_desat_sto.cir](../simulation/ltspice/02_ucc21750_desat_sto.cir))
- **Design Catch & Tuning**: Initial $C_{blk} = 56\text{ pF}$ tripped in 57 ns due to HV diode $C_j \cdot dV/dt$ capacitive displacement coupling during a $600\text{ V}/100\text{ ns}$ transient. Increasing to **$C_{blk} = 120\text{ pF}$ (C0G/NP0)** with $R_{desat} = 1.0\text{ k}\Omega$ and $2\times$ `STTH112` HV diodes cleanly rejects switching spikes while maintaining sub-microsecond fault detection:
  - **Normal Conduction ($300\text{ A}_{peak}$, $V_{DS} = 3.0\text{ V}$)**: $V_{DESAT} = \mathbf{4.65\text{ V}}$ ($4.35\text{ V}$ margin below $9.0\text{ V}$ trip — zero nuisance trips).
  - **Short-Circuit Detection ($t_{SC} = 4.00\,\mu\text{s}$)**: Trips $9.0\text{ V}$ threshold in **`700.2 ns`** ($t = 4.700\,\mu\text{s}$), latching `/FLT` to `0.0016 V`.
  - **400 mA Soft Turn-Off (STO) Ramp**: Discharges parallel SiC gates from $+15\text{ V}$ to $+2.0\text{ V}$ in **`413.5 ns`** (total SC clearing time **`1.11 µs`**, safely below Wolfspeed's $\sim 2\,\mu\text{s}$ SCWT) and clamps cleanly to `-4.32 V`.

### 1.3 Isolated 0–650 V HV DC-Link Voltage Sense ([03_amc1311_hv_vsense.cir](../simulation/ltspice/03_amc1311_hv_vsense.cir))
- **Chain**: $4\times 220\text{ k}\Omega$ ($880\text{ k}\Omega$, 0.1%, 1206 HV) / $2.70\text{ k}\Omega$ (0.1%) $\to$ `TI AMC1311-Q1` ($G = 1.0$, $V_{CM} = 1.44\text{ V}$) $\to$ `TI OPA365` diff-to-SE ($10\text{ k}\Omega / 15\text{ k}\Omega$, $G = 1.50$, $C_f = 220\text{ pF}$, $f_c = 48.2\text{ kHz}$) $\to$ `BAT54S` clamp + $100\,\Omega / 4.7\text{ nF}$ ADC RC filter.
- **Measured DC Transfer Function**:
  - `120 V` (Phase 1 QS Demo): **`0.551 V`**
  - `550 V` (Phase 2 Emrax S1): **`2.523 V`**
  - `600 V` (Phase 2 Max): **`2.753 V`**
  - `650 V` (Full Scale): **`2.982 V`** (`AMC1311 VIN = 1.988 V < 2.000 V` linear limit, `4.588 mV/V`, `0.159 V/LSB`).

---

## 2. KiCad 10.0.1 Hierarchical Schematics & ERC Sign-Off

Both boards share the custom project symbol library [FSAE_Lib.kicad_sym](../hardware/kicad/libs/symbols/FSAE_Lib.kicad_sym) (linked via project `sym-lib-table`) and passed automated **`kicad-cli sch erc`** with **zero errors and zero warnings**:

| Board | Root Schematic | Sub-Sheets | ERC Errors | ERC Warnings | BOM Export |
| :--- | :--- | :--- | :---: | :---: | :--- |
| **Board 1 — Power Stage** | [power_stage_board.kicad_sch](../hardware/kicad/power_stage_board/power_stage_board.kicad_sch) | [01_power_halfbridges.kicad_sch](../hardware/kicad/power_stage_board/01_power_halfbridges.kicad_sch)<br>[02_dclink_discharge.kicad_sch](../hardware/kicad/power_stage_board/02_dclink_discharge.kicad_sch) | **0** | **0** | [bom_power_stage.csv](../hardware/kicad/power_stage_board/bom_power_stage.csv) |
| **Board 2 — Gate Driver & HV Sense** | [gate_driver_board.kicad_sch](../hardware/kicad/gate_driver_board/gate_driver_board.kicad_sch) | [03_gate_driver_6ch.kicad_sch](../hardware/kicad/gate_driver_board/03_gate_driver_6ch.kicad_sch)<br>[04_iso_gate_power.kicad_sch](../hardware/kicad/gate_driver_board/04_iso_gate_power.kicad_sch)<br>[05_hv_vdc_sense.kicad_sch](../hardware/kicad/gate_driver_board/05_hv_vdc_sense.kicad_sch) | **0** | **0** | [bom_gate_driver.csv](../hardware/kicad/gate_driver_board/bom_gate_driver.csv) |

### HV Isolation & Safety Design Features Implemented in Schematics
1. **$\ge 8\text{ mm}$ Reinforced HV/LV Isolation Barrier** visually demarcated across all 6 `UCC21750-Q1` channels, all 6 `MGJ2D121505SC` isolated DC-DC supplies, `B0505S-1WR3`, `AMC1311-Q1`, and the optional/DNI `VO3120` active discharge driver.
2. **6 Physically Separated 5-Pin Gate-Drive Mezzanine Headers** (`J101/J102/J201/J202/J301/J302` on Board 1 $\leftrightarrow$ `J301..J306` on Board 2) preserve $\ge 10\text{ mm}$ HV spacing between phase-leg switching nodes and keep parallel gate-loop inductance `< 10 nH`.
3. **Individual Gate Resistors per Parallel MOSFET** (`4.7 Ω` ON / `2.2 Ω` OFF / `10 kΩ` $R_{GS}$ per TO-247-4) eliminate parasitic gate-ringing oscillation between parallel SiC dies.
4. **Heatsink NTC Across HV Barrier**: Board 1 `RT101` (`10k NTC B3950`) $\to$ `J109` $\to$ Board 2 `J307` $\to$ Channel 4 (`VL`) `UCC21750-Q1` `AIN` $\to$ `APWM` $\to$ `J1` Pin 17 (`GD_TEMP_APWM`).
