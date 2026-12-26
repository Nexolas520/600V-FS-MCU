# 03 — Step 1 System Sizing, Pinmux Verification & 3-Board Interconnect Specification

> [!NOTE]
> **Status:** Step 1 Complete & Verified (MATLAB R2026a Electro-Thermal/DC-Link Solve + Official TI `SPRS945H` Rev. H March 2026 & `SPRUII7B` Datasheet Audits).  
> **Companion Files:**
> - MATLAB Script: [step1_inverter_sizing.m](../simulation/matlab/step1_inverter_sizing.m)
> - Trade-Study CSV: [step1_mosfet_trade_study.csv](../simulation/matlab/results/step1_mosfet_trade_study.csv)
> - Locked 64-Pin MCU Pinmux: [02_pinmux_and_signals.csv](02_pinmux_and_signals.csv)

---

## 1. MATLAB R2026a Loss & Electro-Thermal Sizing (`Wolfspeed 1200V TO-247-4`)

### 1.1 Physics Model & Assumptions
- **Switching Frequency**: $f_{sw} = 20\text{ kHz}$ nominal (swept $10\text{--}30\text{ kHz}$), dead-time $t_{dt} = 300\text{ ns}$, gate drive $+15\text{ V} / -4\text{ V}$ ($\Delta V_{GS} = 19\text{ V}$).
- **Conservative Body-Diode Commutation**: Uses Wolfspeed internal body-diode $E_{on}/E_{off}$ benchmarks (with $1.25\times$ external $R_G$ scaling for controlled $dV/dt$) and $5\%$ static current-sharing imbalance derating for $2\times$ parallel devices.
- **Self-Consistent Electro-Thermal Coupling**: Iterates $T_j \leftrightarrow R_{DS(on)}(T_j)$ until convergence (`< 0.001 °C`) or thermal runaway (`> 250 °C` clamp).
- **Thermal Stack**:
  - **Phase 1 (Air Heatsink)**: $R_{\theta SA} = 0.10\,^\circ\text{C/W}$ total forced-air aluminum heatsink ($C_{th} = 1620\text{ J/K}$), $T_{amb} = 35^\circ\text{C}$, $\text{Al}_2\text{O}_3$ ceramic pad ($R_{\theta CS} = 0.35\,^\circ\text{C/W}$ per TO-247-4).
  - **Phase 2 (Liquid Coldplate)**: $R_{\theta SA} = 0.015\,^\circ\text{C/W}$ total water-glycol coldplate ($C_{th} = 3170\text{ J/K}$), worst-case track coolant $T_{coolant} = 55^\circ\text{C}$, **AlN** ceramic pad ($R_{\theta CS} = 0.16\,^\circ\text{C/W}$ per TO-247-4, $\ge 3\text{ kV}$ isolation).

### 1.2 Key Trade-Study Results (`2x Parallel` = 12 MOSFETs vs `1x` = 6 MOSFETs)

| Operating Point | MOSFET Config | Total Loss (W) | Loss / FET (W) | Eff. (%) | $T_{sink}$ (°C) | $T_{case}$ (°C) | $T_j$ (°C) | Margin to 175°C | Verdict ($T_j \le 150^\circ\text{C}$) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **P1 Cont** (120V, 10 kW, 95 Arms, Air) | `2x C3M0032120K` | 765.3 | 63.8 | 92.89 | 111.5 | 133.9 | 161.9 | +13.1 | Borderline (>150°C) |
| **P1 Cont** (120V, 10 kW, 95 Arms, Air) | **`2x C3M0021120K`** | 425.6 | 35.5 | 95.92 | 77.6 | 90.0 | **101.3** | **+73.7** | **PASS** |
| **P1 Cont** (120V, 10 kW, 95 Arms, Air) | **`2x C3M0016120K`** | 316.1 | 26.3 | 96.94 | 66.6 | 75.8 | **82.4** | **+92.6** | **PASS** |
| **P1 Peak 10s** (120V, 20 kW, 160 Arms, Air) | **`2x C3M0021120K`** | 1446.5 | 120.5 | 93.26 | 71.9 | 114.1 | **152.6** | +22.4 | Marginal (OK w/ AlN) |
| **P1 Peak 10s** (120V, 20 kW, 160 Arms, Air) | **`2x C3M0016120K`** | 964.7 | 80.4 | 95.40 | 69.0 | 97.1 | **117.2** | **+57.8** | **PASS** |
| **P2 S1 Cont** (550V, 52 kW, 140 Arms, Liq) | `2x C3M0032120K` | 1871.5 | 156.0 | 96.53 | 83.1 | 108.0 | 176.6 | -1.6 | **FAIL (Runaway)** |
| **P2 S1 Cont** (550V, 52 kW, 140 Arms, Liq) | **`2x C3M0021120K`** | 1154.3 | 96.2 | 97.83 | 72.3 | 87.7 | **118.5** | **+56.5** | **PASS** |
| **P2 S1 Cont** (550V, 52 kW, 140 Arms, Liq) | **`2x C3M0016120K`** | 907.1 | 75.6 | **98.29** | 68.6 | 80.7 | **99.6** | **+75.4** | **PASS (Recommended)** |
| **P2 S2 Peak 5s** (600V, 240 Arms, Liq @ 72°C) | `2x C3M0021120K` | 4407.9 | 367.3 | 94.78 | 76.9 | 135.7 | >250 | Runaway | **Derate to $\le 185\text{ A}_{rms}$** |
| **P2 S2 Peak 5s** (600V, 240 Arms, Liq @ 72°C) | `2x C3M0016120K` | 3349.9 | 279.2 | 95.98 | 75.3 | 120.0 | 189.8 | -14.8 | **Cap at $\le 210\text{ A}_{rms}$ or 2 s** |

*(All `1x` 6-MOSFET populations thermally run away above ~60 Arms steady-state and are strictly restricted to low-current initial bring-up & Double-Pulse Testing.)*

### 1.3 Engineering Takeaways & Locked MOSFET Selection
1. **80 kW Competition Power Envelope vs. Launch Torque Current**:
   - At $V_{dc} = 600\text{ V}$ ($V_{LL,rms} \approx 403\text{ V}$ at $M = 0.95$, $\text{PF} = 0.90$), the FSEC/FSG **80 kW** power limit requires only **$I_{phase,rms} = 127.4\text{ A}_{rms}$** ($152.8\text{ A}_{rms}$ even at a depleted 500 V pack!).
   - Therefore, **`2x C3M0016120K` (12 FETs)** runs the **full 80 kW FSEC/FSG competition limit continuously** at $T_j \approx 99\text{--}108^\circ\text{C}$ ($\eta > 98.2\%$), and **`2x C3M0021120K`** runs 80 kW continuously at $T_j \approx 118\text{--}128^\circ\text{C}$.
   - **240 Arms** ($339\text{ A}_{peak}$, Emrax 208 150 Nm stall/launch torque) occurs only during the first 1.5–2.5 s of a standing acceleration launch at low speed before the 80 kW power limit takes over. Tier-2 firmware thermal derating must cap sustained current above **200–210 Arms** (with `2x C3M0016120K`) or **180–185 Arms** (with `2x C3M0021120K`) whenever coldplate NTC exceeds 70°C.
2. **Locked Recommendation**:
   - **Primary / Competition Build**: **12× `Wolfspeed C3M0016120K`** ($16\text{ m}\Omega$, TO-247-4) + **AlN** ceramic TIM pads.
   - **Budget / Phase 1 Bench Option**: **12× `Wolfspeed C3M0021120K`** ($21\text{ m}\Omega$, identical footprint) — passes 120V/10 kW cont + 550V/52 kW S1 cont cleanly; do **not** use `C3M0032120K` for Emrax 208 S1.
3. **Isolated Gate-Drive Power Supply Sizing (6× Channels, $+15\text{ V}/-4\text{ V}$)**:
   - Worst-case gate charge + `UCC21750-Q1` quiescent power at $30\text{ kHz}$: **$0.403\text{ W/ch}$** (`2x C3M0016120K`) / **$0.335\text{ W/ch}$** (`2x C3M0021120K`).
   - Standard **2 W** low-$C_{iso}$ (`< 10 pF`) automotive isolated DC-DC converters (`Murata MGJ2D121505SC`, `RECOM R12P21503D`, or `Mornsun QA121C-121504`) provide **~5× power margin**.

---

## 2. DC-Link Film Capacitor & FSEC/FSG Discharge Sizing

### 2.1 Kolar & Round Exact 3-Phase SVPWM Ripple Current
- Exact worst-case normalized capacitor RMS current: **$k_{worst} = I_{cap,rms} / I_{phase,rms} = 0.6497$** at $M = 0.614, \text{PF} = 1.0$.
- Required ripple current ratings:
  - Phase 1 Peak (177 Arms / 250 Apeak): **$115.0\text{ A}_{rms}$**
  - Phase 2 Emrax S1 Cont (140 Arms): **$91.0\text{ A}_{rms}$**
  - Phase 2 Emrax S2 Peak (240 Arms): **$155.9\text{ A}_{rms}$**

| Candidate Bank (52.5 mm 4-Lead MKP) | $C_{tot}$ (µF) | $V_{rated}$ (VDC) | $I_{rms,max}$ (A) | $\text{ESR}_{tot}$ (mΩ) | $\Delta V_{pp}$ @ 600V / 240A | $\Delta V_{pp}$ @ 120V / 177A | $\Delta T_{cont}$ / $\Delta T_{peak}$ (°C) | Verdict |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **A: 4× KEMET `C4AQIEW6100A3BJ`** (100 µF) | 400 | 800 | 162.4 | 0.550 | 10.79 V (1.80%) | 7.96 V (6.63%) | 8.0 / 23.4 | Compact; tight peak margin (4%) |
| **B: 6× KEMET `C4AQIBW5600A3NJ`** (60 µF) | 360 | 800 | 192.0 | 0.500 | 11.95 V (1.99%) | 8.82 V (7.35%) | 6.2 / 18.2 | Good ripple margin (23%) |
| **C: 8× TDK `B32778Z9606J000`** (60 µF) | **480** | **900** | **216.0** | **0.475** | **9.00 V (1.50%)** | **6.64 V (5.53%)** | **4.7 / 13.7** | **Recommended (900V + 39% margin)** |

### 2.2 FSEC / FSG Discharge Compliance (`< 60 V` within `5.0 s` from `600 V`)
Evaluated at the largest bank ($C_{design} = 480\,\mu\text{F}$, stored energy $E = 86.4\text{ J}$ at $600\text{ V}$):
- **Active Discharge Stage (Optional/DNI Internal Relay/MOSFET + Pulse Resistor)**:
  - $R_{active} = \mathbf{2.2\text{ k}\Omega}$ (e.g., 2× $1.1\text{ k}\Omega$ pulse-rated 50W thick-film/wirewound in series for 1200V clearance).
  - Time to $< 60\text{ V}$: **$t_{60V} = 2.43\text{ s}$** (**2.06× safety margin** under the 5.0 s FSEC/FSG limit!), peak initial power $P_{pk} = 163.6\text{ W}$, pulse energy $86.4\text{ J}$.
- **Passive Bleed Backup (Always-On Bench Safety)**:
  - $R_{bleed} = \mathbf{88\text{ k}\Omega}$ (4× $22\text{ k}\Omega$, 2 W, 2512/axial HV resistors in series).
  - Time to $< 60\text{ V}$: **$t_{60V} = 97.3\text{ s}$**, steady-state power at $600\text{ V}$: **$4.09\text{ W}$** (~1.02 W per 2W resistor = 50% derating).

---

## 3. Verified 64-Pin `TMS320F280049CPMS` Pinmux Highlights (`SPRS945H` Rev. H)

Full pin-by-pin table is locked in [02_pinmux_and_signals.csv](02_pinmux_and_signals.csv). Critical datasheet findings caught and enforced during verification:
1. **Exact Package Budget (`TMS320F280049CPMS` 64-Pin PM, Figure 5-2)**:
   - Contains **26 digital GPIOs** (NOT 33) + **14 external analog/AIO pins** + 2 dedicated cJTAG (`TMS`/`TCK`) + `X1`/`XRSn`/`VREGENZ` + power/ground.
   - **External 20 MHz Quartz Crystal** (`X1` Pin 42 + `GPIO18_X2` Pin 41) is mandatory for automotive CAN 2.0B ($\pm 30\text{ ppm}$ vs INTOSC2 $\pm 3\%$). Per `SPRS945H` Table 5-1, `GPIO18` cannot be used as GPIO when externally clocked, leaving **25 usable digital GPIOs** — all 25 cleanly allocated with **zero conflicts**!
   - **Slow Status Inputs Offloaded to AIOs**: `GD_RDY_ALL` (`AIO237` Pin 12), `SDC_SENSE_n` (`AIO244` Pin 13), `LEM_OCD_STAT_n` (`AIO245` Pin 19), and `RES_FLT_n` (`AIO242` Pin 8) save 4 digital GPIOs while preserving full software diagnostics!
2. **Simultaneous 3-Phase Current Sampling + 4 Independent Hardware CMPSS Trips**:
   - `I_PHASE_U` → Pin 9 (`A2`, **ADC-A** SOC0, **CMPSS1** `CMP1_HP0/LP0` $\pm$OCP)
   - `I_PHASE_V` → Pin 7 (`B2`, **ADC-B** SOC0, **CMPSS3** `CMP3_HP0/LP0` $\pm$OCP)
   - `I_PHASE_W` → Pin 18 (`C1`, **ADC-C** SOC0, **CMPSS2** `CMP2_HP1/LP1` $\pm$OCP)
   - `VDC_BUS_SENSE` → Pin 24 (`B4`, **ADC-B** SOC1, **CMPSS4** `CMP4_HP0` HV OVP)
3. **Critical 64-PM Silicon & Peripheral Traps Avoided**:
   - `SPIA_CLK` is placed on **`GPIO9` (Pin 62, Mux 7)** — the *only* free `SPIA_CLK` pin on 64-PM when using an external crystal (`GPIO18` is `X2`, `GPIO3` is `EPWM2_B`, `GPIO56` is 100-PZ only).
   - `CAN-A` uses **`GPIO32` (`CANA_TX`, Pin 40, Mux 10)** and **`GPIO33` (`CANA_RX`, Pin 32, Mux 10)** (`GPIO30/31` do not exist on 64-PM), which also **matches `LAUNCHXL-F280049C` `J14` CAN**!
   - **Boot Mode Pin Compatibility**: Both `GPIO24` (Pin 35, `CS_FRAM_n`) and `GPIO32` (Pin 40, `CAN_TX`) have external 10 kΩ pull-ups to 3.3V $\implies$ guaranteed **Flash Boot (`1, 1`)**, FRAM deselected, and CAN TX recessive idle at reset!
   - **No Q-Temp Pin Loss**: Use commercial S-temp **`TMS320F280049CPMS`** (`-40°C to 125°C` junction) where Pins 29 & 30 are `GPIO13` & `GPIO12` (the automotive Q-temp `64-PMQ` replaces Pins 29/30 with `FLT2`/`FLT1`; if AEC-Q100 is later desired, upgrade to 100-pin `TMS320F280049CPZQR`).
   - **Power-Up `GPIO0–5` Glitch Immunity**: Hardware Safety Latch gates all 6 ePWM lines through an `SN74HCS` tri-state buffer (`OE#` pulled HIGH) + 10 kΩ pull-downs until `XRSn` is released, `SDC` is closed, and `DRV_EN_CMD` is asserted.
   - **Internal 1.2V VREG**: `VREGENZ` (Pin 46) tied directly to `VSS`; internal DC-DC disabled (`DCDCEN=0`, `GPAAMSEL.GPIO22/23=0`) freeing `GPIO22` (`WDT_WDI`) and `GPIO23` (`DISCH_CMD`).

---

## 4. 3-Board Interconnect Header Specification & `LAUNCHXL-F280049C` Compatibility

### 4.1 `J_CTRL_GD`: Control Board (Board 3) $\leftrightarrow$ Gate Driver Board (Board 2)
**Connector**: Shrouded, keyed **2×12 (24-pin), 2.54 mm pitch** (`Samtec TSW-112-07-G-D` / `Würth 61202421621`), strictly on the **LV side** of the $\ge 8\text{ mm}$ isolation barrier. Interleaved `GND_SIG` and `GND_ANA` pins provide tight return paths for 20 kHz PWM edges and the 0–3.0 V analog `VDC_BUS_SENSE` signal.

| Pin | Signal Name | Domain | Dir (B3 $\to$ B2) | `LAUNCHXL-F280049C` Adapter Pin (`SPRUII7B`) | Description |
| :---: | :--- | :---: | :---: | :--- | :--- |
| **1** | `+12V_ISO_PWR` | 12V LV | $\to$ | External 12V Bench Supply | 12V supply for 6× isolated `+15V/-4V` DC-DC modules (~1A max) |
| **2** | `+12V_ISO_PWR` | 12V LV | $\to$ | External 12V Bench Supply | Parallel 12V supply pin |
| **3** | `GND_12V_PWR` | GND | — | Common Bench GND | Power return for 6× isolated DC-DC modules |
| **4** | `GND_12V_PWR` | GND | — | Common Bench GND | Parallel power return |
| **5** | `PWM_UH` | 3.3V CMOS | $\to$ | `J8-80` (`GPIO0` / `EPWM1A`) | Phase U High-Side PWM (buffered on B3) |
| **6** | `GND_SIG` | GND | — | `J6-60` / `J2-20` (`GND`) | Return shield for `PWM_UH` / `PWM_UL` |
| **7** | `PWM_UL` | 3.3V CMOS | $\to$ | `J8-79` (`GPIO1` / `EPWM1B`) | Phase U Low-Side PWM (buffered on B3) |
| **8** | `PWM_VH` | 3.3V CMOS | $\to$ | `J8-76` (`GPIO2` / `EPWM2A`) | Phase V High-Side PWM (buffered on B3) |
| **9** | `GND_SIG` | GND | — | `J6-60` / `J2-20` (`GND`) | Return shield for `PWM_VH` / `PWM_VL` |
| **10** | `PWM_VL` | 3.3V CMOS | $\to$ | `J8-75` (`GPIO3` / `EPWM2B`) | Phase V Low-Side PWM (buffered on B3) |
| **11** | `PWM_WH` | 3.3V CMOS | $\to$ | `J4-36` (`GPIO4` / `EPWM3A`) | Phase W High-Side PWM (buffered on B3) |
| **12** | `PWM_WL` | 3.3V CMOS | $\to$ | `J4-35` (`GPIO5` / `EPWM3B`) | Phase W Low-Side PWM (buffered on B3) |
| **13** | `GND_SIG` | GND | — | `J6-60` / `J2-20` (`GND`) | Return shield for `PWM_WH` / `PWM_WL` & `GD_RST_EN` |
| **14** | `GD_RST_EN` | 3.3V CMOS | $\to$ | `J4-39` (`GPIO11`) via jumper | Global `UCC21750` `RST/EN` (HIGH = enabled; LOW >1 µs = reset & safe-off) |
| **15** | `GD_FLT_n` | 3.3V OD | $\leftarrow$ | `J4-40` (`GPIO10` / `TZ1`) | Wired-OR open-drain `/FLT` from all 6× `UCC21750` (active-low DESAT fault) |
| **16** | `GD_RDY_ALL` | 3.3V CMOS | $\leftarrow$ | `J3-28` (`AIO237` / `C0`) | ANDed Power-Good (`RDY`) of all 6× `UCC21750` drivers |
| **17** | `GD_TEMP_APWM` | 3.3V PWM | $\leftarrow$ | `J4-38` (`GPIO8` / `eCAP4`) | Isolated SiC heatsink NTC temperature PWM from `UCC21750` `APWM` |
| **18** | `GND_SIG` | GND | — | `J2-20` (`GND`) | Return shield for fault/status/APWM |
| **19** | `+3V3_GD_LOGIC` | 3.3V LV | $\to$ | `J1-1` (`+3.3V`) | Primary-side `VCC` for 6× `UCC21750` (~60 mA) |
| **20** | `+5V_GD_AUX` | 5V LV | $\to$ | `J3-21` (`+5V`) | Supplies LV side of `AMC1311-Q1` + `OPA365` (~30 mA) |
| **21** | `GND_ANA` | GNDA | — | `J3-22` (`GND`) | Quiet analog return for `VDC_BUS_SENSE` |
| **22** | `VDC_BUS_SENSE` | 0–3.0V Ana | $\leftarrow$ | `J5-45` (`ADCINB4` / `CMP4`) | Isolated HV DC-link sense (0–650V $\to$ 0–3.0V, 4.615 mV/V) |
| **23** | `GND_ANA` | GNDA | — | `J3-22` (`GND`) | Analog guard return |
| **24** | `DISCH_CMD` | 3.3V CMOS | $\to$ | `J2-12` (`GPIO23`) | Optional/DNI opto-isolated active HV discharge trigger (active HIGH) |

> [!TIP]
> **Zero-Code-Change `LAUNCHXL-F280049C` Bring-Up**: Every single MCU pin in the LaunchPad column above is **identical** to the custom 64-pin Control Board pinmux! Note that on **Revision A** `LAUNCHXL-F280049C` (`MCU025A`), TI swapped the PCB silkscreen labels of `J6` and `J8` (fixed on Rev B `MCU025B`); always count by pin numbers `71–80` on the inner row of Site 2 (`SPRUII7B` Section 1.7.1).

---

### 4.2 `J_GD_PWR_UH/UL/VH/VL/WH/WL`: Gate Driver (Board 2) $\leftrightarrow$ Power Stage (Board 1)
To guarantee **$\ge 8\text{ mm}$ HV creepage/clearance** between phase-leg switching nodes (`SW_U/V/W` swinging $0\text{--}600\text{ V}$ at $50\text{ V/ns}$) and keep parallel gate-loop inductance `< 10 nH`, **do NOT combine the 6 gate outputs into one header**. Use **6 physically separated 5-pin (2.54 mm pitch, locking/mezzanine) headers** positioned directly above each parallel TO-247-4 pair (with **$\ge 10\text{ mm}$ spacing** between adjacent switch headers):

| Pin | Signal | Connected on Board 2 (`UCC21750-Q1`) | Connected on Board 1 (2× Parallel `C3Mxxxx120K`) |
| :---: | :--- | :--- | :--- |
| **1** | `OUTH` | Pin 4 (`OUTH`) | Splits to individual $R_{G,\text{on},1}$ & $R_{G,\text{on},2}$ at TO-247-4 Pin 4 (Gate) |
| **2** | `OUTL` | Pin 6 (`OUTL`) | Splits to individual $R_{G,\text{off},1}$ & $R_{G,\text{off},2}$ at TO-247-4 Pin 4 (Gate) |
| **3** | `CLMP` | Pin 7 (`CLMPI`) | Local dual Schottky / gate Miller clamp node |
| **4** | `KS` | Pin 3 (`COM`) | Star-tied strictly to TO-247-4 **Pin 3 (Kelvin Source)** of both parallel FETs |
| **5** | `DESAT_SENSE` | Pin 2 (`DESAT`) via `STTH112` HV diode | Common Drain bus of the switch pair (monitored for $V_{DS} > 9\text{ V}$ short circuit) |

Additional HV / thermal interfaces between Board 1 and Board 2:
- **`J_HV_VSENSE` (2-pin, 7.62 mm / 10.16 mm pitch, Phoenix Contact / Würth HV)**: `HV_DC+` (Pin 1) and `HV_DC-` (Pin 3, center pin omitted for $\ge 10\text{ mm}$ creepage) from DC-link bus to Board 2 `AMC1311-Q1` HV divider.
- **`J_NTC_HS` (2-pin JST-XH)**: Heatsink/coldplate NTC thermistor mounted on the Power Stage thermal plane $\to$ Low-side Phase V `UCC21750-Q1` `AIN` (Pin 1) / `COM` (Pin 3), transmitting temperature across the 5.7 kVrms isolation barrier via `APWM`.

### 4.3 `J_LEM_U / V / W`: Phase Current Sensors $\leftrightarrow$ Control Board (Board 3)
- **3× `JST PHR-5` (2.0 mm pitch)** matching the native secondary connector on **LEM `HO 200-S-0100`** (`HO 250-S-0100` pin-compatible drop-in): `+5V (Uc)`, `GND`, `Vout` ($2.5\text{ V} \pm 4\text{ mV/A}$, $\pm 500\text{ A}_{peak}$), `Vref` ($2.5\text{ V}$), `OCD` (active-low open-drain at $\pm 586\text{ A}$).

---

## 5. Step 1 Verification Plots
Generated by MATLAB R2026a (`step1_inverter_sizing.m`):
- [fig1_mosfet_losses_tj.png](../simulation/matlab/results/fig1_mosfet_losses_tj.png) — Total 3-phase semiconductor loss & junction temperature across all 24 MOSFET/operating-point combinations.
- [fig2_dclink_ripple_map.png](../simulation/matlab/results/fig2_dclink_ripple_map.png) — Kolar & Round DC-link RMS ripple current map ($M$ vs PF) and switching-frequency loss trade-off (10–30 kHz).
- [fig3_discharge_profile.png](../simulation/matlab/results/fig3_discharge_profile.png) — FSEC/FSG active discharge ($2.43\text{ s}$ to 60 V) and passive bleed backup ($97.3\text{ s}$) curves.
