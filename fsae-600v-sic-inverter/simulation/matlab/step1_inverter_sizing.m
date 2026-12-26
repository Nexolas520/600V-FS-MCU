%% Step 1: 600V FSEC / FSG SiC MOSFET Inverter — Loss, Thermal & DC-Link Sizing
% Project: FSAE 600V SiC PMSM Motor Controller (TI TMS320F280049C + Wolfspeed TO-247-4)
% Dual Operating Points (Steady-State S1 + Short-Duration Peak S2):
%   Op 1 (P1 Cont): QS Motor 10 kW cont, 120V DC, 95 Arms, forced-air heatsink (steady-state)
%   Op 2 (P1 Peak): QS Motor 20 kW peak (10 s burst), 120V DC, 160 Arms, forced-air heatsink
%   Op 3 (P2 Cont): Emrax 208 HV S1 cont (52 kW), 550V DC, 140 Arms, liquid coldplate (steady-state)
%   Op 4 (P2 Peak): Emrax 208 HV S2 peak (80 kW, 5 s burst), 600V DC, 240 Arms, liquid coldplate
%
% Outputs:
%   - Structured metrics printed with GEMCAD_RESULT_JSON:<json>
%   - CSV summary table: simulation/matlab/results/step1_mosfet_trade_study.csv
%   - Engineering plots: simulation/matlab/results/fig1_mosfet_losses_tj.png
%                        simulation/matlab/results/fig2_dclink_ripple_map.png
%                        simulation/matlab/results/fig3_discharge_profile.png

clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
out_dir = fullfile(script_dir, 'results');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

fprintf('=== FSAE 600V SiC Inverter — Step 1 System Sizing (MATLAB %s) ===\n', version('-release'));

%% 1. Wolfspeed 1200V Gen3 TO-247-4 SiC MOSFET Datasheet Database
% Sources: Official Wolfspeed datasheets (Vgs = +15V / -4V, Vds_ref = 800V, Rg_ext = 2.5 ohm)
% Internal body-diode commutation benchmark used (conservative for 3-phase synchronous half-bridge).

mosfets = struct([]);

% Candidate 1: C3M0032120K (32 mohm)
mosfets(1).name       = 'C3M0032120K';
mosfets(1).rds25      = 32e-3;
mosfets(1).rds175     = 55e-3;
mosfets(1).rth_jc     = 0.44;     % C/W steady-state
mosfets(1).v_ref      = 800;
mosfets(1).i_ref      = 38.9;
mosfets(1).eon_ref    = 0.387e-3 * 2.10;
mosfets(1).eoff_ref   = 0.091e-3;
mosfets(1).qg         = 97e-9;
mosfets(1).vsd        = 4.3;
mosfets(1).tj_max     = 175;

% Candidate 2: C3M0021120K (21 mohm)
mosfets(2).name       = 'C3M0021120K';
mosfets(2).rds25      = 21e-3;
mosfets(2).rds175     = 38e-3;
mosfets(2).rth_jc     = 0.32;
mosfets(2).v_ref      = 800;
mosfets(2).i_ref      = 50.0;
mosfets(2).eon_ref    = 1.58e-3;  % Datasheet internal body-diode value @ 800V, 50A, 175C
mosfets(2).eoff_ref   = 0.34e-3;
mosfets(2).qg         = 162e-9;
mosfets(2).vsd        = 4.2;
mosfets(2).tj_max     = 175;

% Candidate 3: C3M0016120K (16 mohm)
mosfets(3).name       = 'C3M0016120K';
mosfets(3).rds25      = 16e-3;
mosfets(3).rds175     = 29e-3;
mosfets(3).rth_jc     = 0.25;     % 0.23-0.27 C/W datasheet
mosfets(3).v_ref      = 800;
mosfets(3).i_ref      = 80.0;
mosfets(3).eon_ref    = 1.287e-3 * 1.95;
mosfets(3).eoff_ref   = 0.805e-3;
mosfets(3).qg         = 222e-9;
mosfets(3).vsd        = 4.2;
mosfets(3).tj_max     = 175;

%% 2. Operating Points & Thermal Environments
f_sw_nom  = 20e3;     % Hz
t_dt      = 300e-9;   % s dead time
k_rg      = 1.25;     % Rg_ext = 4.7-6.8 ohm switching energy scaling
dv_gs     = 19.0;     % V (+15V to -4V)

% Ceramic TIM per TO-247-4 (~2.4 cm^2 footprint):
%   AlN (0.635-1.0 mm, k=170 W/mK) + thin paste: ~0.16 C/W per MOSFET
%   Al2O3 (0.635 mm, k=28 W/mK) + thin paste:    ~0.35 C/W per MOSFET
rth_cs_aln   = 0.16;
rth_cs_al2o3 = 0.35;

% Thermal mass parameters for short-duration S2 peak bursts:
%   Forced-air Al heatsink (1.8 kg Al, cp = 900 J/kgK): C_th_air = 1620 J/K
%   Liquid-cooled Al coldplate + coolant loop (1.2 kg Al + 0.5 kg water): C_th_liq = 3170 J/K
c_th_air = 1620;
c_th_liq = 3170;

ops = struct([]);

% Op 1: Phase 1 Bench Continuous — QS Motor 10 kW (120V DC, 95 Arms, forced-air steady-state)
ops(1).id         = 'P1_QS10kW_120V_Cont_Air';
ops(1).short      = 'P1 Cont (120V/95A Air)';
ops(1).vdc        = 120;
ops(1).p_out      = 10e3;
ops(1).i_rms      = 95;       % ~134 Apeak
ops(1).f_sw       = 20e3;
ops(1).t_amb      = 35;       % C lab ambient
ops(1).rth_sa_tot = 0.10;     % C/W forced-air finned aluminum heatsink
ops(1).rth_cs     = rth_cs_al2o3;
ops(1).is_burst   = false;
ops(1).t_burst_s  = inf;
ops(1).c_th_sink  = c_th_air;
ops(1).t_sink_init = 35;

% Op 2: Phase 1 Bench Peak — QS Motor 20 kW (120V DC, 160 Arms, 10 s burst from P1 Cont)
ops(2).id         = 'P1_QS20kW_120V_Peak10s_Air';
ops(2).short      = 'P1 Peak 10s (120V/160A Air)';
ops(2).vdc        = 120;
ops(2).p_out      = 20e3;
ops(2).i_rms      = 160;      % ~226 Apeak
ops(2).f_sw       = 20e3;
ops(2).t_amb      = 35;
ops(2).rth_sa_tot = 0.10;
ops(2).rth_cs     = rth_cs_al2o3;
ops(2).is_burst   = true;
ops(2).t_burst_s  = 10.0;     % 10 s dyno pull
ops(2).c_th_sink  = c_th_air;
ops(2).t_sink_init = 65;      % Pre-warmed heatsink from continuous run

% Op 3: Phase 2 FSEC/FSG Continuous — Emrax 208 HV S1 (550V DC, 52 kW, 140 Arms, liquid steady-state)
ops(3).id         = 'P2_Emrax_550V_S1Cont_Liq';
ops(3).short      = 'P2 S1 Cont (550V/140A Liq)';
ops(3).vdc        = 550;
ops(3).p_out      = 52e3;
ops(3).i_rms      = 140;      % ~198 Apeak
ops(3).f_sw       = 20e3;
ops(3).t_amb      = 55;       % C worst-case hot track coolant inlet
ops(3).rth_sa_tot = 0.015;    % C/W liquid coldplate (6-8 L/min water/glycol)
ops(3).rth_cs     = rth_cs_aln;
ops(3).is_burst   = false;
ops(3).t_burst_s  = inf;
ops(3).c_th_sink  = c_th_liq;
ops(3).t_sink_init = 55;

% Op 4: Phase 2 FSEC/FSG Peak — Emrax 208 HV S2 (600V DC, 80 kW, 240 Arms, 5 s FSAE accel burst)
ops(4).id         = 'P2_Emrax_600V_S2Peak5s_Liq';
ops(4).short      = 'P2 S2 Peak 5s (600V/240A Liq)';
ops(4).vdc        = 600;
ops(4).p_out      = 80e3;
ops(4).i_rms      = 240;      % ~339 Apeak
ops(4).f_sw       = 20e3;
ops(4).t_amb      = 55;
ops(4).rth_sa_tot = 0.015;
ops(4).rth_cs     = rth_cs_aln;
ops(4).is_burst   = true;
ops(4).t_burst_s  = 5.0;      % 5 s full-power acceleration burst (FSAE 75m accel ~3.8-4.5s)
ops(4).c_th_sink  = c_th_liq;
ops(4).t_sink_init = 72;      % Pre-warmed coldplate from S1 continuous lap

%% 3. Self-Consistent Electro-Thermal Loss Solver (All 3 MOSFETs x 1x & 2x Parallel)
n_par_list = [1, 2];
rows = {};
row_idx = 0;

results_summary = struct();
results_summary.mosfet_cases = [];

for op_i = 1:numel(ops)
    op = ops(op_i);
    i_pk = op.i_rms * sqrt(2);
    for m_i = 1:numel(mosfets)
        m = mosfets(m_i);
        for np_i = 1:numel(n_par_list)
            n_par = n_par_list(np_i);
            k_share = 1.0 + 0.05 * (n_par - 1); % 5% static current sharing margin

            tj = op.t_amb + 30;
            runaway = false;

            for iter = 1:60
                % Clamp alpha_t smoothly to detect runaway without Inf/NaN blowup
                alpha_t = min(1.8, max(0, (tj - 25) / (175 - 25)));
                rds_tj = m.rds25 + (m.rds175 - m.rds25) * (0.35 * alpha_t + 0.65 * alpha_t^2);

                % Conduction loss per single MOSFET (synchronous 3-phase: total = 3 * I_rms^2 * Rds/n_par)
                i_mos_rms_sq = 0.5 * (op.i_rms / n_par)^2 * k_share;
                p_cond_mos = i_mos_rms_sq * rds_tj;

                % Dead-time body-diode loss per single MOSFET
                p_dt_mos = op.f_sw * t_dt * m.vsd * (i_pk / (pi * n_par));

                % Switching loss per single MOSFET
                e_tot_ref = m.eon_ref + m.eoff_ref;
                p_sw_mos = op.f_sw * (op.vdc / m.v_ref) * ((i_pk / (pi * n_par)) / m.i_ref) * e_tot_ref * k_rg;

                p_mos = p_cond_mos + p_dt_mos + p_sw_mos;
                p_inv_tot = p_mos * 6 * n_par;

                % Heatsink/coldplate temperature: steady-state (S1) or 1st-order thermal RC transient (S2 burst)
                t_sink_ss = op.t_amb + p_inv_tot * op.rth_sa_tot;
                if op.is_burst
                    tau_sink = op.rth_sa_tot * op.c_th_sink;
                    t_sink = t_sink_ss - (t_sink_ss - op.t_sink_init) * exp(-op.t_burst_s / tau_sink);
                else
                    t_sink = t_sink_ss;
                end

                % Die & package reach steady-state within ~0.5 s (< 5 s burst), so use full Rth_jc + Rth_cs
                t_case = t_sink + p_mos * op.rth_cs;
                tj_new = t_case + p_mos * m.rth_jc;

                if tj_new > 250
                    tj = 250;
                    runaway = true;
                    break;
                end
                if abs(tj_new - tj) < 1e-3
                    tj = tj_new;
                    break;
                end
                tj = 0.5 * tj + 0.5 * tj_new;
            end

            eff_pct = 100 * op.p_out / (op.p_out + p_inv_tot);
            p_gate_ch = n_par * m.qg * dv_gs * op.f_sw;
            margin_c  = m.tj_max - tj;
            pass_150  = (~runaway) && (tj <= 150.0);

            row_idx = row_idx + 1;
            rows(row_idx, :) = {op.id, m.name, n_par, 6*n_par, op.vdc, op.i_rms, op.f_sw/1e3, ...
                round(p_cond_mos*6*n_par, 1), round(p_sw_mos*6*n_par, 1), round(p_dt_mos*6*n_par, 1), ...
                round(p_inv_tot, 1), round(p_mos, 1), round(eff_pct, 2), ...
                round(t_sink, 1), round(t_case, 1), round(tj, 1), round(margin_c, 1), ...
                round(p_gate_ch*1e3, 1), pass_150, runaway};

            case_s = struct( ...
                'op_id', op.id, 'mosfet', m.name, 'n_par', n_par, 'total_fets', 6*n_par, ...
                'p_cond_W', round(p_cond_mos*6*n_par, 1), 'p_sw_W', round(p_sw_mos*6*n_par, 1), ...
                'p_dt_W', round(p_dt_mos*6*n_par, 1), 'p_total_W', round(p_inv_tot, 1), ...
                'p_per_mos_W', round(p_mos, 1), 'efficiency_pct', round(eff_pct, 2), ...
                't_sink_C', round(t_sink, 1), 't_case_C', round(t_case, 1), ...
                'tj_C', round(tj, 1), 'tj_margin_C', round(margin_c, 1), ...
                'p_gate_per_ch_mW', round(p_gate_ch*1e3, 1), 'pass_tj150', pass_150, 'runaway', runaway);
            results_summary.mosfet_cases = [results_summary.mosfet_cases, case_s];
        end
    end
end

T = cell2table(rows, 'VariableNames', { ...
    'OperatingPoint', 'MOSFET', 'N_Parallel', 'Total_FETs', 'Vdc_V', 'Irms_A', 'Fsw_kHz', ...
    'P_cond_W', 'P_sw_W', 'P_deadtime_W', 'P_total_W', 'P_per_MOS_W', 'Efficiency_pct', ...
    'T_sink_C', 'T_case_C', 'Tj_C', 'Tj_margin_C', 'P_gate_ch_mW', 'Pass_Tj150C', 'ThermalRunaway'});

disp(T);
writetable(T, fullfile(out_dir, 'step1_mosfet_trade_study.csv'));

%% 4. DC-Link Film Capacitor Sizing (Kolar & Round Exact 3-Phase SVPWM Ripple Model)
M_vec  = linspace(0.05, 1.15, 200);
pf_vec = [1.0, 0.90, 0.80, 0.60, 0.20];

k_ripple_map = zeros(numel(pf_vec), numel(M_vec));
for p_i = 1:numel(pf_vec)
    cphi = pf_vec(p_i);
    term = 2 .* M_vec .* (sqrt(3)/(4*pi) + (cphi^2) .* (sqrt(3)/pi - (9/16).*M_vec));
    k_ripple_map(p_i, :) = sqrt(max(0, term));
end

[k_worst, idx_worst] = max(k_ripple_map(1, :));
M_worst = M_vec(idx_worst);

Icap_rms_P1_peak = k_worst * 177;  % 250 Apeak = 177 Arms
Icap_rms_P2_cont = k_worst * 140;  % Emrax S1 continuous
Icap_rms_P2_peak = k_worst * 240;  % Emrax S2 peak

caps = struct([]);
caps(1).name     = '4x KEMET C4AQIEW6100A3BJ (100uF, 800V)';
caps(1).n_caps   = 4;
caps(1).c_each   = 100e-6;
caps(1).v_rated  = 800;
caps(1).esr_each = 2.2e-3;
caps(1).irms_max = 40.6;
caps(1).rth_each = 7.0;

caps(2).name     = '6x KEMET C4AQIBW5600A3NJ (60uF, 800V)';
caps(2).n_caps   = 6;
caps(2).c_each   = 60e-6;
caps(2).v_rated  = 800;
caps(2).esr_each = 3.0e-3;
caps(2).irms_max = 32.0;
caps(2).rth_each = 9.0;

caps(3).name     = '8x TDK B32778Z9606J000 (60uF, 900V)';
caps(3).n_caps   = 8;
caps(3).c_each   = 60e-6;
caps(3).v_rated  = 900;
caps(3).esr_each = 3.8e-3;
caps(3).irms_max = 27.0;
caps(3).rth_each = 9.5;

cap_summary = [];
for c_i = 1:numel(caps)
    c = caps(c_i);
    c_tot = c.n_caps * c.c_each;
    esr_tot = c.esr_each / c.n_caps;
    irms_tot = c.n_caps * c.irms_max;

    i_pk_p2 = 240 * sqrt(2);
    dv_pp_600v = (i_pk_p2 / (4 * f_sw_nom * c_tot)) + (i_pk_p2 * esr_tot);
    dv_pct_600v = 100 * dv_pp_600v / 600;

    i_pk_p1 = 177 * sqrt(2);
    dv_pp_120v = (i_pk_p1 / (4 * f_sw_nom * c_tot)) + (i_pk_p1 * esr_tot);
    dv_pct_120v = 100 * dv_pp_120v / 120;

    i_each_cont = Icap_rms_P2_cont / c.n_caps;
    i_each_peak = Icap_rms_P2_peak / c.n_caps;
    dt_cont = (i_each_cont^2) * c.esr_each * c.rth_each;
    dt_peak = (i_each_peak^2) * c.esr_each * c.rth_each;
    p_esr_peak = (Icap_rms_P2_peak^2) * esr_tot;

    cap_summary = [cap_summary, struct( ...
        'name', c.name, 'c_total_uF', round(c_tot*1e6, 1), 'v_rated_V', c.v_rated, ...
        'irms_total_A', round(irms_tot, 1), 'esr_total_mOhm', round(esr_tot*1e3, 3), ...
        'dv_pp_600V_V', round(dv_pp_600v, 2), 'dv_pct_600V', round(dv_pct_600v, 2), ...
        'dv_pp_120V_V', round(dv_pp_120v, 2), 'dv_pct_120V', round(dv_pct_120v, 2), ...
        'dt_cont_C', round(dt_cont, 1), 'dt_peak_C', round(dt_peak, 1), ...
        'p_esr_peak_W', round(p_esr_peak, 1))];
end

%% 5. FSEC / FSG DC-Link Discharge Sizing (< 60V in < 5s from 600V)
C_design = 480e-6;
V_init   = 600;
V_safe   = 60;
E_stored = 0.5 * C_design * V_init^2;

R_active  = 2.2e3;
tau_act   = R_active * C_design;
t_60v_act = tau_act * log(V_init / V_safe);
p_pk_act  = V_init^2 / R_active;

R_bleed   = 88e3;
tau_bleed = R_bleed * C_design;
t_60v_bld = tau_bleed * log(V_init / V_safe);
p_ss_bld  = V_init^2 / R_bleed;

p_gate_worst_2x21 = 2 * mosfets(2).qg * dv_gs * 30e3 + 0.15;
p_gate_worst_2x16 = 2 * mosfets(3).qg * dv_gs * 30e3 + 0.15;

%% 6. Generate Clean Publication-Grade Plots
set(0, 'DefaultFigureVisible', 'off');

% --- Figure 1: MOSFET Total Loss & Junction Temperature across all 4 Operating Points ---
f1 = figure('Position', [100, 100, 1340, 560], 'Color', 'w');
configs = {'1x 32m\Omega', '2x 32m\Omega', '1x 21m\Omega', '2x 21m\Omega', '1x 16m\Omega', '2x 16m\Omega'};
tj_mat    = zeros(6, 4);
ploss_mat = zeros(6, 4);
for op_i = 1:4
    for idx = 1:6
        c_idx = (op_i - 1) * 6 + idx;
        tj_mat(idx, op_i)    = results_summary.mosfet_cases(c_idx).tj_C;
        ploss_mat(idx, op_i) = results_summary.mosfet_cases(c_idx).p_total_W;
    end
end

subplot(1, 2, 1);
bar(ploss_mat);
grid on; box on;
set(gca, 'XTickLabel', configs, 'FontSize', 9.5);
xtickangle(18);
ylabel('Total 3-Phase Inverter Loss (W)', 'FontWeight', 'bold');
title('Total 3-Phase Semiconductor Loss (f_{sw} = 20 kHz)', 'FontWeight', 'bold');
legend({ops.short}, 'Location', 'northeast', 'FontSize', 8);

subplot(1, 2, 2);
bar(tj_mat);
hold on;
yline(150, '--r', 'Design Target (150^\circC)', 'LineWidth', 1.6, 'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
yline(175, '-k', 'Abs Max T_{j,max} (175^\circC)', 'LineWidth', 1.4, 'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
grid on; box on;
set(gca, 'XTickLabel', configs, 'FontSize', 9.5);
xtickangle(18);
ylabel('Junction Temperature T_j (^\circC)  [Clamped @ 250^\circC = Runaway]', 'FontWeight', 'bold');
title('Junction Temp: S1 Steady-State & S2 Burst (AlN @ 600V, Al_2O_3 @ 120V)', 'FontWeight', 'bold');
ylim([0, 265]);
legend({ops.short}, 'Location', 'northeast', 'FontSize', 8);

saveas(f1, fullfile(out_dir, 'fig1_mosfet_losses_tj.png'));

% --- Figure 2: DC-Link RMS Ripple Current Ratio & Switching Frequency Loss Sweep ---
f2 = figure('Position', [100, 100, 1280, 520], 'Color', 'w');

subplot(1, 2, 1);
hold on;
colors = lines(numel(pf_vec));
for p_i = 1:numel(pf_vec)
    plot(M_vec, k_ripple_map(p_i, :), 'LineWidth', 2.0, 'Color', colors(p_i, :), ...
        'DisplayName', sprintf('PF = %.2f', pf_vec(p_i)));
end
plot(M_worst, k_worst, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r', ...
    'DisplayName', sprintf('Worst-Case (M=%.2f, k=%.3f)', M_worst, k_worst));
grid on; box on;
xlabel('Modulation Index M (SVPWM Linear Max = 1.15)', 'FontWeight', 'bold');
ylabel('Normalized Ripple Current I_{cap,rms} / I_{phase,rms}', 'FontWeight', 'bold');
title('Kolar & Round 3-Phase SVPWM DC-Link Ripple Current', 'FontWeight', 'bold');
legend('Location', 'south', 'FontSize', 8.5);

subplot(1, 2, 2);
fsw_sweep = linspace(10e3, 30e3, 50);
m21 = mosfets(2); m16 = mosfets(3);
i_pk_s1 = 140 * sqrt(2);
p21_s1 = zeros(size(fsw_sweep)); p16_s1 = zeros(size(fsw_sweep));
for fi = 1:numel(fsw_sweep)
    fs = fsw_sweep(fi);
    p21_s1(fi) = 12 * (0.5*(140/2)^2*1.05*(m21.rds25 + 0.55*(m21.rds175-m21.rds25)) + fs*t_dt*m21.vsd*(i_pk_s1/(pi*2)) + fs*(550/800)*((i_pk_s1/(2*pi))/m21.i_ref)*(m21.eon_ref+m21.eoff_ref)*k_rg);
    p16_s1(fi) = 12 * (0.5*(140/2)^2*1.05*(m16.rds25 + 0.45*(m16.rds175-m16.rds25)) + fs*t_dt*m16.vsd*(i_pk_s1/(pi*2)) + fs*(550/800)*((i_pk_s1/(2*pi))/m16.i_ref)*(m16.eon_ref+m16.eoff_ref)*k_rg);
end
plot(fsw_sweep/1e3, p21_s1, 'b-', 'LineWidth', 2.2, 'DisplayName', '2x C3M0021120K (12 FETs)');
hold on;
plot(fsw_sweep/1e3, p16_s1, 'r--', 'LineWidth', 2.2, 'DisplayName', '2x C3M0016120K (12 FETs)');
xline(20, ':k', 'Nominal 20 kHz', 'LineWidth', 1.4, 'HandleVisibility', 'off');
grid on; box on;
xlabel('Switching Frequency f_{sw} (kHz)', 'FontWeight', 'bold');
ylabel('Total 3-Phase Loss @ 550V, 140 A_{rms} (W)', 'FontWeight', 'bold');
title('Switching Frequency Trade-Off (Emrax 208 52 kW S1 Continuous)', 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 9);

saveas(f2, fullfile(out_dir, 'fig2_dclink_ripple_map.png'));

% --- Figure 3: DC-Link Active & Passive Discharge Profiles ---
f3 = figure('Position', [100, 100, 1100, 440], 'Color', 'w');
t_act_vec = linspace(0, 6, 300);
v_act_vec = V_init * exp(-t_act_vec / tau_act);

subplot(1, 2, 1);
plot(t_act_vec, v_act_vec, 'b-', 'LineWidth', 2.2); hold on;
yline(60, '--r', 'FSEC/FSG 60V Safe Limit', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'right');
xline(5.0, '--k', '5.0 s Rule Max', 'LineWidth', 1.5);
plot(t_60v_act, 60, 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
text(t_60v_act+0.15, 130, sprintf('t_{60V} = %.2f s\n(2.0x Margin)', t_60v_act), 'FontWeight', 'bold', 'Color', [0 0.45 0]);
grid on; box on;
xlabel('Time after TS Shutdown (s)', 'FontWeight', 'bold');
ylabel('DC-Link Voltage (V)', 'FontWeight', 'bold');
title(sprintf('Active Discharge (C=%.0f\\muF, R=%.1fk\\Omega, E=%.1fJ)', C_design*1e6, R_active/1e3, E_stored), 'FontWeight', 'bold');

subplot(1, 2, 2);
t_bld_vec = linspace(0, 120, 300);
v_bld_vec = V_init * exp(-t_bld_vec / tau_bleed);
plot(t_bld_vec, v_bld_vec, 'm-', 'LineWidth', 2.2); hold on;
yline(60, '--r', '60V Safe Limit', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
plot(t_60v_bld, 60, 'ko', 'MarkerSize', 7, 'MarkerFaceColor', 'k');
text(62, 175, sprintf('t_{60V} = %.1f s\nP_{600V} = %.2f W', t_60v_bld, p_ss_bld), 'FontWeight', 'bold');
grid on; box on;
xlabel('Time after Power-Off (s)', 'FontWeight', 'bold');
ylabel('DC-Link Voltage (V)', 'FontWeight', 'bold');
title(sprintf('Passive Bleed Backup (C=%.0f\\muF, R=%.0fk\\Omega)', C_design*1e6, R_bleed/1e3), 'FontWeight', 'bold');

saveas(f3, fullfile(out_dir, 'fig3_discharge_profile.png'));

%% 7. Emit Structured JSON
results_summary.dclink_k_worst = round(k_worst, 4);
results_summary.dclink_M_worst = round(M_worst, 3);
results_summary.dclink_Icap_rms_P1_peak_A = round(Icap_rms_P1_peak, 1);
results_summary.dclink_Icap_rms_P2_cont_A = round(Icap_rms_P2_cont, 1);
results_summary.dclink_Icap_rms_P2_peak_A = round(Icap_rms_P2_peak, 1);
results_summary.dclink_banks = cap_summary;
results_summary.discharge = struct( ...
    'C_design_uF', C_design*1e6, 'E_stored_J', round(E_stored, 2), ...
    'R_active_ohm', R_active, 't_60V_active_s', round(t_60v_act, 3), 'P_peak_active_W', round(p_pk_act, 1), ...
    'R_bleed_ohm', R_bleed, 't_60V_bleed_s', round(t_60v_bld, 1), 'P_steady_bleed_W', round(p_ss_bld, 2));
results_summary.gate_supply_worst_30kHz_W = struct( ...
    'C3M0021120K_2x', round(p_gate_worst_2x21, 3), ...
    'C3M0016120K_2x', round(p_gate_worst_2x16, 3));
results_summary.plots = { ...
    fullfile(out_dir, 'fig1_mosfet_losses_tj.png'), ...
    fullfile(out_dir, 'fig2_dclink_ripple_map.png'), ...
    fullfile(out_dir, 'fig3_discharge_profile.png')};

fprintf('GEMCAD_RESULT_JSON:%s\n', jsonencode(results_summary));
