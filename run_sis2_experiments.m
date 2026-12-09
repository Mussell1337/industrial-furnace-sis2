%% run_sis2_experiments.m
% Runs all four SIS2 studies for Industrial Heat-Treatment Furnace:
%   Study 1: Simulink vs. Simscape Validation (Open-Loop & Closed-Loop)
%   Study 2: Control Comparison (Chamber Feedback vs. Direct Workpiece Feedback)
%   Study 3: Workpiece Mass Sensitivity (50 kg, 100 kg, 200 kg) + Metrics Table
%   Study 4: Thermal Radiation Impact at High Temperatures (With vs. Without)

clear; clc; close all;

% 1. Load baseline parameters into base workspace
init_furnace_params;

% 2. Build models if they do not already exist
if ~exist('Furnace_Simulink.slx', 'file')
    build_simulink_furnace();
end
if ~exist('Furnace_Simscape.slx', 'file')
    build_simscape_furnace();
end

% Common plot styling
set(0, 'DefaultAxesFontSize', 11, 'DefaultLineLineWidth', 1.8);
K2C = @(T) T - 273.15;

%% ========================================================================
% STUDY 1: VALIDATION (Furnace_Simulink vs. Furnace_Simscape)
% =========================================================================
fprintf('\n=== STUDY 1: SIMULINK VS. SIMSCAPE VALIDATION ===\n');

% --- 1A. Open-Loop Validation (Constant 25 kW) ---
cl_enable = 0; fb_mode = 0; m_p = 100; rad_enable = 1;
rad_coeff_simsc = max(rad_enable * eps_p * sigma, 1e-18);

outSL_OL = sim('Furnace_Simulink', 'ReturnWorkspaceOutputs', 'on');
outSS_OL = sim('Furnace_Simscape', 'ReturnWorkspaceOutputs', 'on');

t_grid = linspace(0, t_sim, 2000)';
Tf_SL_OL = interp1(outSL_OL.log_Tf.Time, K2C(outSL_OL.log_Tf.Data), t_grid);
Tf_SS_OL = interp1(outSS_OL.log_Tf.Time, K2C(outSS_OL.log_Tf.Data), t_grid);
Tp_SL_OL = interp1(outSL_OL.log_Tp.Time, K2C(outSL_OL.log_Tp.Data), t_grid);
Tp_SS_OL = interp1(outSS_OL.log_Tp.Time, K2C(outSS_OL.log_Tp.Data), t_grid);

err_Tf_OL = abs(Tf_SL_OL - Tf_SS_OL);
err_Tp_OL = abs(Tp_SL_OL - Tp_SS_OL);

% --- 1B. Closed-Loop Validation (Chamber PID Tracking) ---
cl_enable = 1; fb_mode = 0;
outSL_CL = sim('Furnace_Simulink', 'ReturnWorkspaceOutputs', 'on');
outSS_CL = sim('Furnace_Simscape', 'ReturnWorkspaceOutputs', 'on');

Tf_SL_CL = interp1(outSL_CL.log_Tf.Time, K2C(outSL_CL.log_Tf.Data), t_grid);
Tf_SS_CL = interp1(outSS_CL.log_Tf.Time, K2C(outSS_CL.log_Tf.Data), t_grid);
Tp_SL_CL = interp1(outSL_CL.log_Tp.Time, K2C(outSL_CL.log_Tp.Data), t_grid);
Tp_SS_CL = interp1(outSS_CL.log_Tp.Time, K2C(outSS_CL.log_Tp.Data), t_grid);
Tref_CL  = interp1(outSL_CL.log_Tref.Time, K2C(outSL_CL.log_Tref.Data), t_grid);

err_Tf_CL = abs(Tf_SL_CL - Tf_SS_CL);
err_Tp_CL = abs(Tp_SL_CL - Tp_SS_CL);

fprintf('Open-Loop  Max |Error|: T_f = %.3e K, T_p = %.3e K\n', max(err_Tf_OL), max(err_Tp_OL));
fprintf('Closed-Loop Max |Error|: T_f = %.3e K, T_p = %.3e K\n', max(err_Tf_CL), max(err_Tp_CL));

% Plot Study 1
fig1 = figure('Name', 'Study 1: Validation', 'Position', [80 80 1100 680], 'Color', 'w');
t_min = t_grid / 60;

subplot(2,2,1);
plot(t_min, Tf_SL_OL, 'b-', t_min, Tf_SS_OL, 'r--', ...
     t_min, Tp_SL_OL, 'g-', t_min, Tp_SS_OL, 'k--');
grid on; xlabel('Time (min)'); ylabel('Temperature (^\circC)');
title('Open-Loop (25 kW): Simulink vs. Simscape');
legend('T_f (Simulink)', 'T_f (Simscape)', 'T_p (Simulink)', 'T_p (Simscape)', 'Location', 'southeast');

subplot(2,2,2);
plot(t_min, Tref_CL, 'k:', 'LineWidth', 1.5); hold on;
plot(t_min, Tf_SL_CL, 'b-', t_min, Tf_SS_CL, 'r--', ...
     t_min, Tp_SL_CL, 'g-', t_min, Tp_SS_CL, 'm--');
grid on; xlabel('Time (min)'); ylabel('Temperature (^\circC)');
title('Closed-Loop PID: Simulink vs. Simscape');
legend('T_{ref}', 'T_f (SL)', 'T_f (SS)', 'T_p (SL)', 'T_p (SS)', 'Location', 'south');

subplot(2,2,3);
semilogy(t_min, max(err_Tf_OL, 1e-12), 'b-', t_min, max(err_Tp_OL, 1e-12), 'r-');
grid on; xlabel('Time (min)'); ylabel('|Error| (K)');
title('Open-Loop Absolute Discrepancy');
legend('|T_{f,SL} - T_{f,SS}|', '|T_{p,SL} - T_{p,SS}|', 'Location', 'best');

subplot(2,2,4);
semilogy(t_min, max(err_Tf_CL, 1e-12), 'b-', t_min, max(err_Tp_CL, 1e-12), 'r-');
grid on; xlabel('Time (min)'); ylabel('|Error| (K)');
title('Closed-Loop Absolute Discrepancy');
legend('|T_{f,SL} - T_{f,SS}|', '|T_{p,SL} - T_{p,SS}|', 'Location', 'best');

exportgraphics(fig1, 'SIS2_Fig1_Validation.png', 'Resolution', 300);

%% ========================================================================
% STUDY 2: CONTROL COMPARISON (Chamber Feedback vs. Workpiece Feedback)
% =========================================================================
fprintf('\n=== STUDY 2: CHAMBER VS. WORKPIECE FEEDBACK CONTROL ===\n');

cl_enable = 1; m_p = 100; rad_enable = 1;
rad_coeff_simsc = max(rad_enable * eps_p * sigma, 1e-18);

% Chamber feedback (e_f = T_ref - T_f)
fb_mode = 0;
out_ChFB = sim('Furnace_Simulink', 'ReturnWorkspaceOutputs', 'on');

% Direct Workpiece feedback (e_p = T_ref - T_p)
fb_mode = 1;
out_WpFB = sim('Furnace_Simulink', 'ReturnWorkspaceOutputs', 'on');

Tf_ch = interp1(out_ChFB.log_Tf.Time, K2C(out_ChFB.log_Tf.Data), t_grid);
Tp_ch = interp1(out_ChFB.log_Tp.Time, K2C(out_ChFB.log_Tp.Data), t_grid);
P_ch  = interp1(out_ChFB.log_Pcmd.Time, out_ChFB.log_Pcmd.Data / 1e3, t_grid);

Tf_wp = interp1(out_WpFB.log_Tf.Time, K2C(out_WpFB.log_Tf.Data), t_grid);
Tp_wp = interp1(out_WpFB.log_Tp.Time, K2C(out_WpFB.log_Tp.Data), t_grid);
P_wp  = interp1(out_WpFB.log_Pcmd.Time, out_WpFB.log_Pcmd.Data / 1e3, t_grid);

% Workpiece RMSE during Heating + Soaking (0 - 7200 s)
idx_hs = t_grid <= 7200;
rmse_ch = sqrt(mean((Tref_CL(idx_hs) - Tp_ch(idx_hs)).^2));
rmse_wp = sqrt(mean((Tref_CL(idx_hs) - Tp_wp(idx_hs)).^2));
fprintf('Workpiece Tracking RMSE (0-120 min): Chamber FB = %.2f K | Workpiece FB = %.2f K\n', ...
    rmse_ch, rmse_wp);
fprintf('Peak Chamber Temp:                   Chamber FB = %.1f C | Workpiece FB = %.1f C\n', ...
    max(Tf_ch), max(Tf_wp));

% Plot Study 2
fig2 = figure('Name', 'Study 2: Control Comparison', 'Position', [100 80 1100 680], 'Color', 'w');

subplot(2,1,1);
plot(t_min, Tref_CL, 'k--', 'LineWidth', 1.6); hold on;
plot(t_min, Tf_ch, 'b:', 'LineWidth', 1.4);
plot(t_min, Tp_ch, 'b-', 'LineWidth', 2.0);
plot(t_min, Tf_wp, 'r:', 'LineWidth', 1.4);
plot(t_min, Tp_wp, 'r-', 'LineWidth', 2.0);
grid on; xlabel('Time (min)'); ylabel('Temperature (^\circC)');
title('Closed-Loop Comparison: Chamber Feedback vs. Direct Workpiece Feedback');
legend('Reference T_{ref}', 'T_f (Chamber FB)', 'T_p (Chamber FB)', ...
       'T_f (Workpiece FB)', 'T_p (Workpiece FB)', 'Location', 'south');

subplot(2,1,2);
plot(t_min, P_ch, 'b-', t_min, P_wp, 'r-');
grid on; xlabel('Time (min)'); ylabel('Heater Power P_{cmd} (kW)');
ylim([-2, P_max/1e3 + 4]);
title('Heater Power Command Comparison');
legend('Chamber Feedback', 'Workpiece Feedback', 'Location', 'northeast');

exportgraphics(fig2, 'SIS2_Fig2_Control_Comparison.png', 'Resolution', 300);

%% ========================================================================
% STUDY 3: WORKPIECE MASS SENSITIVITY (50, 100, 200 kg)
% =========================================================================
fprintf('\n=== STUDY 3: WORKPIECE MASS SENSITIVITY STUDY ===\n');

masses = [50, 100, 200];
colors = {'#0072BD', '#D95319', '#77AC30'};
cl_enable = 1; fb_mode = 0; rad_enable = 1;

Tp_mass   = zeros(length(t_grid), length(masses));
Tf_mass   = zeros(length(t_grid), length(masses));
P_mass    = zeros(length(t_grid), length(masses));

% Metrics arrays (evaluated on Heating + Soaking window 0..7200 s)
t_rise_min   = zeros(1, length(masses));
overshoot_C  = zeros(1, length(masses));
t_settle_min = zeros(1, length(masses));
max_lag_C    = zeros(1, length(masses));
energy_kWh   = zeros(1, length(masses));

T_target = 700;  % Soak target [degC]
T_init   = 25;   % Initial temp [degC]
T10      = T_init + 0.10 * (T_target - T_init);
T90      = T_init + 0.90 * (T_target - T_init);

for k = 1:length(masses)
    m_p = masses(k);
    outM = sim('Furnace_Simulink', 'ReturnWorkspaceOutputs', 'on');

    Tf_k = interp1(outM.log_Tf.Time, K2C(outM.log_Tf.Data), t_grid);
    Tp_k = interp1(outM.log_Tp.Time, K2C(outM.log_Tp.Data), t_grid);
    P_k  = interp1(outM.log_Pcmd.Time, outM.log_Pcmd.Data, t_grid); % [W]

    Tf_mass(:,k) = Tf_k;
    Tp_mass(:,k) = Tp_k;
    P_mass(:,k)  = P_k / 1e3; % [kW]

    % Metrics during heating + soaking (0 to 7200 s)
    t_hs  = t_grid(idx_hs);
    Tp_hs = Tp_k(idx_hs);
    Tf_hs = Tf_k(idx_hs);

    i10 = find(Tp_hs >= T10, 1, 'first');
    i90 = find(Tp_hs >= T90, 1, 'first');
    if ~isempty(i10) && ~isempty(i90)
        t_rise_min(k) = (t_hs(i90) - t_hs(i10)) / 60;
    else
        t_rise_min(k) = NaN;
    end

    overshoot_C(k) = max(0, max(Tp_hs) - T_target);

    % Settling time: first time after soak starts (3600 s) staying within +/-2% (+/-14 C)
    tol = 0.02 * T_target;
    out_of_band = find(abs(Tp_hs - T_target) > tol, 1, 'last');
    if isempty(out_of_band)
        t_settle_min(k) = 0;
    elseif out_of_band < length(t_hs)
        t_settle_min(k) = t_hs(out_of_band + 1) / 60;
    else
        t_settle_min(k) = NaN; % Did not settle within soak window
    end

    max_lag_C(k)  = max(Tf_hs - Tp_hs);
    energy_kWh(k) = trapz(t_grid, P_k) / 3.6e6; % J -> kWh
end

% Print formatted table
MetricsTable = table(masses', t_rise_min', overshoot_C', t_settle_min', max_lag_C', energy_kWh', ...
    'VariableNames', {'Mass_kg', 'RiseTime_min', 'Overshoot_C', 'SettlingTime_min', 'MaxLag_C', 'Energy_kWh'});
disp(MetricsTable);

% Plot Study 3
fig3 = figure('Name', 'Study 3: Mass Sensitivity', 'Position', [120 80 1100 680], 'Color', 'w');

subplot(2,1,1);
plot(t_min, Tref_CL, 'k--', 'LineWidth', 1.5); hold on;
for k = 1:length(masses)
    plot(t_min, Tp_mass(:,k), 'Color', colors{k}, 'LineWidth', 2.0);
end
grid on; xlabel('Time (min)'); ylabel('Workpiece Temperature T_p (^\circC)');
title('Workpiece Mass Sensitivity (Chamber-Feedback PID)');
legend('Reference T_{ref}', 'm_p = 50 kg', 'm_p = 100 kg', 'm_p = 200 kg', 'Location', 'south');

subplot(2,1,2);
hold on;
for k = 1:length(masses)
    plot(t_min, P_mass(:,k), 'Color', colors{k}, 'LineWidth', 1.8);
end
grid on; xlabel('Time (min)'); ylabel('Heater Power P_{cmd} (kW)');
ylim([-2, P_max/1e3 + 4]);
title('Heater Power Demand Across Workpiece Masses');
legend(sprintf('50 kg (%.1f kWh)',  energy_kWh(1)), ...
       sprintf('100 kg (%.1f kWh)', energy_kWh(2)), ...
       sprintf('200 kg (%.1f kWh)', energy_kWh(3)), 'Location', 'northeast');

exportgraphics(fig3, 'SIS2_Fig3_Mass_Sensitivity.png', 'Resolution', 300);

%% ========================================================================
% STUDY 4: RADIATION IMPACT AT HIGH TEMPERATURES (With vs. Without Radiation)
% =========================================================================
fprintf('\n=== STUDY 4: THERMAL RADIATION IMPACT ===\n');

% Use closed-loop chamber feedback (100 kg) so T_f follows identical 700 C profile,
% isolating the effect of radiation on workpiece heating rate and thermal lag.
cl_enable = 1; fb_mode = 0; m_p = 100;

rad_enable = 1;
out_RadON  = sim('Furnace_Simulink', 'ReturnWorkspaceOutputs', 'on');

rad_enable = 0;
out_RadOFF = sim('Furnace_Simulink', 'ReturnWorkspaceOutputs', 'on');

Tf_on  = interp1(out_RadON.log_Tf.Time,  K2C(out_RadON.log_Tf.Data),  t_grid);
Tp_on  = interp1(out_RadON.log_Tp.Time,  K2C(out_RadON.log_Tp.Data),  t_grid);
Tp_off = interp1(out_RadOFF.log_Tp.Time, K2C(out_RadOFF.log_Tp.Data), t_grid);

% Compute instantaneous convection vs. radiation heat transfer (for Rad ON)
Tf_on_K = Tf_on + 273.15;
Tp_on_K = Tp_on + 273.15;
Q_conv  = h_p * A_p * (Tf_on_K - Tp_on_K) / 1e3;                      % [kW]
Q_rad   = eps_p * sigma * A_p * (Tf_on_K.^4 - Tp_on_K.^4) / 1e3;      % [kW]

fprintf('At end of heating ramp (60 min): T_p (Rad ON) = %.1f C | T_p (Rad OFF) = %.1f C\n', ...
    interp1(t_min, Tp_on, 60), interp1(t_min, Tp_off, 60));
fprintf('Peak Heat Flux to Workpiece:     Convection = %.2f kW  | Radiation = %.2f kW\n', ...
    max(Q_conv), max(Q_rad));

% Plot Study 4
fig4 = figure('Name', 'Study 4: Radiation Impact', 'Position', [140 80 1100 680], 'Color', 'w');

subplot(2,1,1);
plot(t_min, Tf_on, 'k--', 'LineWidth', 1.4); hold on;
plot(t_min, Tp_on,  'r-', 'LineWidth', 2.0);
plot(t_min, Tp_off, 'b-', 'LineWidth', 2.0);
grid on; xlabel('Time (min)'); ylabel('Temperature (^\circC)');
title('Impact of T^4 Thermal Radiation on Workpiece Heating (m_p = 100 kg)');
legend('Chamber T_f', 'Workpiece T_p (Convection + Radiation)', ...
       'Workpiece T_p (Convection Only)', 'Location', 'south');

subplot(2,1,2);
plot(t_min, Q_conv, 'b-', t_min, Q_rad, 'r-');
grid on; xlabel('Time (min)'); ylabel('Heat Transfer Rate (kW)');
title('Workpiece Heat Transfer Breakdown (Convection vs. Radiation)');
legend('Q_{conv,p} = h_p A_p (T_f - T_p)', ...
       'Q_{rad,p} = \epsilon_p \sigma A_p (T_f^4 - T_p^4)', 'Location', 'northeast');

exportgraphics(fig4, 'SIS2_Fig4_Radiation_Impact.png', 'Resolution', 300);

% Restore baseline parameters
init_furnace_params;
fprintf('\n[run_sis2_experiments] All 4 SIS2 studies completed and figures saved.\n');