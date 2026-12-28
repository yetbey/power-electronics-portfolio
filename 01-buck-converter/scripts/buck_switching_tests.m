%% buck_switching_tests.m
% Robustness tests on the closed-loop switching models:
%   A) nominal load step 2 A -> 1 A -> 2 A at Vin = 24 V (PI vs Type III)
%   B) worst-case corner: Vin = 30 V, light load 0.5 A -> 0.75 A (PI vs Type III)
%   C) light-load DCM operation: 2 A -> 0.1 A at Vin = 24 V (Type III)
% Each scenario overrides workspace variables with Simulink.SimulationInput.
%
% Project : Power Electronics Portfolio - 01 Buck Converter
% Author  : Yunus Emre Tuncer

%% 1) Controller designs (also runs buck_design and buck_pi_design)
buck_type3_design;
close all;                                     % Close the design figures

scriptDir  = fileparts(mfilename('fullpath'));
projectDir = fullfile(scriptDir, '..');
addpath(fullfile(projectDir, 'models'));
resultsDir = fullfile(projectDir, 'results');

models = {'buck_closed_loop', 'buck_closed_loop_type3'};
labels = {'PI', 'Type III'};

%% 2) Scenario A: nominal load step 2 A -> 1 A -> 2 A (Vin = 24 V)
scenarioA = struct('tStop', 12e-3, 'iLoadBase', 1, 'iLoadStep', 1, ...
                   'tLoadOff', 4e-3, 'tLoadOn', 8e-3);

resA = cell(1, numel(models));
fprintf('\n====== SCENARIO A: load step 2 A -> 1 A -> 2 A (Vin = %g V) ======\n', Vin);
fprintf('Requirement: |deviation| <= %.2f V\n', transientLimit * Vout);
fprintf('%-10s %16s %16s %8s\n', 'Controller', 'Overshoot [V]', 'Undershoot [V]', 'Result');
for idx = 1:numel(models)
    resA{idx} = run_scenario(models{idx}, scenarioA);
    isOff     = resA{idx}.t >= scenarioA.tLoadOff & resA{idx}.t < scenarioA.tLoadOn;
    isOn      = resA{idx}.t >= scenarioA.tLoadOn;
    overshoot  = max(resA{idx}.v(isOff)) - Vout;
    undershoot = min(resA{idx}.v(isOn))  - Vout;
    passed  = max(overshoot, -undershoot) <= transientLimit * Vout;
    verdict = 'FAIL';
    if passed
        verdict = 'PASS';
    end
    fprintf('%-10s %16.3f %16.3f %8s\n', labels{idx}, overshoot, undershoot, verdict);
end

%% 3) Scenario B: worst-case corner (Vin = 30 V, light load 0.5 A -> 0.75 A)
scenarioB = struct('tStop', 10e-3, 'Vin', 30, 'iLoadBase', 0.5, 'iLoadStep', 0.25, ...
                   'tLoadOff', 0, 'tLoadOn', 6e-3);

resB = cell(1, numel(models));
for idx = 1:numel(models)
    resB{idx} = run_scenario(models{idx}, scenarioB);
end

%% 4) Scenario C: light-load DCM, 2 A -> 0.1 A (Vin = 24 V, Type III)
scenarioC = struct('tStop', 12e-3, 'iLoadBase', 0.1, 'iLoadStep', 1.9, ...
                   'tLoadOff', 6e-3, 'tLoadOn', 1);

resC = run_scenario(models{2}, scenarioC);

isLast     = resC.tI >= resC.tI(end) - 5*Tsw;   % Last 5 switching periods
zeroShare  = 100 * mean(resC.iL(isLast) < 1e-3);
isFinal    = resC.t >= resC.t(end) - 1e-3;
finalError = time_average(resC.t(isFinal), resC.v(isFinal)) - Vout;

fprintf('\n====== SCENARIO C: light load 0.1 A (Type III) ======\n');
fprintf('Share of samples with iL = 0 (last 5 periods) : %.0f %%\n', zeroShare);
fprintf('Final output error (last 1 ms)               : %.4f V\n', finalError);

%% 5) Plots
% Scenario A
figA = figure('Name', 'Buck - Scenario A Load Step', 'Position', [100 100 900 600]);
tiledlayout(2, 1, 'TileSpacing', 'compact');
nexttile;
plot(resA{1}.t * 1e3, resA{1}.v, 'LineWidth', 1); hold on;
plot(resA{2}.t * 1e3, resA{2}.v, 'LineWidth', 1);
xline([scenarioA.tLoadOff, scenarioA.tLoadOn] * 1e3, ':');
grid on; ylabel('v_{out} [V]');
legend(labels, 'Location', 'southeast');
title(sprintf('Scenario A: load step 2 A -> 1 A -> 2 A (V_{in} = %g V)', Vin));
nexttile;
plot(resA{2}.tI * 1e3, resA{2}.iL, 'LineWidth', 1);
grid on; xlabel('Time [ms]'); ylabel('i_L [A]');
title('Inductor current (Type III)');
exportgraphics(figA, fullfile(resultsDir, 'test_a_load_step.png'), 'Resolution', 150);

% Scenario B
figB = figure('Name', 'Buck - Scenario B Worst Corner');
plot(resB{1}.t * 1e3, resB{1}.v, 'LineWidth', 1); hold on;
plot(resB{2}.t * 1e3, resB{2}.v, 'LineWidth', 1);
xline(scenarioB.tLoadOn * 1e3, ':', 'Load step', 'LabelVerticalAlignment', 'bottom');
grid on; xlabel('Time [ms]'); ylabel('v_{out} [V]');
legend(labels, 'Location', 'southeast');
title('Scenario B: V_{in} = 30 V, load 0.5 A -> 0.75 A');
exportgraphics(figB, fullfile(resultsDir, 'test_b_worst_corner.png'), 'Resolution', 150);

% Scenario C
figC = figure('Name', 'Buck - Scenario C DCM', 'Position', [100 100 900 600]);
tiledlayout(2, 1, 'TileSpacing', 'compact');
nexttile;
plot(resC.t * 1e3, resC.v, 'LineWidth', 1);
xline(scenarioC.tLoadOff * 1e3, ':', 'Load 2 A -> 0.1 A', 'LabelVerticalAlignment', 'bottom');
grid on; xlabel('Time [ms]'); ylabel('v_{out} [V]');
title('Scenario C: transition to light load (Type III)');
nexttile;
plot(resC.tI * 1e6, resC.iL, 'LineWidth', 1.5);
xlim([resC.tI(end) - 5*Tsw, resC.tI(end)] * 1e6);
grid on; xlabel('Time [\mus]'); ylabel('i_L [A]');
title('Inductor current at 0.1 A: discontinuous conduction mode');
exportgraphics(figC, fullfile(resultsDir, 'test_c_dcm.png'), 'Resolution', 150);

%% Local functions
function res = run_scenario(modelName, overrides)
%RUN_SCENARIO Simulate a model with workspace variables overridden by a struct.
%   Each field name of OVERRIDES is a model variable, each value its setting.
    simIn  = Simulink.SimulationInput(modelName);
    fields = fieldnames(overrides);
    for idx = 1:numel(fields)
        simIn = simIn.setVariable(fields{idx}, overrides.(fields{idx}));
    end
    if isfield(overrides, 'tStop')
        simIn = simIn.setModelParameter('StopTime', num2str(overrides.tStop));
    end

    simOut = sim(simIn);
    res.t  = simOut.vOut.Time;
    res.v  = squeeze(simOut.vOut.Data);
    res.tI = simOut.iL.Time;
    res.iL = squeeze(simOut.iL.Data);
end