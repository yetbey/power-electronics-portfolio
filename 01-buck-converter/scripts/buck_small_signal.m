%% buck_small_signal.m
% Derives the control-to-output transfer function Gvd(s) of the buck
% converter from the averaged model, plots its Bode diagram and validates
% it against the switching model with a small duty-cycle step.
%
% Project : Power Electronics Portfolio - 01 Buck Converter
% Author  : Yunus Emre Tuncer

%% 1) Design values and folder setup
buck_design;                                   % Computes design values (clears workspace)

scriptDir  = fileparts(mfilename('fullpath'));
projectDir = fullfile(scriptDir, '..');
addpath(fullfile(projectDir, 'models'));
resultsDir = fullfile(projectDir, 'results');

%% 2) Control-to-output transfer function (averaged model)
s   = tf('s');
Gvd = Vin / (L*C*s^2 + (L/Rload)*s + 1);

w0     = 1 / sqrt(L*C);                        % Natural frequency [rad/s]
Q      = Rload * sqrt(C/L);                    % Quality factor [-]
dcGain = dcgain(Gvd);                          % Low-frequency gain [V per unit duty]
[peakGain, wPeak] = getPeakGain(Gvd);

fprintf('\n======= CONTROL-TO-OUTPUT TRANSFER FUNCTION =======\n');
fprintf('Gvd(s) = Vin / (L*C*s^2 + (L/R)*s + 1)\n');
fprintf('DC gain            : %.1f V/unit (%.1f dB)\n', dcGain, 20*log10(dcGain));
fprintf('Resonant frequency : %.2f kHz\n', w0/(2*pi)/1e3);
fprintf('Quality factor Q   : %.2f\n', Q);
fprintf('Resonant peak      : %.1f dB at %.2f kHz\n', ...
    20*log10(peakGain), wPeak/(2*pi)/1e3);
fprintf('Poles [rad/s]      : %s\n', mat2str(pole(Gvd).', 5));

%% 3) Bode diagram
opts = bodeoptions;
opts.FreqUnits = 'Hz';
opts.Grid      = 'on';

figBode = figure('Name', 'Buck - Gvd Bode Diagram');
bodeplot(Gvd, {2*pi*10, 2*pi*100e3}, opts);    % Frequency range in rad/s
title('Control-to-output transfer function G_{vd}(s)');
exportgraphics(figBode, fullfile(resultsDir, 'gvd_bode.png'), 'Resolution', 150);

%% 4) Validation against the switching model (small duty-cycle step)
dStep = 0.02;                                  % +0.02 duty-cycle step
tStep = 4e-3;                                  % Step time [s]
tStop = 7e-3;                                  % Simulation stop time [s]

simOut  = sim('buck_switching');
tV      = simOut.vOut.Time;
vOutSim = squeeze(simOut.vOut.Data);

% Operating point just before the step (last 1 ms before tStep)
isBefore   = tV >= tStep - 1e-3 & tV < tStep;
vOutBefore = timeAverage(tV(isBefore), vOutSim(isBefore));

% Averaged-model prediction: operating point + step response of Gvd
tModel = (0:1e-6:tStop - tStep)';
vModel = vOutBefore + step(Gvd * dStep, tModel);

% Final output change (last 1 ms of the simulation)
isAfter      = tV >= tStop - 1e-3;
deltaVSim    = timeAverage(tV(isAfter), vOutSim(isAfter)) - vOutBefore;
deltaVTheory = dcGain * dStep;

fprintf('\n======= SMALL-SIGNAL VALIDATION (duty step %+.2f) =======\n', dStep);
fprintf('Output change, theory : %.3f V\n', deltaVTheory);
fprintf('Output change, sim    : %.3f V\n', deltaVSim);
fprintf('Error                 : %.2f %%\n', ...
    100 * abs(deltaVSim - deltaVTheory) / deltaVTheory);

figStep = figure('Name', 'Buck - Gvd Step Validation');
plot(tV * 1e3, vOutSim, 'LineWidth', 1); hold on;
plot((tStep + tModel) * 1e3, vModel, '--', 'LineWidth', 2);
xlim([tStep - 0.5e-3, tStop] * 1e3);
grid on;
xlabel('Time [ms]');
ylabel('v_{out} [V]');
legend('Switching model', 'Averaged model G_{vd}(s)', 'Location', 'southeast');
title(sprintf('Response to a duty-cycle step of %+.2f', dStep));
exportgraphics(figStep, fullfile(resultsDir, 'gvd_step_validation.png'), 'Resolution', 150);

%% Local functions
function avg = timeAverage(t, x)
%TIMEAVERAGE Time-weighted average of a signal sampled at non-uniform times.
avg = trapz(t, x) / (t(end) - t(1));
end