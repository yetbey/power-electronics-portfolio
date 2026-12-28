%% buck_type3_design.m
% Designs a Type III voltage-mode compensator for the buck converter with
% the k-factor method and compares it with the PI controller using the
% averaged model (loop gain and input-voltage step response).
%
% Project : Power Electronics Portfolio - 01 Buck Converter
% Author  : Yunus Emre Tuncer

%% 1) Plant model and PI reference design
buck_pi_design;                                % Defines Gvd, Gvg, Hsense, Cpi, T, Tline, ...
close all;                                     % Close the PI design figures

scriptDir  = fileparts(mfilename('fullpath'));
resultsDir = fullfile(scriptDir, '..', 'results');

Gp      = Gvd * Hsense;                        % Nominal plant as seen by the compensator
GpWorst = GvdWorst * Hsense;                   % Worst-case plant (max Vin, min load)

%% 2) Design requirements
fcT3     = fcTarget;                           % Target crossover at the worst-case point [Hz]
pmTarget = 45;                                 % Target phase margin at the worst-case point [deg]

%% 3) k-factor design
wcT3      = 2*pi*fcT3;
gpAtFc    = freqresp(GpWorst, wcT3);           % Complex worst-case plant response at fc
gpMagFc   = abs(gpAtFc);
gpPhaseFc = rad2deg(angle(gpAtFc));
if gpPhaseFc > 0
    gpPhaseFc = gpPhaseFc - 360;               % angle() wraps to (-180, 180]; plant phase is negative
end

phaseC = pmTarget - 180 - gpPhaseFc;           % Required compensator phase at fc [deg]
boost  = phaseC + 90;                          % Boost above the integrator's -90 deg [deg]
assert(boost > 0 && boost < 180, ...
    'Required phase boost (%.1f deg) is outside the Type III range.', boost);

k  = tan(deg2rad((boost + 180) / 4))^2;        % k-factor for a double zero / double pole
wz = wcT3 / sqrt(k);                           % Double zero [rad/s]
wp = wcT3 * sqrt(k);                           % Double pole [rad/s]

% Compensator shape, then gain so that |C * Gp| = 1 at fc
Cshape = (1 + s/wz)^2 / (s * (1 + s/wp)^2);
wi     = 1 / (gpMagFc * abs(freqresp(Cshape, wcT3)));
Ct3    = wi * Cshape;
[numT3, denT3] = tfdata(Ct3, 'v'); % Coefficients for the Simulink Transfer Fcn block

%% 4) Loop gain and stability margins
Tt3 = Ct3 * Gp;
[~, pmT3, ~, wcT3Actual] = margin(Tt3);

fprintf('\n============ TYPE III COMPENSATOR DESIGN ============\n');
fprintf('Worst plant at fc     : %.1f dB, %.1f deg\n', 20*log10(gpMagFc), gpPhaseFc);
fprintf('Required phase boost  : %.1f deg\n', boost);
fprintf('k-factor              : %.1f\n', k);
fprintf('Double zero fz        : %.0f Hz\n', wz/(2*pi));
fprintf('Double pole fp        : %.0f Hz\n', wp/(2*pi));
fprintf('Integrator gain wi    : %.1f rad/s\n', wi);
fprintf('Crossover, actual     : %.0f Hz\n', wcT3Actual/(2*pi));
fprintf('Phase margin, nominal : %.1f deg\n', pmT3);
[~, pmT3Worst] = margin(Ct3 * GpWorst);
fprintf('Phase margin, worst   : %.1f deg\n', pmT3Worst);

%% 5) Input-voltage step: PI vs Type III (averaged model)
TlineT3 = minreal(Gvg / (1 + Tt3));            % vout/vin with Type III feedback

tLine     = (0:1e-6:5e-3)';
dvOutPI   = step(dVinTest * Tline,   tLine);
dvOutT3   = step(dVinTest * TlineT3, tLine);

fprintf('\n------ Input step (%+g V), averaged model ------\n', dVinTest);
fprintf('PI       : max dip %.3f V\n', min(dvOutPI));
fprintf('Type III : max dip %.3f V\n', min(dvOutT3));

%% 6) Plots
opts = bodeoptions;
opts.FreqUnits = 'Hz';
opts.Grid      = 'on';

% Loop gains
figLoop = figure('Name', 'Buck - Loop Gain Comparison');
bodeplot(T, Tt3, {2*pi*10, 2*pi*100e3}, opts);
legend(sprintf('PI (f_c = %.0f Hz)', wcActual/(2*pi)), ...
    sprintf('Type III (f_c = %.1f kHz)', wcT3Actual/(2*pi)/1e3), 'Location', 'southwest');
title('Loop gain: PI vs Type III');
exportgraphics(figLoop, fullfile(resultsDir, 'type3_loop_gain.png'), 'Resolution', 150);

% Compensators
figComp = figure('Name', 'Buck - Compensator Comparison');
bodeplot(Cpi, Ct3, {2*pi*10, 2*pi*100e3}, opts);
legend('PI', 'Type III', 'Location', 'southwest');
title('Compensator frequency response');
exportgraphics(figComp, fullfile(resultsDir, 'type3_compensator.png'), 'Resolution', 150);

% Input-voltage step response
figLine = figure('Name', 'Buck - Input Step PI vs Type III');
plot(tLine * 1e3, Vout + dvOutPI, 'LineWidth', 1.5); hold on;
plot(tLine * 1e3, Vout + dvOutT3, 'LineWidth', 1.5);
yline(Vout, '--r');
grid on; xlabel('Time [ms]'); ylabel('v_{out} [V]');
legend('PI', 'Type III', 'Location', 'southeast');
title(sprintf('Input voltage step %g V -> %g V (averaged model)', Vin, Vin + dVinTest));
exportgraphics(figLine, fullfile(resultsDir, 'type3_input_step.png'), 'Resolution', 150);