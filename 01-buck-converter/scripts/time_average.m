function avg = time_average(t, x)
%TIME_AVERAGE Time-weighted average of a signal sampled at non-uniform times.
%   avg = TIME_AVERAGE(t, x) integrates x over t with the trapezoidal rule
%   and divides by the time span. Use it for variable-step simulation data.
%
%   Project : Power Electronics Portfolio - 01 Buck Converter
%   Author  : Yunus Emre Tuncer

avg = trapz(t, x) / (t(end) - t(1));
end