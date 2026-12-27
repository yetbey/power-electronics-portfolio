function [Gvd, Gvg, Zout] = buck_plant(Vin, D, L, C, Rload)
%BUCK_PLANT Averaged small-signal transfer functions of an ideal CCM buck converter.
%   [Gvd, Gvg, Zout] = BUCK_PLANT(Vin, D, L, C, Rload) returns
%     Gvd  : control-to-output transfer function, vout(s)/d(s)
%     Gvg  : line-to-output transfer function,    vout(s)/vin(s)
%     Zout : open-loop output impedance,           vout(s)/(-iload(s))
%
%   Project : Power Electronics Portfolio - 01 Buck Converter
%   Author  : Yunus Emre Tuncer

s   = tf('s');
den = L*C*s^2 + (L/Rload)*s + 1;    % Second-order LC filter loaded by Rload

Gvd  = Vin / den;
Gvg  = D   / den;
Zout = s*L / den;
end