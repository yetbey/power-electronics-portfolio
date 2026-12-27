function Hsense = sensing_filter(fSense)
%SENSING_FILTER First-order low-pass model of the output-voltage sensing path.
%   Hsense = SENSING_FILTER(fSense) returns a unity-DC-gain low-pass filter
%   with cutoff frequency fSense [Hz].
%
%   Project : Power Electronics Portfolio - 01 Buck Converter
%   Author  : Yunus Emre Tuncer

s      = tf('s');
Hsense = 1 / (s/(2*pi*fSense) + 1);
end