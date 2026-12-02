function [al, be] = clarke_abc(abc)
% CLARKE_ABC  Amplitude-invariant Clarke transform for a three-wire system.
%
%   abc : 3 x N matrix, rows are phases a, b, c
%   al, be : 1 x N stationary-frame components
%
%       al = (2/3)*a - (1/3)*b - (1/3)*c
%       be = (1/sqrt(3))*(b - c)
%
% With this scaling a balanced set of amplitude A maps to a vector of
% amplitude A, which is the convention used by the FOC model and the RTL.

  al = (2/3)*abc(1,:) - (1/3)*abc(2,:) - (1/3)*abc(3,:);
  be = (1/sqrt(3))*(abc(2,:) - abc(3,:));
end
