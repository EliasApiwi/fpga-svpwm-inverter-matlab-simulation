function [d, q] = park_dq(al, be, ang)
% PARK_DQ  Rotate the stationary frame onto a frame at angle ang.
%
%   d =  cos(ang)*al + sin(ang)*be
%   q = -sin(ang)*al + cos(ang)*be
%
% Used by the FOC model (ang = rotor electrical angle) and by the open-loop
% inverter model (ang = commanded fundamental angle) to check that the
% transformation chain preserves the vector amplitude.

  d =  cos(ang).*al + sin(ang).*be;
  q = -sin(ang).*al + cos(ang).*be;
end
